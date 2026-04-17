/* ================================================================
 * SmartFan 风扇硬件 PWM 控制示例
 * ================================================================
 * 功能：
 *   1. 使用硬件 PWM 调速（30%、80%、100%）
 *   2. 短按按键1切换风扇档位，长按按键1开关风扇
 *   3. 短按按键2切换手动/自动模式
 *   4. 自动模式下读取 DS18B20 温度（IO1）并按阈值控制转速
 *
 * 说明：
 *   - PWM 输出使用 Arduino PWM 引脚（默认 D3 -> PWM0）
 *   - 按键1输入使用 GPIO IO2，按键2输入使用 GPIO IO0
 *   - 温度传感器 DS18B20 数据线使用 Arduino IO1
 *
 * 关键设计点：
 *   - 亮度控制交给硬件 PWM 外设，主循环不再手动翻转 GPIO 电平
 *   - 主循环只负责“按键事件识别 + 状态切换 + 下发新占空比”
 *   - 以 1ms 轮询节拍做按键计时，方便直接用毫秒阈值做防抖/长按判定
 * ================================================================ */
#include "embARC.h"
#include "embARC_debug.h"
#include <stdio.h>
#include <stdint.h>


/* 设备指针
 * key_gpio: 读取按键状态
 * fan_pwm : 控制 PWM 频率/占空比
 */
DEV_GPIO_PTR key_gpio;
DEV_PWM_TIMER_PTR fan_pwm;

/* 按键引脚掩码定义
 * 使用 DFSS_GPIO_4B2 的 bit2 作为按键1输入，bit0 作为按键2输入
 * bit1 作为 DS18B20 单总线数据引脚
 */
#define KEY2_IO0_MASK         (1U << 0)
#define KEY_IO2_MASK          (1U << 2)
#define TEMP_IO1_MASK         (1U << 1)

/* 按键时间常量定义 (单位：ms)
 * LONG_PRESS_MS: 长按判定阈值
 * DEBOUNCE_MS  : 短按最小有效按下时间（过滤抖动）
 */
#define LONG_PRESS_MS         (1000U)
#define DEBOUNCE_MS           (20U)
#define AUTO_SAMPLE_MS        (1000U)

/* DS18B20 温度阈值配置
 * temp <= 10℃ -> pwm = 0%
 * temp >= 30℃ -> pwm = 100%
 * 10~30℃ 之间线性映射
 */
#define TEMP_LOW_C_TENTHS     (100)
#define TEMP_HIGH_C_TENTHS    (300)

/* 硬件 PWM 配置
 * FAN_PWM_DEV_ID      : PWM 控制器实例号
 * FAN_PWM_CH          : PWM 通道号
 * FAN_PWM_FREQ_HZ     : PWM 频率，1kHz
 * FAN_PWM_ARDUINO_PIN : 输出引脚复用到 Arduino D3（PWM0）
 */
#define FAN_PWM_DEV_ID        (DW_PWM_TIMER_0_ID)
#define FAN_PWM_CH            (0U)
#define FAN_PWM_FREQ_HZ       (1000U)
#define FAN_PWM_ARDUINO_PIN   (ARDUINO_PIN_3)
#define FAN_TEMP_ARDUINO_PIN  (ARDUINO_PIN_1)

/* DS18B20 ROM/功能命令 */
#define DS18B20_CMD_SKIP_ROM      (0xCC)
#define DS18B20_CMD_CONVERT_T     (0x44)
#define DS18B20_CMD_READ_SCRATCH  (0xBE)


void initial();
void pwm_control();
static void pwm_apply_duty(uint32_t duty_percent);
static void onewire_delay_us(uint32_t us);
static void onewire_drive_low(void);
static void onewire_release_line(void);
static uint8_t onewire_sample_line(void);
static uint8_t onewire_reset_presence(void);
static void onewire_write_bit(uint8_t bit);
static uint8_t onewire_read_bit(void);
static void onewire_write_byte(uint8_t byte);
static uint8_t onewire_read_byte(void);
static int32_t ds18b20_read_temp_tenths(int32_t *temp_tenths);
static uint32_t duty_from_temp_tenths(int32_t temp_tenths);

/* ================================================================
 * 主程序入口
 *
 * 流程：
 *   1) 等待用户确认开始
 *   2) 完成硬件初始化（GPIO + PWM）
 *   3) 进入按键事件循环
 * ================================================================ */
int main(void)
{
    printf("SmartFan PWM Control Example\n");

    initial();
    pwm_control();
    return 0;
}

/* ================================================================
 * 设备初始化函数
 *
 * 功能：
 *   1. 初始化 GPIO（按键 IO2/IO0 + DS18B20 IO1）
 *   2. 切换 PWM 引脚复用到 Arduino D3
 *   3. 切换 IO1 引脚复用到 GPIO（用于 DS18B20 单总线）
 *   4. 初始化硬件 PWM 设备并设置默认占空比
 *
 * 失败策略：
 *   - 每一步失败都打印错误并返回
 *   - 调用方继续运行时不会崩溃，但 PWM 可能不可用
 * ================================================================ */
void initial() {
    int32_t result;
    uint32_t key_mask = KEY_IO2_MASK | KEY2_IO0_MASK | TEMP_IO1_MASK;

    /* 1) 获取 GPIO 设备对象 */
    key_gpio = gpio_get_dev(DFSS_GPIO_4B2_ID);
    if (key_gpio == NULL) {
        printf("ERROR: 无法获取按键 GPIO 设备\n");
        return;
    }

    /* 2) 打开按键位并设置输入方向 */
    result = key_gpio->gpio_open(key_mask);
    if (result == E_OK || result == E_OPNED) {
        key_gpio->gpio_control(GPIO_CMD_SET_BIT_DIR_INPUT, (void *)key_mask);
    } else {
        printf("ERROR: GPIO open 失败: %d\n", result);
        return;
    }

    /* 3) 引脚复用：把 Arduino D3 切到 PWM 功能 */
    result = io_arduino_config(FAN_PWM_ARDUINO_PIN, ARDUINO_PWM, IO_PINMUX_ENABLE);
    if (result != E_OK) {
        printf("ERROR: PWM 引脚复用配置失败: %d\n", result);
        return;
    }

    /* 4) 引脚复用：把 Arduino IO1 切到 GPIO 功能（DS18B20） */
    result = io_arduino_config(FAN_TEMP_ARDUINO_PIN, ARDUINO_GPIO, IO_PINMUX_ENABLE);
    if (result != E_OK) {
        printf("ERROR: DS18B20 引脚复用配置失败: %d\n", result);
        return;
    }

    /* 5) 获取 PWM 设备对象 */
    fan_pwm = pwm_timer_get_dev(FAN_PWM_DEV_ID);
    if (fan_pwm == NULL) {
        printf("ERROR: 无法获取 PWM 设备\n");
        return;
    }

    /* 6) 打开 PWM 设备（若已打开，返回 E_OPNED 也视为可用） */
    result = fan_pwm->pwm_timer_open();
    if (result != E_OK && result != E_OPNED) {
        printf("ERROR: PWM open 失败: %d\n", result);
        return;
    }

    /* 7) 默认释放 DS18B20 总线（输入态） */
    key_gpio->gpio_control(GPIO_CMD_SET_BIT_DIR_INPUT, (void *)TEMP_IO1_MASK);

    /* 8) 上电默认关闭风扇，避免烧录后立即转动 */
    pwm_apply_duty(0U);
    printf("硬件 PWM/DS18B20 初始化成功: pwm_pin=D3, temp_pin=IO1, ch=%u, freq=%uHz\n", FAN_PWM_CH, FAN_PWM_FREQ_HZ);
}

/*
 * 下发硬件 PWM 占空比
 * duty_percent: 0~100，超过范围会被钳位到 100
 */
static void pwm_apply_duty(uint32_t duty_percent)
{
    int32_t ret;

    if (fan_pwm == NULL) {
        return;
    }

    if (duty_percent > 100U) {
        duty_percent = 100U;
    }

    /* mode=PWM, freq=1kHz, dc=duty_percent */
    ret = fan_pwm->pwm_timer_write(FAN_PWM_CH, DEV_PWM_TIMER_MODE_PWM, FAN_PWM_FREQ_HZ, duty_percent);
    if (ret != E_OK) {
        printf("WARN: PWM 写入失败: duty=%u, ret=%d\n", duty_percent, ret);
    }
}

/* 微秒延时：用于 DS18B20 1-Wire 时序 */
static void onewire_delay_us(uint32_t us)
{
    uint64_t start = board_get_cur_us();
    while ((board_get_cur_us() - start) < us) {
    }
}

/* DS18B20 单总线：主动拉低总线 */
static void onewire_drive_low(void)
{
    key_gpio->gpio_control(GPIO_CMD_SET_BIT_DIR_OUTPUT, (void *)TEMP_IO1_MASK);
    key_gpio->gpio_write(0U, TEMP_IO1_MASK);
}

/* DS18B20 单总线：释放总线（输入态，依赖上拉为高） */
static void onewire_release_line(void)
{
    key_gpio->gpio_control(GPIO_CMD_SET_BIT_DIR_INPUT, (void *)TEMP_IO1_MASK);
}

/* DS18B20 单总线：采样总线电平 */
static uint8_t onewire_sample_line(void)
{
    uint32_t line = 0;
    key_gpio->gpio_read(&line, TEMP_IO1_MASK);
    return (line & TEMP_IO1_MASK) ? 1U : 0U;
}

/* DS18B20 复位并检测 Presence 脉冲 */
static uint8_t onewire_reset_presence(void)
{
    uint8_t presence;

    onewire_drive_low();
    onewire_delay_us(480U);
    onewire_release_line();

    onewire_delay_us(70U);
    presence = (onewire_sample_line() == 0U) ? 1U : 0U;
    onewire_delay_us(410U);

    return presence;
}

static void onewire_write_bit(uint8_t bit)
{
    onewire_drive_low();

    if (bit) {
        onewire_delay_us(6U);
        onewire_release_line();
        onewire_delay_us(64U);
    } else {
        onewire_delay_us(60U);
        onewire_release_line();
        onewire_delay_us(10U);
    }
}

static uint8_t onewire_read_bit(void)
{
    uint8_t bit;

    onewire_drive_low();
    onewire_delay_us(6U);
    onewire_release_line();
    onewire_delay_us(9U);

    bit = onewire_sample_line();
    onewire_delay_us(55U);
    return bit;
}

static void onewire_write_byte(uint8_t byte)
{
    uint8_t i;

    for (i = 0; i < 8U; i++) {
        onewire_write_bit((uint8_t)(byte & 0x01U));
        byte >>= 1;
    }
}

static uint8_t onewire_read_byte(void)
{
    uint8_t i;
    uint8_t value = 0;

    for (i = 0; i < 8U; i++) {
        if (onewire_read_bit()) {
            value |= (uint8_t)(1U << i);
        }
    }

    return value;
}

/* DS18B20 读取温度（单位 0.1℃） */
static int32_t ds18b20_read_temp_tenths(int32_t *temp_tenths)
{
    uint8_t lsb;
    uint8_t msb;
    int16_t raw_temp;

    if (temp_tenths == NULL) {
        return E_PAR;
    }

    if (!onewire_reset_presence()) {
        return E_SYS;
    }

    onewire_write_byte(DS18B20_CMD_SKIP_ROM);
    onewire_write_byte(DS18B20_CMD_CONVERT_T);

    /* 12bit 分辨率最大转换时间约 750ms */
    board_delay_ms(750U, 1);

    if (!onewire_reset_presence()) {
        return E_SYS;
    }

    onewire_write_byte(DS18B20_CMD_SKIP_ROM);
    onewire_write_byte(DS18B20_CMD_READ_SCRATCH);

    lsb = onewire_read_byte();
    msb = onewire_read_byte();
    raw_temp = (int16_t)(((uint16_t)msb << 8) | lsb);

    *temp_tenths = ((int32_t)raw_temp * 10) / 16;
    return E_OK;
}

/* 温度(0.1℃) -> 占空比(0~100%) */
static uint32_t duty_from_temp_tenths(int32_t temp_tenths)
{
    if (temp_tenths <= TEMP_LOW_C_TENTHS) {
        return 0U;
    }

    if (temp_tenths >= TEMP_HIGH_C_TENTHS) {
        return 100U;
    }

    return (uint32_t)(((temp_tenths - TEMP_LOW_C_TENTHS) * 100) / (TEMP_HIGH_C_TENTHS - TEMP_LOW_C_TENTHS));
}

/* ================================================================
 * 按键处理主函数（硬件 PWM）
 *
 * 按键处理逻辑：
 *   - 按键1短按：手动模式下切换风扇档位（30% → 80% → 100% → 30%）
 *   - 按键1长按：开关风扇
 *   - 按键2短按：切换手动/自动模式
 *   - 自动模式：周期读取 DS18B20 温度并按阈值控制亮度
 *   - 循环节拍 1ms，用于按键消抖与长按计时
 *
 * 状态变量说明：
 *   - duty_idx: 手动模式下的亮度档位索引
 *   - auto_mode: 模式标志（0=手动，1=自动）
 *   - led_enabled: 风扇使能状态（1=输出当前档位，0=强制0%）
 *   - key1_prev/key1_now: 按键1上一拍与当前拍按键电平（1=按下，0=松开）
 *   - key2_prev/key2_now: 按键2上一拍与当前拍按键电平（1=按下，0=松开）
 * ================================================================ */
void pwm_control(){
    const uint8_t duty_table[3] = {30, 80, 100};
    uint8_t duty_idx = 0;
    uint8_t auto_mode = 0;
    uint8_t led_enabled = 0;
    uint8_t key1_prev = 0;
    uint8_t key1_long_handled = 0;
    uint8_t key2_prev = 0;
    uint32_t key_val = 0;
    uint32_t key1_press_ms = 0;
    uint32_t key2_press_ms = 0;
    uint32_t auto_sample_ms = AUTO_SAMPLE_MS;
    int choice = 0;

    printf("默认手动模式: 按键1短按切风扇档位, 长按开关风扇; 按键2短按切换自动模式(DS18B20)\n");
    printf("风扇当前为关闭状态，请输入1启动风扇\n");

    while (1) {
        if (scanf("%d", &choice) == 1 && choice == 1) {
            led_enabled = 1;
            pwm_apply_duty(duty_table[duty_idx]);
            printf("已收到输入1，风扇开始运行，当前档位=%u%%\n", duty_table[duty_idx]);
            break;
        }
        printf("请输入1启动风扇\n");
    }

    while (1) {
        uint8_t key1_now;
        uint8_t key2_now;

        /* 读取当前按键电平，按键按下为高电平 */
        key_gpio->gpio_read(&key_val, KEY_IO2_MASK | KEY2_IO0_MASK);
        key1_now = (key_val & KEY_IO2_MASK) ? 1 : 0;
        key2_now = (key_val & KEY2_IO0_MASK) ? 1 : 0;

        /* 按键2: 上升沿开始计时 */
        if ((key2_prev == 0) && (key2_now == 1)) {
            key2_press_ms = 0;
        }

        /* 按键2: 按住期间计时 */
        if (key2_now == 1) {
            key2_press_ms++;
        }

        /* 按键2: 下降沿释放，短按切换模式 */
        if ((key2_prev == 1) && (key2_now == 0)) {
            if (key2_press_ms >= DEBOUNCE_MS) {
                auto_mode = !auto_mode;
                if (auto_mode) {
                    auto_sample_ms = AUTO_SAMPLE_MS;
                    printf("切换到自动模式\n");
                } else {
                    if (led_enabled) {
                        pwm_apply_duty(duty_table[duty_idx]);
                    }
                    printf("切换到手动模式, 风扇档位=%u%%\n", duty_table[duty_idx]);
                }
            }
            key2_press_ms = 0;
        }

        /* 按键1: 上升沿开始一次新的按下过程 */
        if ((key1_prev == 0) && (key1_now == 1)) {
            key1_press_ms = 0;
            key1_long_handled = 0;
        }

        /* 按键1: 按住期间计时 + 长按开关风扇 */
        if (key1_now == 1) {
            key1_press_ms++;

            /* 长按只触发一次：防止一直按住时重复开关 */
            if ((!key1_long_handled) && (key1_press_ms >= LONG_PRESS_MS)) {
                led_enabled = !led_enabled;
                key1_long_handled = 1;

                if (led_enabled) {
                    if (auto_mode) {
                        auto_sample_ms = AUTO_SAMPLE_MS;
                    } else {
                        pwm_apply_duty(duty_table[duty_idx]);
                    }
                } else {
                    pwm_apply_duty(0U);
                }

                printf(led_enabled ? "长按: 开风扇\n" : "长按: 关风扇\n");
            }
        }

        /* 按键1: 下降沿释放，手动模式下短按切换风扇档位 */
        if ((key1_prev == 1) && (key1_now == 0)) {
            if ((!key1_long_handled) && (key1_press_ms >= DEBOUNCE_MS) && (!auto_mode)) {
                duty_idx = (duty_idx + 1) % 3;

                /* 灯处于开启状态时，短按立即更新占空比 */
                if (led_enabled) {
                    pwm_apply_duty(duty_table[duty_idx]);
                }
                printf("风扇档位切换到 %u%%\n", duty_table[duty_idx]);
            }

            key1_press_ms = 0;
            key1_long_handled = 0;
        }

        /* 自动模式：周期读取 DS18B20 并更新风扇档位 */
        if (auto_mode) {
            auto_sample_ms++;
            if (auto_sample_ms >= AUTO_SAMPLE_MS) {
                int32_t temp_ret;
                int32_t temp_tenths;
                uint32_t duty;

                auto_sample_ms = 0;
                temp_ret = ds18b20_read_temp_tenths(&temp_tenths);
                if (temp_ret == E_OK) {
                    duty = duty_from_temp_tenths(temp_tenths);

                    if (led_enabled) {
                        pwm_apply_duty(duty);
                    }
                    printf("自动模式: temp=%d.%dC, duty=%u%%\n", (int)(temp_tenths / 10), (int)(temp_tenths >= 0 ? (temp_tenths % 10) : (-temp_tenths % 10)), duty);
                } else {
                    printf("WARN: DS18B20 读取失败: ret=%d\n", temp_ret);
                }
            }
        }

        /* 更新前一拍状态，供下次循环做边沿检测 */
        key1_prev = key1_now;
        key2_prev = key2_now;

        /* 1ms 固定节拍：统一作为按键计时基准 */
        board_delay_ms(1, 1);
    }
}

