/* ================================================================
 * SmartFan LED 硬件 PWM 控制示例
 * ================================================================
 * 功能：
 *   1. 使用硬件 PWM 调光（30%、70%、100%）
 *   2. 短按按键切换亮度档位
 *   3. 长按按键开关灯
 *
 * 说明：
 *   - PWM 输出使用 Arduino PWM 引脚（默认 D3 -> PWM0）
 *   - 按键输入仍使用 GPIO IO2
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
 * 使用 DFSS_GPIO_4B2 的 bit2 作为按键输入
 */
#define KEY_IO2_MASK          (1U << 2)

/* 按键时间常量定义 (单位：ms)
 * LONG_PRESS_MS: 长按判定阈值
 * DEBOUNCE_MS  : 短按最小有效按下时间（过滤抖动）
 */
#define LONG_PRESS_MS         (1000U)
#define DEBOUNCE_MS           (20U)

/* 硬件 PWM 配置
 * FAN_PWM_DEV_ID      : PWM 控制器实例号
 * FAN_PWM_CH          : PWM 通道号
 * FAN_PWM_FREQ_HZ     : PWM 频率，1kHz 通常可避免可见闪烁
 * FAN_PWM_ARDUINO_PIN : 输出引脚复用到 Arduino D3（PWM0）
 */
#define FAN_PWM_DEV_ID        (DW_PWM_TIMER_0_ID)
#define FAN_PWM_CH            (0U)
#define FAN_PWM_FREQ_HZ       (1000U)
#define FAN_PWM_ARDUINO_PIN   (ARDUINO_PIN_3)


void initial();
void pwm_control();
static void pwm_apply_duty(uint32_t duty_percent);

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
    
    /* 启动前的用户交互确认 */
    do {
        printf("输入1开始工作\n");
        int choice = 0;
        scanf("%d", &choice);  // 阻塞等待用户输入，避免上电后立即进入控制循环
        if (choice == 1) {
            break;              // 用户输入 1，开始执行程序
        }
        else {
            printf("无效的输入，请重新选择。\n");
        }
    } while (1);

    initial();
    pwm_control();
    return 0;
}

/* ================================================================
 * 设备初始化函数
 *
 * 功能：
 *   1. 初始化按键 GPIO（IO2 输入）
 *   2. 切换 PWM 引脚复用到 Arduino D3
 *   3. 初始化硬件 PWM 设备并设置默认占空比
 *
 * 失败策略：
 *   - 每一步失败都打印错误并返回
 *   - 调用方继续运行时不会崩溃，但 PWM 可能不可用
 * ================================================================ */
void initial() {
    int32_t result;

    /* 1) 获取 GPIO 设备对象 */
    key_gpio = gpio_get_dev(DFSS_GPIO_4B2_ID);
    if (key_gpio == NULL) {
        printf("ERROR: 无法获取按键 GPIO 设备\n");
        return;
    }

    /* 2) 打开按键位并设置输入方向 */
    result = key_gpio->gpio_open(KEY_IO2_MASK);
    if (result == E_OK || result == E_OPNED) {
        key_gpio->gpio_control(GPIO_CMD_SET_BIT_DIR_INPUT, (void *)KEY_IO2_MASK);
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

    /* 4) 获取 PWM 设备对象 */
    fan_pwm = pwm_timer_get_dev(FAN_PWM_DEV_ID);
    if (fan_pwm == NULL) {
        printf("ERROR: 无法获取 PWM 设备\n");
        return;
    }

    /* 5) 打开 PWM 设备（若已打开，返回 E_OPNED 也视为可用） */
    result = fan_pwm->pwm_timer_open();
    if (result != E_OK && result != E_OPNED) {
        printf("ERROR: PWM open 失败: %d\n", result);
        return;
    }

    /* 6) 设置默认亮度为 30% */
    pwm_apply_duty(30U);
    printf("硬件 PWM 初始化成功: pin=D3, ch=%u, freq=%uHz\n", FAN_PWM_CH, FAN_PWM_FREQ_HZ);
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

/* ================================================================
 * 按键处理主函数（硬件 PWM）
 *
 * 按键处理逻辑：
 *   - 短按（< 1000ms）：切换亮度（30% → 70% → 100% → 30%）
 *   - 长按（>= 1000ms）：开关 LED（全亮 ↔ 全灭）
 *   - 循环节拍 1ms，用于按键消抖与长按计时
 *
 * 状态变量说明：
 *   - duty_idx: 当前亮度档位索引
 *   - led_enabled: 灯使能状态（1=输出档位亮度，0=强制0%）
 *   - key_prev/key_now: 上一拍与当前拍按键电平（1=松开，0=按下）
 *   - long_handled: 本次按下过程是否已经触发过长按事件
 *   - press_ms: 本次连续按下累计时长（毫秒）
 * ================================================================ */
void pwm_control(){
    const uint8_t duty_table[3] = {30, 70, 100};
    uint8_t duty_idx = 0;
    uint8_t led_enabled = 1;
    uint8_t key_prev = 1;
    uint8_t long_handled = 0;
    uint32_t key_val = 0;
    uint32_t press_ms = 0;

    printf("默认亮度30%%，短按切换亮度，长按开关灯\n");

    while (1) {
        uint8_t key_now;

        /* 读取当前按键电平，按键按下为低电平 */
        key_gpio->gpio_read(&key_val, KEY_IO2_MASK);
        key_now = (key_val & KEY_IO2_MASK) ? 1 : 0;

        /* 下降沿：开始一次新的按下过程，重置计时与长按标志 */
        if ((key_prev == 1) && (key_now == 0)) {
            press_ms = 0;
            long_handled = 0;
        }

        /* 按住期间：每 1ms 累计一次按下时长 */
        if (key_now == 0) {
            press_ms++;

            /* 长按只触发一次：防止一直按住时重复开关 */
            if ((!long_handled) && (press_ms >= LONG_PRESS_MS)) {
                led_enabled = !led_enabled;
                long_handled = 1;
                pwm_apply_duty(led_enabled ? duty_table[duty_idx] : 0U);
                printf(led_enabled ? "长按: 开灯\n" : "长按: 关灯\n");
            }
        }

        /* 上升沿：释放按键时决定是否作为短按处理 */
        if ((key_prev == 0) && (key_now == 1)) {
            /* 未触发长按 + 按下时间超过防抖阈值 => 有效短按 */
            if ((!long_handled) && (press_ms >= DEBOUNCE_MS)) {
                duty_idx = (duty_idx + 1) % 3;

                /* 灯处于开启状态时，短按立即更新占空比 */
                if (led_enabled) {
                    pwm_apply_duty(duty_table[duty_idx]);
                }
                printf("亮度切换到 %u%%\n", duty_table[duty_idx]);
            }

            /* 一次按下-释放周期结束，复位过程变量 */
            press_ms = 0;
            long_handled = 0;
        }

        /* 更新前一拍状态，供下次循环做边沿检测 */
        key_prev = key_now;

        /* 1ms 固定节拍：统一作为按键计时基准 */
        board_delay_ms(1, 1);
    }
}

