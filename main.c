#include "embARC.h"
#include "embARC_debug.h"
#include <stdio.h>
#include <stdint.h>

/* 定义 PWM_TIMER 设备 ID 和 PWM 通道
 * 注意：如果使用的是 IoTDK 开板，Arduino IO 接口上支持 PWM 输出。
 * 这里使用 PWM Timer ID 0 作为演示，您可能需要根据开发板手册确认 IO0 对应的具体的通道号 (FAN_PWM_CH) 
 */
//DEV_GPIO_PTR gpio_fan; // 用于控制风扇的 GPIO 设备指针

// void initial();
// void FanRun();

// int main(void)
// {
//     printf("SmartFan PWM Control Example\n");
//     do {

//     printf("输入1开始工作\n");
//         int choice = scanf("%d", &choice); // 从用户读取输入
//         if (choice == 1) {
//             break;
//         }
//         else {
//             printf("无效的输入，请重新选择。\n");
//         }
//     }while (1);

//     initial(); // 初始化 GPIO 设备
//     FanRun(); // 运行风扇控制逻辑
//     return 0;
// }

// void initial() {
//     gpio_fan = gpio_get_dev(DFSS_GPIO_4B2_ID); // 获取 GPIO 设备指针
//     if (gpio_fan->gpio_open(255) == E_OPNED) {
//         gpio_fan->gpio_control(GPIO_CMD_SET_BIT_DIR_OUTPUT, (void *)1); // 设置 GPIO 为输出模式
//     }
// }

// void FanRun() {
//     gpio_fan->gpio_write(1, 255); // 初始状态，风扇关闭
//     // 五秒钟后风扇关闭
//     for (int i = 0; i < 5; i++) {
//         printf("风扇正在运行... %d秒\n", i + 1);
//         board_delay_ms(1000,1); // 延时1秒
//     }
//     gpio_fan->gpio_write(0, 255); // 风扇关闭
// }

DEV_GPIO_PTR led_gpio; // 用于控制 LED 的 GPIO 设备指针

#define LED_IO0_MASK        (1U << 0)
#define KEY_IO2_MASK        (1U << 2)
#define LONG_PRESS_MS       (1000U)
#define DEBOUNCE_MS         (20U)


void initial();
void pwm_control();

int main(void)
{
    printf("SmartFan PWM Control Example\n");
    do {
        printf("输入1开始工作\n");
        int choice = 0;
        scanf("%d", &choice); // 从用户读取输入
        if (choice == 1) {
            break;
        }
        else {
            printf("无效的输入，请重新选择。\n");
        }
    } while (1);

    initial(); // 初始化 GPIO 设备
    pwm_control(); // 运行 PWM 控制逻辑
    return 0;
}

void initial() {
    led_gpio = gpio_get_dev(DFSS_GPIO_4B2_ID); // 获取 GPIO 设备指针
    if (led_gpio == NULL) {
        printf("ERROR: 无法获取 GPIO 设备\n");
        return;
    }
    
    int32_t result = led_gpio->gpio_open(LED_IO0_MASK | KEY_IO2_MASK);
    printf("GPIO open result: %d\n", result);
    
    if (result == E_OK || result == E_OPNED) {
        led_gpio->gpio_control(GPIO_CMD_SET_BIT_DIR_OUTPUT, (void *)LED_IO0_MASK); // IO0 设置为输出模式
        led_gpio->gpio_control(GPIO_CMD_SET_BIT_DIR_INPUT, (void *)KEY_IO2_MASK); // IO2 设置为输入模式
        printf("GPIO 初始化成功\n");
    } else {
        printf("ERROR: GPIO open 失败，返回值: %d\n", result);
    }
}

void pwm_control(){
    const uint8_t duty_table[3] = {30, 70, 100};
    uint8_t duty_idx = 0;
    uint8_t led_enabled = 1;
    uint8_t key_prev = 1;          // 1=松开, 0=按下
    uint8_t long_handled = 0;
    uint32_t key_val = 0;
    uint32_t press_ms = 0;
    uint32_t pwm_cnt = 0;

    printf("默认亮度30%%，短按切换亮度，长按开关灯\n");

    while (1) {
        uint32_t duty = led_enabled ? duty_table[duty_idx] : 0;
        uint32_t led_level = (pwm_cnt < duty) ? LED_IO0_MASK : 0U;
        uint8_t key_now;

        led_gpio->gpio_write(led_level, LED_IO0_MASK);
        led_gpio->gpio_read(&key_val, KEY_IO2_MASK);
        key_now = (key_val & KEY_IO2_MASK) ? 1 : 0;

        if ((key_prev == 1) && (key_now == 0)) {
            press_ms = 0;
            long_handled = 0;
        }

        if (key_now == 0) {
            press_ms++;
            if ((!long_handled) && (press_ms >= LONG_PRESS_MS)) {
                led_enabled = !led_enabled;
                long_handled = 1;
                printf(led_enabled ? "长按: 开灯\n" : "长按: 关灯\n");
            }
        }

        if ((key_prev == 0) && (key_now == 1)) {
            if ((!long_handled) && (press_ms >= DEBOUNCE_MS)) {
                duty_idx = (duty_idx + 1) % 3;
                printf("亮度切换到 %u%%\n", duty_table[duty_idx]);
            }
            press_ms = 0;
            long_handled = 0;
        }

        key_prev = key_now;
        pwm_cnt = (pwm_cnt + 1) % 100;
        board_delay_ms(1, 1);
    }
}

