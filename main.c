#include "embARC.h"
#include "embARC_debug.h"
#include <stdio.h>

/* 定义 PWM_TIMER 设备 ID 和 PWM 通道
 * 注意：如果使用的是 IoTDK 开板，Arduino IO 接口上支持 PWM 输出。
 * 这里使用 PWM Timer ID 0 作为演示，您可能需要根据开发板手册确认 IO0 对应的具体的通道号 (FAN_PWM_CH) 
 */
DEV_GPIO_PTR gpio_fan; // 用于控制风扇的 GPIO 设备指针

void initial();
void FanRun();

int main(void)
{
    printf("SmartFan PWM Control Example\n");
    do {

    printf("输入1开始工作\n");
        int choice = scanf("%d", &choice); // 从用户读取输入
        if (choice == 1) {
            break;
        }
        else {
            printf("无效的输入，请重新选择。\n");
        }
    }while (1);

    initial(); // 初始化 GPIO 设备
    FanRun(); // 运行风扇控制逻辑
    return 0;
}

void initial() {
    gpio_fan = gpio_get_dev(DFSS_GPIO_4B2_ID); // 获取 GPIO 设备指针
    if (gpio_fan->gpio_open(255) == E_OPNED) {
        gpio_fan->gpio_control(GPIO_CMD_SET_BIT_DIR_OUTPUT, (void *)1); // 设置 GPIO 为输出模式
    }
}

void FanRun() {
    gpio_fan->gpio_write(1, 255); // 初始状态，风扇关闭
    // 五秒钟后风扇关闭
    for (int i = 0; i < 5; i++) {
        printf("风扇正在运行... %d秒\n", i + 1);
        board_delay_ms(1000,1); // 延时1秒
    }
    gpio_fan->gpio_write(0, 255); // 风扇关闭
}