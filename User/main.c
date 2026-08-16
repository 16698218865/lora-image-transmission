/**
 * 完整固件 v8.0 + KEY2 fix + HSE fallback
 */
#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"
#include "./SYSTEM/usart/usart.h"
#include "./BSP/LED/led.h"
#include "./BSP/KEY/key.h"
#include "./BSP/LCD/lcd.h"
#include "demo.h"
#include "sram.h"

int main(void)
{
    HAL_Init();
    sys_stm32_clock_init(RCC_PLL_MUL9);
    delay_init(72);
    SysTick->CTRL |= 3;
    sram_init();
    usart_init(115200);
    led_init();
    key_init();
    lcd_init();
    LCD_BL(1);
    lcd_clear(WHITE);
    lcd_show_string(10, 10, 240, 16, 16, "STM32 System OK!", BLUE);
    lcd_show_string(10, 30, 240, 16, 12, "72MHz", RED);
    demo_run();
}
