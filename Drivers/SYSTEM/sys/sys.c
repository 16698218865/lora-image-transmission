/**
 * @file    sys.c
 * @brief   System clock init — retries HSE with longer timeout
 */
#include "sys.h"

void sys_stm32_clock_init(uint32_t plln)
{
    HAL_StatusTypeDef ret;
    RCC_OscInitTypeDef rcc_oscinit = {0};
    RCC_ClkInitTypeDef rcc_clkinit = {0};

    /* Try HSE + PLL with multiple attempts (some crystals need more time) */
    for (int attempt = 0; attempt < 3; attempt++) {
        rcc_oscinit.OscillatorType = RCC_OSCILLATORTYPE_HSE;
        rcc_oscinit.HSEState = RCC_HSE_ON;
        rcc_oscinit.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
        rcc_oscinit.PLL.PLLState = RCC_PLL_ON;
        rcc_oscinit.PLL.PLLSource = RCC_PLLSOURCE_HSE;
        rcc_oscinit.PLL.PLLMUL = plln;
        ret = HAL_RCC_OscConfig(&rcc_oscinit);
        if (ret == HAL_OK) break;
        /* Wait a bit and retry */
        for (volatile uint32_t i = 0; i < 100000; i++);
    }

    if (ret == HAL_OK) {
        rcc_clkinit.ClockType = (RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2);
        rcc_clkinit.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
        rcc_clkinit.AHBCLKDivider = RCC_SYSCLK_DIV1;
        rcc_clkinit.APB1CLKDivider = RCC_HCLK_DIV2;
        rcc_clkinit.APB2CLKDivider = RCC_HCLK_DIV1;
        ret = HAL_RCC_ClockConfig(&rcc_clkinit, FLASH_LATENCY_2);
    }
    /* else: HSE+PLL failed — run at HSI 8MHz */
}
