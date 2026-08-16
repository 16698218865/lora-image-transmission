/**
 ****************************************************************************************************
 * @file        atk_mw1278d_uart.c
 * @author      ����ԭ���Ŷ�(ALIENTEK)
 * @version     V1.0
 * @date        2024-01-28
 * @brief       ATK-MW1278Dģ��UART�ӿ���������
 * @license     Copyright (c) 2020-2032, �������������ӿƼ����޹�˾
 ****************************************************************************************************
 * @attention
 *
 * ʵ��ƽ̨:����ԭ�� STM32F103������
 * ������Ƶ:www.yuanzige.com
 * ������̳:www.openedv.com
 * ��˾��ַ:www.alientek.com
 * �����ַ:openedv.taobao.com
 *
 ****************************************************************************************************
 */

#include "./BSP/ATK_MW1278D/atk_mw1278d_uart.h"
#include "./SYSTEM/usart/usart.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "stm32f1xx_hal_uart.h"


static TIM_HandleTypeDef g_tim_handle;                      /* ATK-MW1278D Timer */
static UART_HandleTypeDef g_uart_handle;                    /* ATK-MW1278D UART */
static struct
{
    uint8_t buf[ATK_MW1278D_UART_RX_BUF_SIZE];              /* ֡���ջ��� */
    struct
    {
        uint16_t len    : 15;                               /* ֡���ճ��ȣ�sta[14:0] */
        uint16_t finsh  : 1;                                /* ֡������ɱ�־��sta[15] */
    } sta;                                                  /* ֡״̬��Ϣ */
} g_uart_rx_frame = {0};                                    /* ATK-MW1278D UART����֡������Ϣ�ṹ�� */
static uint8_t g_uart_tx_buf[ATK_MW1278D_UART_TX_BUF_SIZE]; /* ATK-MW1278D UART���ͻ��� */

/**
 * @brief       ATK-MW1278D UART printf
 * @param       fmt: ����ӡ������
 * @retval      ��
 */
void atk_mw1278d_uart_printf(char *fmt, ...)
{
    va_list ap;
    uint16_t len;
    
    va_start(ap, fmt);
    vsprintf((char *)g_uart_tx_buf, fmt, ap);
    va_end(ap);
    
    len = strlen((const char *)g_uart_tx_buf);
    HAL_UART_Transmit(&g_uart_handle, g_uart_tx_buf, len, HAL_MAX_DELAY);
}

void USART3_Sendstr(uint8_t *str,uint16_t len)
{
	for(int i=0;i<len;i++)
	{
		USART3->DR=str[i];
		while(!(USART3->SR&1<<7)){}
	}
}

/**
 * @brief       ATK-MW1278D UART���¿�ʼ��������
 * @param       ��
 * @retval      ��
 */
void atk_mw1278d_uart_rx_restart(void)
{
    g_uart_rx_frame.sta.len     = 0;
    g_uart_rx_frame.sta.finsh   = 0;
}

/**
 * @brief       ��ȡATK-MW1278D UART���յ���һ֡����
 * @param       ��
 * @retval      NULL: δ���յ�һ֡����
 *              ����: ���յ���һ֡����
 */
uint8_t *atk_mw1278d_uart_rx_get_frame(void)
{
    if (g_uart_rx_frame.sta.finsh == 1)
    {
        g_uart_rx_frame.buf[g_uart_rx_frame.sta.len] = '\0';
        /* 自动消费帧：清除finsh使后续调用返回NULL
           直到TIM6超时完成新帧。防止调用者反复拿到同一帧残留数据 */

        g_uart_rx_frame.sta.finsh = 0;
        return g_uart_rx_frame.buf;
    }
    else
    {
        return NULL;
    }
}

/**
 * @brief       ��ȡATK-MW1278D UART���յ���һ֡���ݵĳ���
 * @param       ��
 * @retval      0   : δ���յ�һ֡����
 *              ����: ���յ���һ֡���ݵĳ���
 */
uint16_t atk_mw1278d_uart_rx_get_frame_len(void)
{
    /* 无条件返回最后完成的帧长度。
       get_frame()自动清除finsh后，sta.len仍保留刚返回的帧长度。
       调用者必须将get_frame_len()与get_frame()返回的指针配对使用，
       在其他时间调用会得到过期数据 */


    return g_uart_rx_frame.sta.len;
}

/**
 * @brief       ATK-MW1278D UART��ʼ��
 * @param       baudrate: UARTͨѶ������
 * @retval      ��
 */
void atk_mw1278d_uart_init(uint32_t baudrate)
{
    g_uart_handle.Instance          = ATK_MW1278D_UART_INTERFACE;   /* ATK-MW1278D UART */
    g_uart_handle.Init.BaudRate     = baudrate;                     /* ������ */
    g_uart_handle.Init.WordLength   = UART_WORDLENGTH_8B;           /* ����λ */
    g_uart_handle.Init.StopBits     = UART_STOPBITS_1;              /* ֹͣλ */
    g_uart_handle.Init.Parity       = UART_PARITY_NONE;             /* У��λ */
    g_uart_handle.Init.Mode         = UART_MODE_TX_RX;              /* �շ�ģʽ */
    g_uart_handle.Init.HwFlowCtl    = UART_HWCONTROL_NONE;          /* ��Ӳ������ */
    g_uart_handle.Init.OverSampling = UART_OVERSAMPLING_16;         /* ������ */
    HAL_UART_Init(&g_uart_handle);                                  /* ʹ��ATK-MW1278D UART
                                                                     * HAL_UART_Init()����ú���HAL_UART_MspInit()
                                                                     * �ú����������ļ�usart.c��
                                                                     */
    g_tim_handle.Instance           = ATK_MW1278D_TIM_INTERFACE;    /* ATK-MW1278D Timer */
    g_tim_handle.Init.Prescaler     = ATK_MW1278D_TIM_PRESCALER - 1;/* Ԥ��Ƶϵ�� */
    g_tim_handle.Init.Period        = 100 - 1;                      /* �Զ���װ��ֵ */
    HAL_TIM_Base_Init(&g_tim_handle);                               /* ��ʼ��Timer����UART���ճ�ʱ��� */
}

/**
 * @brief       ATK-MW1278D Timer��ʼ��MSP�ص�����
 * @param       htim: Timer���ָ��
 * @retval      ��
 */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == ATK_MW1278D_TIM_INTERFACE)
    {
        ATK_MW1278D_TIM_CLK_ENABLE();                       /* ʹ��Timerʱ�� */
        
        HAL_NVIC_SetPriority(ATK_MW1278D_TIM_IRQn, 0, 0);   /* ��ռ���ȼ�0�������ȼ�0 */
        HAL_NVIC_EnableIRQ(ATK_MW1278D_TIM_IRQn);           /* ʹ��Timer�ж� */
        
        __HAL_TIM_ENABLE_IT(&g_tim_handle, TIM_IT_UPDATE);  /* ʹ��Timer�����ж� */
    }
}

/**
 * @brief       ATK-MW1278D Timer�жϻص�����
 * @param       ��
 * @retval      ��
 */
void ATK_MW1278D_TIM_IRQHandler(void)
{
    if (__HAL_TIM_GET_FLAG(&g_tim_handle, TIM_FLAG_UPDATE) != RESET)    /* Timer�����ж� */
    {
        __HAL_TIM_CLEAR_IT(&g_tim_handle, TIM_IT_UPDATE);               /* ��������жϱ�־ */
        g_uart_rx_frame.sta.finsh = 1;                                  /* ���֡������� */
        __HAL_TIM_DISABLE(&g_tim_handle);                               /* ֹͣTimer���� */
    }
}

/**
 * @brief       ATK-MW1278D UART�жϻص�����
 * @param       ��
 * @retval      ��
 */
void ATK_MW1278D_UART_IRQHandler(void)
{
    uint8_t tmp;
//    if(USART3->SR & USART_SR_IDLE)
//		{
//			tmp = USART3->SR;
//			tmp = USART3->DR;
//			
//		}
    if (__HAL_UART_GET_FLAG(&g_uart_handle, UART_FLAG_ORE) != RESET)        /* UART���չ��ش����ж� */
    {
        __HAL_UART_CLEAR_OREFLAG(&g_uart_handle);                           /* ������չ��ش����жϱ�־ */
        (void)g_uart_handle.Instance->SR;                                   /* �ȶ�SR�Ĵ������ٶ�DR�Ĵ��� */
        (void)g_uart_handle.Instance->DR;
    }
    
    if (__HAL_UART_GET_FLAG(&g_uart_handle, UART_FLAG_RXNE) != RESET)       /* UART�����ж� */
    {
        HAL_UART_Receive(&g_uart_handle, &tmp, 1, HAL_MAX_DELAY);           /* UART�������� */
        
        if (g_uart_rx_frame.sta.len < (ATK_MW1278D_UART_RX_BUF_SIZE - 1))   /* �ж�UART���ջ����Ƿ����
                                                                             * ����һλ��������'\0'
                                                                             */
        {
            __HAL_TIM_SET_COUNTER(&g_tim_handle, 0);                        /* ����Timer����ֵ */
            if (g_uart_rx_frame.sta.len == 0)                               /* �����һ֡�ĵ�һ������ */
            {
                __HAL_TIM_ENABLE(&g_tim_handle);                            /* ����Timer���� */
            }
            g_uart_rx_frame.buf[g_uart_rx_frame.sta.len] = tmp;             /* �����յ�������д�뻺�� */
            g_uart_rx_frame.sta.len++;                                      /* ���½��յ������ݳ��� */
        }
        else                                                                /* UART���ջ������ */
        {
            g_uart_rx_frame.sta.len = 0;                                    /* ����֮ǰ�յ������� */
            g_uart_rx_frame.buf[g_uart_rx_frame.sta.len] = tmp;             /* �����յ�������д�뻺�� */
            g_uart_rx_frame.sta.len++;                                      /* ���½��յ������ݳ��� */
        }
    }
}




