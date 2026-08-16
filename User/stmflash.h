#ifndef __STMFLASH_H__
#define __STMFLASH_H__
#include <stdint.h>

/* 用户根据芯片型号设置 */
#define STM32_FLASH_SIZE    512         /* STM32 Flash 容量 (KB) */
#define STM32_FLASH_WREN    1           /* Flash 写入使能 (0=禁用, 1=启用) */
#define FLASH_WAITETIME     50000       /* Flash 等待超时 */

#define STM32_FLASH_BASE    0x08000000  /* STM32 Flash 起始地址 */

/* Flash 操作 API */
uint16_t STMFLASH_ReadHalfWord(uint32_t faddr);
void     STMFLASH_Write(uint32_t WriteAddr, uint16_t *pBuffer, uint16_t NumToWrite);
void     STMFLASH_Read(uint32_t ReadAddr, uint16_t *pBuffer, uint16_t NumToRead);

/* 测试辅助 */
void Test_Write(uint32_t WriteAddr, uint16_t WriteData);

#endif
