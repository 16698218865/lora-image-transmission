/**
 * @file    stmflash.c
 * @brief   STM32 内部 Flash 底层驱动 (直接寄存器操作, 不依赖 HAL Flash 源文件)
 */
#include "stmflash.h"
#include "stm32f1xx_hal.h"   /* FLASH 外设寄存器定义 */

/* ---- 读半字 (ARMCC V5 -O2 会优化 Flash 读取，必须 -O0) ---- */
#pragma push
#pragma O0
uint16_t STMFLASH_ReadHalfWord(uint32_t faddr)
{
    return *(volatile uint16_t*)faddr;
}
#pragma pop

#if STM32_FLASH_WREN   /* 如果使能写入 */

/* Flash 解锁序列 */
static void flash_unlock(void)
{
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = 0x45670123;
        FLASH->KEYR = 0xCDEF89AB;
    }
}

/* Flash 上锁 */
static void flash_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

/*
 * 等待 Flash 就绪
 * 直接寄存器循环，ST = 约 0.15μs/迭代 @72MHz (含 Flash 等待周期)
 * 页擦除需 20-40ms → timeout 设 ~500ms 安全余量
 * 半字编程需 52-70μs → 同一 timeout 完全够用
 */
#define FLASH_ERASE_TIMEOUT  0x400000UL   /* ~500ms @72MHz */
#define FLASH_PROG_TIMEOUT   0x080000UL   /* ~50ms  @72MHz */

static uint8_t flash_wait_ready(uint32_t timeout)
{
    while (timeout--) {
        if (!(FLASH->SR & FLASH_SR_BSY)) {
            /* 清除 EOP: 参考手册要求两次半字编程间必须清除 */
            if (FLASH->SR & FLASH_SR_EOP) {
                FLASH->SR = FLASH_SR_EOP;
            }
            if (FLASH->SR & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) {
                FLASH->SR = (FLASH_SR_PGERR | FLASH_SR_WRPRTERR);
                return 1;  /* 错误 */
            }
            return 0;  /* 成功 */
        }
    }
    return 2;  /* 超时 */
}

/* 页擦除 */
static uint8_t flash_erase_page(uint32_t page_addr)
{
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR  = page_addr;
    FLASH->CR |= FLASH_CR_STRT;
    if (flash_wait_ready(FLASH_ERASE_TIMEOUT)) return 1;
    FLASH->CR &= ~FLASH_CR_PER;
    return 0;
}

/* 半字编程 */
static uint8_t flash_program_halfword(uint32_t addr, uint16_t data)
{
    FLASH->CR |= FLASH_CR_PG;
    *(volatile uint16_t*)addr = data;
    if (flash_wait_ready(FLASH_PROG_TIMEOUT)) return 1;
    FLASH->CR &= ~FLASH_CR_PG;
    return 0;
}

/* ---- 不检查的写入 (调用者保证扇区已擦除) ---- */
static void STMFLASH_Write_NoCheck(uint32_t WriteAddr, uint16_t *pBuffer, uint16_t NumToWrite)
{
    uint16_t i;
    for (i = 0; i < NumToWrite; i++) {
        flash_program_halfword(WriteAddr, pBuffer[i]);
        WriteAddr += 2;
    }
}

/* 扇区大小: 256KB以下 1KB, 否则 2KB */
#if STM32_FLASH_SIZE < 256
#define STM_SECTOR_SIZE 1024
#else
#define STM_SECTOR_SIZE 2048
#endif

static uint16_t STMFLASH_BUF[STM_SECTOR_SIZE / 2];  /* 最多 2KB 缓冲 */

/* ---- 写入指定长度的 16 位数据 (带扇区擦除管理) ---- */
#pragma push
#pragma O0
void STMFLASH_Write(uint32_t WriteAddr, uint16_t *pBuffer, uint16_t NumToWrite)
{
    uint32_t secpos;
    uint16_t secoff;
    uint16_t secremain;
    uint16_t i;
    uint32_t offaddr;

    if (WriteAddr < STM32_FLASH_BASE ||
        WriteAddr >= (STM32_FLASH_BASE + 1024 * STM32_FLASH_SIZE))
        return;

    __disable_irq();
    flash_unlock();
    offaddr   = WriteAddr - STM32_FLASH_BASE;
    secpos    = offaddr / STM_SECTOR_SIZE;
    secoff    = (offaddr % STM_SECTOR_SIZE) / 2;
    secremain = STM_SECTOR_SIZE / 2 - secoff;

    if (NumToWrite <= secremain) secremain = NumToWrite;

    while (1) {
        STMFLASH_Read(secpos * STM_SECTOR_SIZE + STM32_FLASH_BASE,
                      STMFLASH_BUF, STM_SECTOR_SIZE / 2);
        for (i = 0; i < secremain; i++) {
            if (STMFLASH_BUF[secoff + i] != 0xFFFF) break;
        }
        if (i < secremain) {
            flash_erase_page(secpos * STM_SECTOR_SIZE + STM32_FLASH_BASE);
            for (i = 0; i < secremain; i++) {
                STMFLASH_BUF[i + secoff] = pBuffer[i];
            }
            STMFLASH_Write_NoCheck(secpos * STM_SECTOR_SIZE + STM32_FLASH_BASE,
                                   STMFLASH_BUF, STM_SECTOR_SIZE / 2);
        } else {
            STMFLASH_Write_NoCheck(WriteAddr, pBuffer, secremain);
        }

        if (NumToWrite == secremain) break;
        secpos++;
        secoff = 0;
        pBuffer    += secremain;
        WriteAddr  += secremain * 2;
        NumToWrite -= secremain;
        if (NumToWrite > (STM_SECTOR_SIZE / 2))
            secremain = STM_SECTOR_SIZE / 2;
        else
            secremain = NumToWrite;
    }
    flash_lock();
    __enable_irq();
}
#pragma pop

/* ---- 读取指定长度的半字数 (ARMCC V5 -O2 会优化 Flash 读取，必须 -O0) ---- */
#pragma push
#pragma O0
void STMFLASH_Read(uint32_t ReadAddr, uint16_t *pBuffer, uint16_t NumToRead)
{
    uint16_t i;
    for (i = 0; i < NumToRead; i++) {
        pBuffer[i] = STMFLASH_ReadHalfWord(ReadAddr);
        ReadAddr += 2;
    }
}
#pragma pop

#endif /* STM32_FLASH_WREN */

/* ---- 测试：写一个半字 ---- */
void Test_Write(uint32_t WriteAddr, uint16_t WriteData)
{
    STMFLASH_Write(WriteAddr, &WriteData, 1);
}
