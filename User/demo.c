/**
 * @file    demo.c
 * @brief   LoRa 图像传输 — 主机接收解码显示/SD存储 + 从机拍照压缩发送
 */
#include "demo.h"
#include "./BSP/lcd/lcd.h"
#include "./BSP/led/led.h"
#include "./BSP/KEY/key.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/ATK_MW1278D/atk_mw1278d.h"
#include "./BSP/ATK_MC2640/atk_mc2640.h"
#include "./BSP/ATK_MC2640/atk_mc2640_sccb.h"
#include "./BSP/SDIO/sdio_sdcard.h"
#include "./MALLOC/malloc.h"
#include "base64.h"
#include "stm32f1xx_hal_flash.h"
#include "stm32f1xx_hal_flash_ex.h"
#include "stmflash.h"
#include "tjpgd.h"


/* 信道持久化存储（Flash 末页, 使用 STMFLASH 底层驱动） */
#define ROM_CH_ADDR     ((uint32_t)0x0801F000)  /* FLASH Page 62 */
#define ROM_CH_MAGIC    0xC4A11E1D

volatile uint32_t g_dbg_magic_rd;
volatile uint32_t g_dbg_ch_rd;

/* ARMCC V5 -O2 会把 buf[0]|buf[1]<<16 错误优化，必须 -O0 */
#pragma push
#pragma O0
static uint8_t rom_load_channel(void)
{
    uint16_t buf[4];
    uint32_t magic;
    uint8_t  ch;
    STMFLASH_Read(ROM_CH_ADDR, buf, 4);
    magic = (uint32_t)buf[0] | ((uint32_t)buf[1] << 16);
    g_dbg_magic_rd = magic;
    if (magic != ROM_CH_MAGIC) return 19;
    ch = (uint8_t)(buf[2] & 0xFF);
    g_dbg_ch_rd = ch;
    if (ch <= 31) return ch;
    return 19;
}
#pragma pop

static void rom_save_channel(uint8_t ch)
{
    uint16_t buf[3];
    buf[0] = (uint16_t)(ROM_CH_MAGIC & 0xFFFF);
    buf[1] = (uint16_t)(ROM_CH_MAGIC >> 16);
    buf[2] = (uint16_t)ch;
    STMFLASH_Write(ROM_CH_ADDR, buf, 3);
}
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ===== CRC16-CCITT 查表法 ===== */
static uint16_t crc16_calc(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFF;
    uint32_t i;
    for (i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        uint8_t j;
        for (j = 0; j < 8; j++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else crc <<= 1;
        }
    }
    return crc;
}

/* ========== SR选择重传协议命令 ========== */
#define CMD_REQ         "?REQ?"         /* 主机→从机：请求拍照 (5B) */
#define CMD_DAT         "?DAT?"         /* 从机→主机：数据帧 (5B+1Bpkt+256Bdata+2Bcrc=264B) */
#define CMD_ACK         "?ACK?"         /* 主机→从机：窗口确认 (5B+10B位图=15B) */
#define CMD_DONE        "?DONE?"        /* 从机→主机：全部发完 (5B) */
#define CMD_NOK         "?NOK?"         /* 主机→从机：收全确认 (5B) */
#define CMD_WIN         "?WIN?"         /* 从机→主机：窗口完成，请求ACK (5B) */
#define CMD_PHO         "?PHO?"         /* JPEG旧协议 (MODE_JPEG用) */
#define CMD_NAK         "?NAK?"         /* JPEG旧协议 (MODE_JPEG用) */

/* ========== 远程控制协议命令（主机→从机） ========== */
#define CMD_CHN         "?CHN?"         /* 主机→从机：切换信道 (5B+1B信道号=6B) */
#define CMD_RST         "?RST?"         /* 主机→从机：远程重启 (5B) */
#define CMD_STS         "?STS?"         /* 主机→从机：查询状态 (5B) */
#define CMD_OK          "?OK?"          /* 从机→主机：确认/状态回复 (5B+数据) */

#define IMG_WIDTH       320
#define IMG_HEIGHT      240
#define RAW_SIZE        (IMG_WIDTH * IMG_HEIGHT * 2)   /* 153600 */
#define SEND_CHUNK      256                             /* 每包256B */
#define BLOCK_SIZE      2048                            /* 每块2KB */
#define PKTS_PER_BLOCK  (BLOCK_SIZE / SEND_CHUNK)       /* 8包/块 */
#define TOTAL_BLOCKS    (RAW_SIZE / BLOCK_SIZE)          /* 75块 */
#define WIN_SIZE        4                               /* 滑动窗口大小 */
#define DAT_FRAME_LEN   (5 + 1 + 1 + SEND_CHUNK + 2)    /* 265B: ?DAT?+blk+pkt+data+crc16 */
#define ACK_FRAME_LEN   (5 + 10)                        /* 15B: ?ACK?+bitmap */
#define ACK_TIMEOUT_MS  5000                            /* 等ACK超时5秒 */
#define PKT_DELAY_MS    150                             /* 包间延时(原200ms, 150ms提速约25%) */

/* JPEG模式 (0=禁用) */
#define MODE_JPEG       1

#if MODE_JPEG
#define JPEG_BUF_SIZE   65536
#define JPEG_WORK_SIZE  4096
struct jpeg_io {
    uint8_t *jpeg_data;
    uint32_t jpeg_len;
    uint32_t jpeg_off;
    uint8_t *rgb565;
    uint32_t stride;
};
#else
/* JPEG_BUF_SIZE 始终需要（master PHO handler 使用它判断 JPEG 长度合法性） */
#define JPEG_BUF_SIZE   65536
#endif

/* ========== SD 卡存储布局 ========== */
#define SD_PHOTO_CNT_SEC    4       /* 扇区4: 照片计数(uint32_t) */
#define SD_LORA_CH_SEC      5       /* 扇区5: LoRa信道(magic+ch, 8字节) */
#define SD_PHOTO_DATA_SEC   100     /* 扇区100+: 照片数据 */
#define SD_SECTORS_PER_PHOTO 300    /* 每张照片300扇区=150KB */
#define SD_CH_MAGIC         0xC4A11E1Du  /* 有效信道记录的魔数 */

/* ========== 超时 ========== */
#define RX_TIMEOUT_MS       10000   /* 接收超时10秒 */
#define RX_STALL_MS         5000    /* 5秒停滞 */

/* ========== LoRa 配置参数 ========== */
#define LORA_ADDR       0
#define LORA_WLRATE     ATK_MW1278D_WLRATE_19K2
#define LORA_CHANNEL    19
#define LORA_TPOWER     ATK_MW1278D_TPOWER_14DBM
#define LORA_WORKMODE   ATK_MW1278D_WORKMODE_NORMAL
#define LORA_TMODE      ATK_MW1278D_TMODE_TT
#define LORA_WLTIME     ATK_MW1278D_WLTIME_1S
#define LORA_UARTRATE   ATK_MW1278D_UARTRATE_115200BPS
#define LORA_UARTPARI   ATK_MW1278D_UARTPARI_NONE

static uint8_t  g_sd_ok = 0;
static uint8_t  g_lora_ch = LORA_CHANNEL;
static uint8_t  g_ch_original = LORA_CHANNEL;  /* 记录进入设置前的信道值，退出时判断是否需要保存 */
static uint8_t  g_settings_mode = 0;    /* 0=首页  1=信道设置  2=SD浏览 */
static char     g_debug_info[40] = "";  /* 主机首页顶部显示的历史调试信息 */

/* ===== SWD 实时调试变量（通过 probe-rs 读取） ===== */
volatile uint32_t g_dbg_role        = 0;   /* 1=主机  2=从机 */
volatile uint32_t g_dbg_slave_sent  = 0;   /* 从机：已发送的Base64字节数 */
volatile uint32_t g_dbg_slave_chunks= 0;   /* 从机：已发完整包数 */
volatile uint32_t g_dbg_slave_state = 0;   /* 0等待 1拍照 2发送 3等NOK 4完成 */
volatile uint32_t g_dbg_master_off  = 0;   /* 主机：当前接收偏移 */
volatile uint32_t g_dbg_master_frames=0;   /* 主机：已接收UART帧数 */
volatile uint32_t g_dbg_master_last_len=0; /* 主机：最后一帧长度 */
volatile uint32_t g_dbg_master_state = 0;  /* 0等待 1接收 2完成 3解码失败 */
volatile uint32_t g_dbg_master_decoded=0;  /* 主机：Base64解码后的原始长度 */
volatile uint8_t* g_dbg_rcv_buf = 0;       /* 主机：接收缓冲区指针，供SWD转储 */
volatile uint8_t* g_dbg_raw_buf = 0;       /* 主机：原始数据(RGB565)指针 */
volatile uint8_t* g_dbg_rgb565_buf = 0;    /* 主机：RGB565缓冲区指针 */
volatile uint32_t g_dbg_first_eq_pos = 0xFFFFFFFFu; /* 主机：数据流中第一个'='的位置 */
volatile uint32_t g_dbg_first_bad_pos = 0xFFFFFFFFu;/* 主机：第一个非Base64字符的位置 */
volatile uint8_t  g_dbg_first_bad_byte = 0;
volatile uint32_t g_dbg_last_tick = 0;   /* 最后接收时间戳快照，用于超时调试 */
volatile uint32_t g_dbg_force_req = 0;   /* 通过SWD写1触发从机拍照 */

/* ===== 传输统计变量 ===== */
static uint8_t  g_crc_err_cnt = 0;      /* CRC错误块数 */
static uint8_t  g_retx_cnt = 0;         /* 重传总块数 */

/* ===== 断点续传状态 ===== */
static uint8_t  s_paused = 0;           /* 1=有暂停的传输待恢复 */
static uint8_t  s_pause_bitmap[10];     /* 暂停时的块位图 */
static uint32_t s_pause_done = 0;       /* 暂停时已收块数 */
static uint8_t *s_pause_buf = NULL;     /* 暂停时的图像缓冲区(不释放) */

/* ===== 从机续传: 保留最后一次图像 ===== */
static uint8_t *s_slave_img_buf = NULL; /* 从机最后图像(用于续传重发) */

/* (sd_load_channel/sd_save_channel 已废弃) */

/* 切换 LoRa 信道 — 全参数重配，防止 exit_config 后模块从内部 ROM 恢复默认值 */
static void lora_set_channel(uint8_t ch)
{
    uint32_t t0;
    if (ch > 31) ch = 0;
    g_lora_ch = ch;

    /* 等待模块空闲，超时 1 秒 */
    t0 = HAL_GetTick();
    while (atk_mw1278d_free() != ATK_MW1278D_EOK) {
        if (HAL_GetTick() - t0 > 1000) break;
        delay_ms(1);
    }

    atk_mw1278d_enter_config();
    delay_ms(15);

    /* 全参数重配：一次性写入全部 7 个参数，与 lora_init_hw() 保持一致。
     * 如果只改信道（WLRATE），exit_config 后模块可能从内部存储恢复其他参数
     * 的默认值，导致两台设备信道相同但地址/模式等不匹配 → 无法通信。
     * 不检测返回值 —— init 相同的参数能过这里就能过，避免阻塞用户体验 */
    atk_mw1278d_addr_config(LORA_ADDR);
    atk_mw1278d_wlrate_channel_config(LORA_WLRATE, g_lora_ch);
    atk_mw1278d_tpower_config(LORA_TPOWER);
    atk_mw1278d_workmode_config(LORA_WORKMODE);
    atk_mw1278d_tmode_config(LORA_TMODE);
    atk_mw1278d_wltime_config(LORA_WLTIME);
    atk_mw1278d_uart_config(LORA_UARTRATE, LORA_UARTPARI);
    delay_ms(15);

    atk_mw1278d_exit_config();
    delay_ms(120);  /* 等模块射频重启 (手册建议 >100ms) */

    /* 排空模块启动消息（模拟 init 中的 drain_at_responses） */
    for (int i = 0; i < 10; i++) {
        uint8_t *f = atk_mw1278d_uart_rx_get_frame();
        if (f) {
            atk_mw1278d_uart_rx_restart();
            delay_ms(20);
        } else break;
    }
    atk_mw1278d_uart_rx_restart();
}

/* ========== LoRa 初始化 ========== */
static uint8_t lora_init_hw(void)
{
    uint8_t ret;

    /* 先尝试115200（正常情况） */
    ret = atk_mw1278d_init(115200);
    if (ret == 0) goto lora_config;

    /* 115200失败，模块可能被改为9600（之前被AT+DEFAULT改了），再试9600 */
    ret = atk_mw1278d_init(9600);
    if (ret) return 1;  /* 9600也失败，模块不存在 */

    /* 在9600下先设置为115200 */
    atk_mw1278d_enter_config();
    ret = atk_mw1278d_uart_config(ATK_MW1278D_UARTRATE_115200BPS, LORA_UARTPARI);
    atk_mw1278d_exit_config();
    if (ret) return 2;  /* AT命令失败 */

    /* 重新以115200初始化 */
    ret = atk_mw1278d_init(115200);
    if (ret) return 3;  /* 115200重新初始化失败 */

lora_config:
    /* 配置所有参数 */
    atk_mw1278d_enter_config();
    ret  = atk_mw1278d_addr_config(LORA_ADDR);
    ret += atk_mw1278d_wlrate_channel_config(LORA_WLRATE, g_lora_ch);
    ret += atk_mw1278d_tpower_config(LORA_TPOWER);
    ret += atk_mw1278d_workmode_config(LORA_WORKMODE);
    ret += atk_mw1278d_tmode_config(LORA_TMODE);
    ret += atk_mw1278d_wltime_config(LORA_WLTIME);
    ret += atk_mw1278d_uart_config(LORA_UARTRATE, LORA_UARTPARI);
    atk_mw1278d_exit_config();
    if (ret) return 4;  /* AT参数配置失败 */

    atk_mw1278d_uart_rx_restart();
    return 0;  /* 成功 */
}

/* 排空初始化后LoRa模块残留的AT响应帧 */
static void drain_at_responses(void)
{
    atk_mw1278d_uart_rx_restart();
    delay_ms(100);
    for (int dr = 0; dr < 10; dr++) {
        uint8_t *rf = atk_mw1278d_uart_rx_get_frame();
        if (rf) atk_mw1278d_uart_rx_restart();
        else break;
        delay_ms(20);
    }
}

/* ===== UI布局常量 (320x480) ===== */
/* y=0~27:    顶部信息栏(角色, 24px字体+背景色条, 延伸到图像边框) */
/* y=27~272:  图像边框(3px) */
/* y=30~269:  图像/预览区域(320x240) */
/* y=274~:    状态信息区(24px字体) */
/* y=460~479: 底部信息栏(CH+SD) */
#define UI_IMG_Y        30      /* 图像区起始y(预留顶部给标题) */
#define UI_FOOTER_Y     462
#define UI_STATUS_Y     274
#define UI_STATUS_CLEAR_Y2 384  /* 状态信息区清屏下边界 */
#define UI_PROGRESS_X   20
#define UI_PROGRESS_Y   (UI_STATUS_Y + 40)
#define UI_PROGRESS_W   280
#define UI_PROGRESS_H   12

/* 主从机配色方案 */
#define CLR_MASTER_BG   DARKBLUE    /* 主机标题背景: 深蓝 */
#define CLR_MASTER_TXT  WHITE       /* 主机标题文字: 白色 */
#define CLR_SLAVE_BG    0x6011      /* 从机标题背景: 紫灰 */
#define CLR_SLAVE_TXT   WHITE       /* 从机标题文字: 白色 */
#define CLR_INFO_BG     LGRAY       /* 信息区背景: 浅灰 */

static uint8_t g_is_slave = 0;  /* 0=主机  1=从机, 用于footer配色 */

/* 顶部信息栏: 角色名 (24px字体 + 彩色背景) */
static void ui_draw_header(char *role)
{
    uint16_t bg, fg;
    uint16_t old_bg = g_back_color;
    lcd_scan_dir(DFT_SCAN_DIR);
    if (strcmp(role, "MASTER") == 0 || strcmp(role, "SETTINGS") == 0) {
        bg = CLR_MASTER_BG; fg = CLR_MASTER_TXT;
    } else {
        bg = CLR_SLAVE_BG;  fg = CLR_SLAVE_TXT;
    }
    /* 背景填充 (延伸到图像边框y=27, 消除间隙) */
    lcd_fill(0, 0, lcddev.width - 1, UI_IMG_Y - 3, bg);
    /* 居中文字 (24px字体, 每字符宽12px) */
    g_back_color = bg;
    {
        uint16_t tw = strlen(role) * 12;
        uint16_t tx = (lcddev.width - tw) / 2;
        lcd_show_string(tx, 0, tw, 24, 24, role, fg);
    }
    g_back_color = old_bg;
}

/* 顶部信息栏: 图像预览界面专用 (区分主从机, 居中显示) */
static void ui_draw_header_preview(uint8_t is_master)
{
    uint16_t old_bg = g_back_color;
    char *title;
    uint16_t bg, fg;
    lcd_scan_dir(DFT_SCAN_DIR);
    if (is_master) {
        bg = CLR_MASTER_BG; fg = CLR_MASTER_TXT;
        title = "Preview-Master";
    } else {
        bg = CLR_SLAVE_BG;  fg = CLR_SLAVE_TXT;
        title = "Preview-Slave";
    }
    lcd_fill(0, 0, lcddev.width - 1, UI_IMG_Y - 3, bg);
    g_back_color = bg;
    {
        uint16_t tw = strlen(title) * 12;
        uint16_t tx = (lcddev.width - tw) / 2;
        lcd_show_string(tx, 0, tw, 24, 24, title, fg);
    }
    g_back_color = old_bg;
}

/* 底部信息栏: CH + SD (背景色与顶部标题一致) */
static void ui_draw_footer(void)
{
    uint16_t old_bg = g_back_color;
    uint16_t footer_bg = g_is_slave ? CLR_SLAVE_BG : DARKBLUE;
    lcd_scan_dir(DFT_SCAN_DIR);
    /* 底部背景 */
    lcd_fill(0, UI_FOOTER_Y - 2, lcddev.width - 1, UI_FOOTER_Y - 1, LGRAY);
    lcd_fill(0, UI_FOOTER_Y, lcddev.width - 1, 479, footer_bg);
    /* 设置文字背景色与填充色一致 */
    g_back_color = footer_bg;
    lcd_show_string(10, UI_FOOTER_Y, 60, 16, 16, "CH:", WHITE);
    lcd_show_num(34, UI_FOOTER_Y, g_lora_ch, 2, 16, WHITE);
    if (g_sd_ok) {
        lcd_show_string(lcddev.width - 55, UI_FOOTER_Y, 60, 16, 16, "SD:OK", GREEN);
    } else {
        lcd_show_string(lcddev.width - 55, UI_FOOTER_Y, 60, 16, 16, "SD:NO", RED);
    }
    g_back_color = old_bg;
}

/* 居中显示24px文字 (每字符宽12px) */
static void ui_show_centered24(uint16_t y, const char *text, uint16_t color)
{
    uint16_t tw = strlen(text) * 12;
    uint16_t tx = (lcddev.width - tw) / 2;
    lcd_show_string(tx, y, tw, 24, 24, (char *)text, color);
}

static void ui_draw_progress_bar(uint8_t pct)
{
    uint16_t fill_w;

    if (pct > 100) pct = 100;
    fill_w = (uint16_t)((uint32_t)(UI_PROGRESS_W - 4) * pct / 100);
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(UI_PROGRESS_X, UI_PROGRESS_Y,
             UI_PROGRESS_X + UI_PROGRESS_W - 1,
             UI_PROGRESS_Y + UI_PROGRESS_H - 1, GRAY);
    lcd_fill(UI_PROGRESS_X + 1, UI_PROGRESS_Y + 1,
             UI_PROGRESS_X + UI_PROGRESS_W - 2,
             UI_PROGRESS_Y + UI_PROGRESS_H - 2, WHITE);
    if (fill_w > 0) {
        lcd_fill(UI_PROGRESS_X + 2, UI_PROGRESS_Y + 2,
                 UI_PROGRESS_X + 1 + fill_w,
                 UI_PROGRESS_Y + UI_PROGRESS_H - 3, BLUE);
    }
}

/* 图像区域边框 (仅边框, 不画文字) */
static void ui_draw_frame(void)
{
    lcd_scan_dir(DFT_SCAN_DIR);
    /* 3px 边框: 上/下/左/右 */
    lcd_fill(0, UI_IMG_Y - 3, lcddev.width - 1, UI_IMG_Y - 1, GRAY);
    lcd_fill(0, UI_IMG_Y + IMG_HEIGHT, lcddev.width - 1, UI_IMG_Y + IMG_HEIGHT + 2, GRAY);
    lcd_fill(0, UI_IMG_Y - 3, 2, UI_IMG_Y + IMG_HEIGHT + 2, GRAY);
    lcd_fill(lcddev.width - 3, UI_IMG_Y - 3, lcddev.width - 1, UI_IMG_Y + IMG_HEIGHT + 2, GRAY);
}

/* 首页占位: 边框 + "No Signal" 提示 (仅无图时使用) */
static void ui_draw_frame_placeholder(void)
{
    ui_draw_frame();
    lcd_show_string(112, UI_IMG_Y + 112, 96, 16, 16, "No Signal", GRAY);
}

/* 进入信道设置界面 */
static void lcd_enter_settings(uint8_t ch, uint8_t sd_ok, uint32_t photo_cnt)
{
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_clear(WHITE);
    ui_draw_header("SETTINGS");
    /* 信道显示 (居中) */
    {
        uint16_t ch_x = (lcddev.width - 80) / 2;
        lcd_show_string(ch_x, 100, 48, 32, 32, "CH:", DARKBLUE);
        lcd_show_num(ch_x + 48, 100, ch, 2, 32, DARKBLUE);
    }
    (void)sd_ok; (void)photo_cnt;
    ui_draw_footer();
}

/* 更新信道数字显示 (居中) */
static void lcd_update_ch(uint8_t ch)
{
    uint16_t ch_x = (lcddev.width - 80) / 2;
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(ch_x + 48, 100, ch_x + 80, 131, WHITE);
    lcd_show_num(ch_x + 48, 100, ch, 2, 32, BLUE);
}

/* ========== 摄像头初始化 ========== */
static uint8_t camera_init(void)
{
    uint8_t ret = atk_mc2640_init();
    ret |= atk_mc2640_set_output_size(IMG_WIDTH, IMG_HEIGHT);
    ret |= atk_mc2640_set_output_format(ATK_MC2640_OUTPUT_FORMAT_RGB565);
    if (ret) return 1;
    if (lcddev.width == 320) {
        atk_mc2640_set_output_speed(3, 15);
    } else {
        atk_mc2640_set_output_speed(15, 4);
    }
    atk_mc2640_set_light_mode(ATK_MC2640_LIGHT_MODE_SUNNY);
    atk_mc2640_set_color_saturation(ATK_MC2640_COLOR_SATURATION_1);
    atk_mc2640_set_brightness(ATK_MC2640_BRIGHTNESS_1);
    atk_mc2640_set_contrast(ATK_MC2640_CONTRAST_2);
    atk_mc2640_set_special_effect(ATK_MC2640_SPECIAL_EFFECT_NORMAL);
    /* OV2640传感器复位默认方向（无硬件镜像） */
    atk_mc2640_sccb_3_phase_write(0x60, 0xFF, 0x01);
    atk_mc2640_sccb_3_phase_write(0x60, 0x04, 0x00);
    atk_mc2640_sccb_3_phase_write(0x60, 0xFF, 0x00);
    return 0;
}

/* 等待VSYNC同步 */
static void sync_vsync(void)
{
    uint32_t t = 5000000;
    while (GPIOD->IDR & GPIO_PIN_6) { if (--t == 0) break; }
    t = 5000000;
    while (!(GPIOD->IDR & GPIO_PIN_6)) { if (--t == 0) break; }
    t = 5000000;
    while (GPIOD->IDR & GPIO_PIN_6) { if (--t == 0) break; }
}

/* VSYNC同步 + LCD重置为预览模式 */
static void demo_reset_lcd(void)
{
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_set_cursor(0, UI_IMG_Y);
    lcd_write_ram_prepare();
}

/* ========== 发送 ========== */
/* LoRa模块发送数据 */
static void send_data(const uint8_t *d, uint16_t len)
{
    /* 等待模块空闲再发送 */
    uint32_t t = 100000;
    while (atk_mw1278d_free() != ATK_MW1278D_EOK) {
        if (--t == 0) break;
        delay_us(10);
    }
    /* 关中断发送，防止与RX ISR竞争 */
    __disable_irq();
    for (uint16_t i = 0; i < len; i++) {
        uint32_t tout = 500000;
        while (!(USART3->SR & (1 << 7))) { if (--tout == 0) { __enable_irq(); return; } }
        USART3->DR = d[i];
    }
    {
        uint32_t tout = 500000;
        while (!(USART3->SR & (1 << 6))) { if (--tout == 0) { __enable_irq(); return; } }
    }
    /* 清除可能的接收错误标志 */
    if (USART3->SR & (1 << 3)) {
        (void)USART3->SR;
        (void)USART3->DR;
    }
    __enable_irq();
    /* 三步AUX握手 */
    {
        uint32_t tw = 500;
        while (--tw && atk_mw1278d_free() == ATK_MW1278D_EOK) { delay_ms(1); }
    }
    {
        uint32_t tout = (uint32_t)len * 3 + 500;
        while (--tout && atk_mw1278d_free() != ATK_MW1278D_EOK) { delay_ms(1); }
    }
    delay_ms(80);
}

static uint8_t request_peer_channel_change(uint8_t new_ch)
{
    uint8_t frame[6];
    uint16_t tick;

    if (new_ch > 31) return 2;

    atk_mw1278d_uart_rx_restart();
    memcpy(frame, CMD_CHN, 5);
    frame[5] = new_ch;

    for (tick = 0; tick < 300; tick++) {
        if ((tick % 80) == 0) {
            send_data(frame, sizeof(frame));
        }
        uint8_t *rp = atk_mw1278d_uart_rx_get_frame();
        if (rp) {
            uint16_t len = atk_mw1278d_uart_rx_get_frame_len();
            if (len >= 5 && memcmp(rp, CMD_OK, 5) == 0) {
                atk_mw1278d_uart_rx_restart();
                delay_ms(400);
                lora_set_channel(new_ch);
                rom_save_channel(new_ch);
                return 0;
            }
            atk_mw1278d_uart_rx_restart();
        }
        delay_ms(10);
    }
    return 1;
}

static void accept_peer_channel_change(uint8_t new_ch)
{
    uint8_t retry;

    for (retry = 0; retry < 3; retry++) {
        send_data((uint8_t *)CMD_OK, 5);
        delay_ms(20);
    }
    delay_ms(120);
    lora_set_channel(new_ch);
    rom_save_channel(new_ch);
}


/* ========== SD 卡存储 ========== */
/* 返回照片数量。读取失败或数据异常返回 0 */
static uint32_t sd_get_photo_count(void)
{
    uint8_t buf[512];
    uint32_t cnt;
    if (!g_sd_ok) return 0;
    if (SD_ReadDisk(buf, SD_PHOTO_CNT_SEC, 1)) return 0;
    cnt = *(uint32_t*)buf;
    if (cnt > 9999) return 0;
    return cnt;
}

static uint8_t sd_save_photo(uint8_t *data, uint32_t len)
{
    uint32_t cnt, sec;
    uint8_t buf[512];
    uint32_t total_sec;

    if (!g_sd_ok) { return 1; }
    if (len > SD_SECTORS_PER_PHOTO * 512) { return 1; }

    if (SD_ReadDisk(buf, SD_PHOTO_CNT_SEC, 1)) { return 1; }
    cnt = *(uint32_t*)buf;
    if (cnt >= 9999) { return 1; }

    sec = SD_PHOTO_DATA_SEC + cnt * SD_SECTORS_PER_PHOTO;
    total_sec = (len + 511) / 512;
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, "Save: 0%   ", DARKBLUE);
    for (uint32_t i = 0; i < total_sec; i++) {
        if (SD_WriteDisk(data + i * 512, sec + i, 1)) {
            return 1;
        }
        if ((i % 10) == 0 || i == total_sec - 1) {
            uint8_t pct = (uint8_t)((i + 1) * 100 / total_sec);
            char p[20];
            snprintf(p, 20, "Save: %d%%   ", pct);
            lcd_scan_dir(DFT_SCAN_DIR);
            lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, p, DARKBLUE);
        }
    }

    cnt++;
    memcpy(buf, &cnt, 4);
    if (SD_WriteDisk(buf, SD_PHOTO_CNT_SEC, 1)) {
        if (SD_WriteDisk(buf, SD_PHOTO_CNT_SEC, 1)) {
            lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, "Save Err(cnt)", RED);
            return 1;
        }
    }
    {
        uint8_t verify[512];
        if (SD_ReadDisk(verify, SD_PHOTO_CNT_SEC, 1) || *(uint32_t*)verify != cnt) {
            SD_WriteDisk(buf, SD_PHOTO_CNT_SEC, 1);
        }
    }
    lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, "Save OK     ", GREEN);
    return 0;
}

/* SD 卡照片计数启动校验 */
static uint32_t sd_validate_photo_count(void)
{
    uint8_t buf[512];
    uint32_t cnt;
    uint32_t recovered = 0;

    if (!g_sd_ok) return 0;

    if (SD_ReadDisk(buf, SD_PHOTO_CNT_SEC, 1)) {
        cnt = 0;
        SD_WriteDisk((uint8_t*)&cnt, SD_PHOTO_CNT_SEC, 1);
        return 0;
    }
    cnt = *(uint32_t*)buf;

    if (cnt <= 9999) return cnt;

    for (uint32_t i = 0; i < 9999; i++) {
        uint32_t sec = SD_PHOTO_DATA_SEC + i * SD_SECTORS_PER_PHOTO;
        if (SD_ReadDisk(buf, sec, 1)) break;

        uint8_t all_zero = 1, all_ff = 1;
        for (uint32_t j = 0; j < 512; j++) {
            if (buf[j] != 0x00) all_zero = 0;
            if (buf[j] != 0xFF) all_ff = 0;
            if (!all_zero && !all_ff) break;
        }
        if (all_zero || all_ff) break;

        recovered = i + 1;
    }

    cnt = recovered;
    SD_WriteDisk((uint8_t*)&cnt, SD_PHOTO_CNT_SEC, 1);

    return cnt;
}

#if MODE_JPEG
/* ==== JPEG 拍照 ==== */
static uint32_t capture_jpeg(uint8_t *buf, uint32_t max_len)
{
    uint32_t cnt = 0, timeout;
    timeout = 10000000; while (!ATK_MC2640_READ_VSYNC()) { if (--timeout == 0) return 0; }
    timeout = 10000000; while (ATK_MC2640_READ_VSYNC()) { if (--timeout == 0) return 0; }
    timeout = 10000000; while (!ATK_MC2640_READ_VSYNC()) { if (--timeout == 0) return 0; }
    timeout = 10000000; while (!ATK_MC2640_READ_HREF()) { if (--timeout == 0) return 0; }
    timeout = 500000; while (ATK_MC2640_READ_PCLK() != 0) { if (--timeout == 0) break; }
    while (cnt < max_len) {
        timeout = 500000;
        while (ATK_MC2640_READ_PCLK() == 0) { if (--timeout == 0 || cnt >= max_len) break; }
        if (timeout == 0) break;
        buf[cnt++] = (uint8_t)(GPIOC->IDR & 0xFF);
        timeout = 500000;
        while (ATK_MC2640_READ_PCLK() != 0) { if (--timeout == 0 || cnt >= max_len) break; }
        if (timeout == 0) break;
        if (cnt >= 1024 && buf[cnt-2] == 0xFF && buf[cnt-1] == 0xD9) {
            if (cnt >= 4 && buf[0] == 0xFF && buf[1] == 0xD8) break;
        }
        if (cnt > 1000 && ATK_MC2640_READ_VSYNC()) break;
    }
    return cnt;
}
static uint16_t jpeg_in(JDEC *jd, uint8_t *buf, uint16_t len)
{
    struct jpeg_io *io = (struct jpeg_io *)jd->device;
    uint32_t r = io->jpeg_len - io->jpeg_off;
    uint16_t n = (len < r) ? len : (uint16_t)r;
    if (n) { memcpy(buf, io->jpeg_data + io->jpeg_off, n); io->jpeg_off += n; }
    return n;
}
static uint16_t jpeg_out(JDEC *jd, void *data, JRECT *rect)
{
    struct jpeg_io *io = (struct jpeg_io *)jd->device;
    uint16_t *pix = (uint16_t *)data;   /* JD_FORMAT=1: RGB565, 行优先 */
    uint16_t x0 = rect->left, y0 = rect->top;
    uint16_t w = rect->right - x0 + 1, h = rect->bottom - y0 + 1;
    (void)jd;
    for (uint16_t ly = 0; ly < h; ly++) {
        for (uint16_t lx = 0; lx < w; lx++) {
            uint16_t p = pix[ly * w + lx];
            uint32_t off = (y0 + ly) * io->stride + (IMG_WIDTH - 1 - x0 - lx) * 2;
            io->rgb565[off] = (uint8_t)(p & 0xFF);
            io->rgb565[off + 1] = (uint8_t)(p >> 8);
        }
    }
    return 1;
}
static uint32_t decode_jpeg(uint8_t *jpeg_buf, uint32_t jpeg_len,
                            uint8_t *rgb565_out, uint32_t stride)
{
    JDEC jd; static uint8_t work[JPEG_WORK_SIZE];
    struct jpeg_io io;
    io.jpeg_data = jpeg_buf; io.jpeg_len = jpeg_len;
    io.jpeg_off = 0; io.rgb565 = rgb565_out; io.stride = stride;
    if (jd_prepare(&jd, jpeg_in, work, sizeof(work), (void*)&io) != JDR_OK) return 0;
    if (jd_decomp(&jd, jpeg_out, 0) != JDR_OK) return 0;
    return (uint32_t)jd.width * jd.height;
}

/* ==== JPEG 模式: 从机拍照 + SR 选择重传发送 ====
 * 先送 ?PHO?+长度头(2B), 主机据此算块数; 数据帧格式与 RAW 模式一致 */
static uint8_t slave_capture_send_jpeg(void)
{
    uint8_t *jpg;
    uint32_t len;
    uint16_t total_blocks;
    uint8_t last_pct = 0xFF;

    jpg = (uint8_t *)mymalloc(SRAMEX, JPEG_BUF_SIZE);
    if (!jpg) { g_dbg_slave_state = 5; return 1; }

    lcd_scan_dir(DFT_SCAN_DIR); lcd_clear(WHITE);
    lcd_show_string(60, IMG_HEIGHT/2-10, 200, 20, 16, "JPEG capture...", BLUE);
    atk_mc2640_set_output_size(IMG_WIDTH, IMG_HEIGHT);
    atk_mc2640_set_output_format(ATK_MC2640_OUTPUT_FORMAT_JPEG);
    len = capture_jpeg(jpg, JPEG_BUF_SIZE);
    atk_mc2640_set_output_format(ATK_MC2640_OUTPUT_FORMAT_RGB565);  /* 恢复预览 */
    if (len < 8 || jpg[0] != 0xFF || jpg[1] != 0xD8) {
        myfree(SRAMEX, jpg);
        g_dbg_slave_state = 1;
        return 3;
    }
    total_blocks = (uint16_t)((len + BLOCK_SIZE - 1) / BLOCK_SIZE);

    lcd_scan_dir(DFT_SCAN_DIR); lcd_clear(WHITE);
    ui_draw_header_preview(0);
    ui_draw_frame();
    lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, "Sending JPEG 0%", DARKBLUE);
    ui_draw_progress_bar(0);
    ui_draw_footer();
    g_dbg_slave_state = 2; g_dbg_slave_sent = 0; g_dbg_slave_chunks = 0;

    {   /* 长度头: ?PHO? + len_hi + len_lo */
        uint8_t hdr[7];
        memcpy(hdr, CMD_PHO, 5);
        hdr[5] = (uint8_t)(len >> 8);
        hdr[6] = (uint8_t)(len & 0xFF);
        send_data(hdr, 7);
    }

    {
        uint32_t blk = 0;
        uint8_t  rcv_bitmap[10];
        uint32_t b;

        while (blk < total_blocks) {
            uint32_t win_end = blk + WIN_SIZE;
            if (win_end > total_blocks) win_end = total_blocks;

            for (b = blk; b < win_end; b++) {
                uint8_t pkt;
                for (pkt = 0; pkt < PKTS_PER_BLOCK; pkt++) {
                    uint8_t frame[DAT_FRAME_LEN];
                    uint32_t off = b * BLOCK_SIZE + (uint32_t)pkt * SEND_CHUNK;
                    uint32_t n = (len > off) ? (len - off) : 0;
                    if (n > SEND_CHUNK) n = SEND_CHUNK;
                    memcpy(frame, CMD_DAT, 5);
                    frame[5] = (uint8_t)b;
                    frame[6] = pkt;
                    memset(frame + 7, 0, SEND_CHUNK);   /* 末块不足补0 */
                    memcpy(frame + 7, jpg + off, n);
                    {
                        uint16_t crc = crc16_calc(frame + 7, SEND_CHUNK);
                        frame[7 + SEND_CHUNK]     = (uint8_t)(crc >> 8);
                        frame[7 + SEND_CHUNK + 1] = (uint8_t)(crc & 0xFF);
                    }
                    send_data(frame, DAT_FRAME_LEN);
                    delay_ms(PKT_DELAY_MS);
                }
            }
            send_data((uint8_t*)CMD_WIN, 5);

            {
                uint8_t pct = (uint8_t)(win_end * 100 / total_blocks);
                if (pct != last_pct) {
                    char pstr[32];
                    last_pct = pct;
                    snprintf(pstr, sizeof(pstr), "JPEG %d%% (%luKB)   ", pct, (unsigned long)(win_end * 2));
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, pstr, DARKBLUE);
                    ui_draw_progress_bar(pct);
                }
            }

            memset(rcv_bitmap, 0, 10);
            {
                uint8_t got_ack = 0;
                uint16_t tick;
                for (tick = 0; tick < 300 && !got_ack; tick++) {
                    uint8_t *rp = atk_mw1278d_uart_rx_get_frame();
                    if (rp) {
                        uint16_t rl = atk_mw1278d_uart_rx_get_frame_len();
                        if (rl >= ACK_FRAME_LEN && memcmp(rp, CMD_ACK, 5) == 0) {
                            memcpy(rcv_bitmap, rp + 5, 10);
                            got_ack = 1;
                        }
                        atk_mw1278d_uart_rx_restart();
                    }
                    delay_ms(10);
                }
                if (!got_ack) { blk = win_end; continue; }   /* 超时跳过窗口 */
            }

            for (b = blk; b < win_end; b++) {   /* 按位图选择性重传 */
                if (!(rcv_bitmap[b / 8] & (1 << (b % 8)))) {
                    uint8_t pkt;
                    for (pkt = 0; pkt < PKTS_PER_BLOCK; pkt++) {
                        uint8_t frame[DAT_FRAME_LEN];
                        uint32_t off = b * BLOCK_SIZE + (uint32_t)pkt * SEND_CHUNK;
                        uint32_t n = (len > off) ? (len - off) : 0;
                        if (n > SEND_CHUNK) n = SEND_CHUNK;
                        memcpy(frame, CMD_DAT, 5);
                        frame[5] = (uint8_t)b;
                        frame[6] = pkt;
                        memset(frame + 7, 0, SEND_CHUNK);
                        memcpy(frame + 7, jpg + off, n);
                        {
                            uint16_t crc = crc16_calc(frame + 7, SEND_CHUNK);
                            frame[7 + SEND_CHUNK]     = (uint8_t)(crc >> 8);
                            frame[7 + SEND_CHUNK + 1] = (uint8_t)(crc & 0xFF);
                        }
                        send_data(frame, DAT_FRAME_LEN);
                        delay_ms(PKT_DELAY_MS);
                    }
                }
            }
            blk = win_end;
        }
    }

    send_data((uint8_t*)CMD_DONE, 5);
    g_dbg_slave_state = 4;
    myfree(SRAMEX, jpg);
    return 0;
}

/* ==== JPEG 模式: 主机接收 + TJpgDec 解码 + 显示/SD 存储 ==== */
static void master_receive_jpeg(uint16_t jlen)
{
    uint8_t *jpg, *rgb;
    uint16_t total_blocks;
    uint8_t  rcv_bitmap[10] = {0};
    uint8_t  blk_pkt_cnt[64] = {0};
    uint32_t last_rx_tick = HAL_GetTick();
    uint32_t frame_cnt = 0;
    uint8_t  last_pct = 0xFF;

    if (jlen < 8 || jlen > JPEG_BUF_SIZE) return;
    total_blocks = (uint16_t)((jlen + BLOCK_SIZE - 1) / BLOCK_SIZE);
    if (total_blocks > 64) return;

    jpg = (uint8_t *)mymalloc(SRAMEX, (uint32_t)total_blocks * BLOCK_SIZE);
    if (!jpg) { ui_show_centered24(UI_STATUS_Y, "No mem!", RED); return; }

    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header_preview(1);
    ui_draw_frame();
    lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, "Receiving JPEG 0%", DARKBLUE);
    ui_draw_progress_bar(0);
    ui_draw_footer();

    while (1) {
        delay_ms(1);
        if (HAL_GetTick() - last_rx_tick > RX_TIMEOUT_MS) {
            lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "JPEG timeout!", RED);
            break;
        }
        if (frame_cnt > 0 && HAL_GetTick() - last_rx_tick > RX_STALL_MS) {
            uint8_t ack[ACK_FRAME_LEN];
            memcpy(ack, CMD_ACK, 5);
            memcpy(ack + 5, rcv_bitmap, 10);
            send_data(ack, ACK_FRAME_LEN);
            last_rx_tick = HAL_GetTick();
        }

        {
            uint8_t *f = atk_mw1278d_uart_rx_get_frame();
            uint16_t len;
            if (!f) continue;
            len = atk_mw1278d_uart_rx_get_frame_len();
            frame_cnt++;
            last_rx_tick = HAL_GetTick();
            atk_mw1278d_uart_rx_restart();

            if (len >= DAT_FRAME_LEN && memcmp(f, CMD_DAT, 5) == 0) {
                uint8_t blk = f[5], pkt = f[6];
                uint16_t recv_crc = ((uint16_t)f[7 + SEND_CHUNK] << 8) | f[7 + SEND_CHUNK + 1];
                uint16_t calc_crc = crc16_calc(f + 7, SEND_CHUNK);
                if (blk < total_blocks && pkt < PKTS_PER_BLOCK && recv_crc == calc_crc) {
                    if (!(rcv_bitmap[blk / 8] & (1 << (blk % 8)))) {
                        memcpy(jpg + (uint32_t)blk * BLOCK_SIZE + (uint32_t)pkt * SEND_CHUNK, f + 7, SEND_CHUNK);
                        blk_pkt_cnt[blk]++;
                        if (blk_pkt_cnt[blk] >= PKTS_PER_BLOCK) {
                            uint8_t ack[ACK_FRAME_LEN];
                            rcv_bitmap[blk / 8] |= (uint8_t)(1 << (blk % 8));
                            memcpy(ack, CMD_ACK, 5);
                            memcpy(ack + 5, rcv_bitmap, 10);
                            send_data(ack, ACK_FRAME_LEN);
                        }
                    }
                }
            } else if (len >= 5 && memcmp(f, CMD_WIN, 5) == 0) {
                uint8_t ack[ACK_FRAME_LEN];
                memcpy(ack, CMD_ACK, 5);
                memcpy(ack + 5, rcv_bitmap, 10);
                send_data(ack, ACK_FRAME_LEN);
            } else if (len >= 5 && memcmp(f, CMD_DONE, 5) == 0) {
                uint8_t done = 0, by, bi;
                for (by = 0; by < 8; by++)
                    for (bi = 0; bi < 8; bi++) {
                        if (by * 8 + bi >= total_blocks) break;
                        if (rcv_bitmap[by] & (1 << bi)) done++;
                    }
                if (done >= total_blocks) {
                    send_data((uint8_t*)CMD_NOK, 5);
                    break;
                } else {
                    uint8_t ack[ACK_FRAME_LEN];
                    memcpy(ack, CMD_ACK, 5);
                    memcpy(ack + 5, rcv_bitmap, 10);
                    send_data(ack, ACK_FRAME_LEN);
                }
            }
        }

        {
            uint8_t ndone = 0, by, bi;
            for (by = 0; by < 8; by++)
                for (bi = 0; bi < 8; bi++) {
                    if (by * 8 + bi >= total_blocks) break;
                    if (rcv_bitmap[by] & (1 << bi)) ndone++;
                }
            {
                uint8_t pct = (uint8_t)((uint32_t)ndone * 100 / total_blocks);
                if (pct != last_pct) {
                    char p[32];
                    last_pct = pct;
                    snprintf(p, 32, "JPEG %d%% (%d/%d blk)", pct, ndone, total_blocks);
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
                    lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, p, DARKBLUE);
                    ui_draw_progress_bar(pct);
                }
            }
        }
    }

    {
        uint8_t done = 0, by, bi;
        for (by = 0; by < 8; by++)
            for (bi = 0; bi < 8; bi++) {
                if (by * 8 + bi >= total_blocks) break;
                if (rcv_bitmap[by] & (1 << bi)) done++;
            }
        if (done < total_blocks) {
            lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "JPEG RX fail", RED);
            myfree(SRAMEX, jpg);
            delay_ms(2000);
            return;
        }
    }

    rgb = (uint8_t *)mymalloc(SRAMEX, RAW_SIZE);
    if (!rgb || decode_jpeg(jpg, jlen, rgb, IMG_WIDTH * 2) == 0) {
        lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "JPEG decode fail", RED);
        if (rgb) myfree(SRAMEX, rgb);
        myfree(SRAMEX, jpg);
        delay_ms(2000);
        return;
    }
    myfree(SRAMEX, jpg);

    sd_save_photo(rgb, RAW_SIZE);
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header_preview(1);
    ui_draw_frame();
    ui_draw_footer();
    LCD_ShowImage(0, UI_IMG_Y, IMG_WIDTH, IMG_HEIGHT, rgb);
    {
        uint32_t pcnt = sd_get_photo_count();
        char okmsg[36];
        snprintf(okmsg, 36, "Saved #%lu", (unsigned long)pcnt);
        lcd_show_string(10, UI_STATUS_Y, 200, 16, 16, okmsg, GREEN);
        snprintf(g_debug_info, 40, "JPG#%lu %uB", (unsigned long)pcnt, jlen);
    }
    delay_ms(5000);
    myfree(SRAMEX, rgb);
}
#endif /* JPEG模式结束 */

/* ===== 从机发送: SR选择重传(窗口=4, 每块8帧, CRC16) ===== */
static uint8_t slave_capture_and_send(void)
{
    uint8_t *img_buf;
    uint8_t last_pct = 0xFF;

    img_buf = mymalloc(SRAMEX, RAW_SIZE);
    if (!img_buf) {
        lcd_scan_dir(DFT_SCAN_DIR);
        ui_show_centered24(IMG_HEIGHT/2, "\xc4\xda\xb4\xe6\xb2\xbb\xd7\xe3", RED);
        g_dbg_slave_state = 5;
        return 1;
    }

    lcd_scan_dir(DFT_SCAN_DIR); lcd_clear(WHITE);
    lcd_show_string(60, IMG_HEIGHT/2-10, 200, 20, 16, "\xd5\xfd\xd4\xda\xc5\xc4\xd5\xd5...", BLUE);
    sync_vsync();
    if (atk_mc2640_get_frame((uint32_t)&LCD->LCD_RAM,
            ATK_MC2640_GET_TYPE_DTS_16B_NOINC, demo_reset_lcd) != ATK_MC2640_EOK) {
        ui_show_centered24(IMG_HEIGHT/2, "\xc5\xc4\xd5\xd5\xca\xa7\xb0\xdc", RED);
        myfree(SRAMEX, img_buf);
        g_dbg_slave_state = 1;
        return 3;
    }
    sync_vsync();
    lcd_scan_dir(DFT_SCAN_DIR);
    {
        uint32_t zero_pixels = 0, saturated_pixels = 0;
        for (uint32_t yy = 0; yy < IMG_HEIGHT; yy++) {
            for (uint16_t cx = 0; cx < IMG_WIDTH; cx++) {
                uint16_t p = (uint16_t)lcd_read_point(cx, UI_IMG_Y + yy);
                uint32_t off = (yy * IMG_WIDTH + cx) * 2;
                img_buf[off] = (uint8_t)(p & 0xFF);
                img_buf[off+1] = (uint8_t)(p >> 8);
                if (p == 0x0000) zero_pixels++;
                if (p == 0xFFFF) saturated_pixels++;
            }
        }
        if (zero_pixels > IMG_WIDTH * IMG_HEIGHT * 9 / 10 ||
            saturated_pixels > IMG_WIDTH * IMG_HEIGHT * 9 / 10) {
            lcd_scan_dir(DFT_SCAN_DIR);
            ui_show_centered24(IMG_HEIGHT/2, "\xbb\xd8\xb6\xc1\xca\xa7\xb0\xdc!", RED);
            myfree(SRAMEX, img_buf);
            g_dbg_slave_state = 6;
            return 2;
        }
    }

    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_IMG_Y + IMG_HEIGHT, lcddev.width-1, lcddev.height-1, WHITE);
    ui_draw_header_preview(0);
    ui_draw_frame();

    lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, "Sending 0% (0/75 blk)", DARKBLUE);
    ui_draw_progress_bar(0);
    ui_draw_footer();

    g_dbg_slave_state = 2; g_dbg_slave_sent = 0; g_dbg_slave_chunks = 0;
    g_retx_cnt = 0;

    {
        uint32_t blk = 0;
        uint8_t  rcv_bitmap[10];
        uint32_t b;

        while (blk < TOTAL_BLOCKS) {
            uint32_t win_end = blk + WIN_SIZE;
            if (win_end > TOTAL_BLOCKS) win_end = TOTAL_BLOCKS;

            for (b = blk; b < win_end; b++) {
                uint8_t pkt;
                for (pkt = 0; pkt < PKTS_PER_BLOCK; pkt++) {
                    uint8_t frame[DAT_FRAME_LEN];
                    memcpy(frame, CMD_DAT, 5);
                    frame[5] = (uint8_t)b;
                    frame[6] = pkt;
                    memcpy(frame + 7, img_buf + b * BLOCK_SIZE + pkt * SEND_CHUNK, SEND_CHUNK);
                    uint16_t crc = crc16_calc(frame + 7, SEND_CHUNK);
                    frame[7 + SEND_CHUNK]     = (uint8_t)(crc >> 8);
                    frame[7 + SEND_CHUNK + 1] = (uint8_t)(crc & 0xFF);
                    send_data(frame, DAT_FRAME_LEN);
                    delay_ms(PKT_DELAY_MS);
                }
            }

            send_data((uint8_t*)CMD_WIN, 5);

            {
                uint8_t pct = (uint8_t)(win_end * 100 / TOTAL_BLOCKS);
                if (pct != last_pct) {
                    last_pct = pct;
                    char pstr[32];
                    snprintf(pstr, sizeof(pstr), "Sending %d%% (%lu/75 blk)          ", pct, (unsigned long)win_end);
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, pstr, DARKBLUE);
                    ui_draw_progress_bar(pct);
                    g_dbg_slave_sent = win_end * BLOCK_SIZE;
                    g_dbg_slave_chunks = win_end;
                }
            }

            memset(rcv_bitmap, 0, 10);
            {
                uint8_t got_ack = 0;
                uint16_t tick;
                for (tick = 0; tick < 300 && !got_ack; tick++) {
                    uint8_t *rp = atk_mw1278d_uart_rx_get_frame();
                    if (rp) {
                        uint16_t rl = atk_mw1278d_uart_rx_get_frame_len();
                        if (rl >= ACK_FRAME_LEN && memcmp(rp, CMD_ACK, 5) == 0) {
                            memcpy(rcv_bitmap, rp + 5, 10);
                            got_ack = 1;
                        }
                        atk_mw1278d_uart_rx_restart();
                    }
                    delay_ms(10);
                }
                if (!got_ack) {
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_show_string(60, UI_STATUS_Y+18, 200, 16, 16, "\xc1\xac\xbd\xd3\xb3\xac\xca\xb1                       ", RED);
                    blk = win_end;
                    continue;
                }
            }

            {
                uint8_t need_retx = 0;
                for (b = blk; b < win_end; b++) {
                    if (!(rcv_bitmap[b / 8] & (1 << (b % 8)))) {
                        need_retx = 1;
                        break;
                    }
                }
                if (need_retx) {
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_show_string(60, UI_STATUS_Y+18, 200, 16, 16, "\xbc\xec\xb2\xe2\xb5\xbd\xb6\xaa\xb0\xfc\xa3\xac\xd5\xfd\xd4\xda\xd6\xd8\xb4\xab...       ", RED);
                    g_retx_cnt++;
                    for (b = blk; b < win_end; b++) {
                        if (!(rcv_bitmap[b / 8] & (1 << (b % 8)))) {
                            uint8_t pkt;
                            for (pkt = 0; pkt < PKTS_PER_BLOCK; pkt++) {
                                uint8_t frame[DAT_FRAME_LEN];
                                memcpy(frame, CMD_DAT, 5);
                                frame[5] = (uint8_t)b;
                                frame[6] = pkt;
                                memcpy(frame + 7, img_buf + b * BLOCK_SIZE + pkt * SEND_CHUNK, SEND_CHUNK);
                                uint16_t crc = crc16_calc(frame + 7, SEND_CHUNK);
                                frame[7 + SEND_CHUNK]     = (uint8_t)(crc >> 8);
                                frame[7 + SEND_CHUNK + 1] = (uint8_t)(crc & 0xFF);
                                send_data(frame, DAT_FRAME_LEN);
                                delay_ms(PKT_DELAY_MS);
                            }
                        }
                    }
                    send_data((uint8_t*)CMD_WIN, 5);
                    memset(rcv_bitmap, 0, 10);
                    {
                        uint8_t got_ack2 = 0;
                        uint16_t tick2;
                        for (tick2 = 0; tick2 < 300 && !got_ack2; tick2++) {
                            uint8_t *rp = atk_mw1278d_uart_rx_get_frame();
                            if (rp) {
                                uint16_t rl = atk_mw1278d_uart_rx_get_frame_len();
                                if (rl >= ACK_FRAME_LEN && memcmp(rp, CMD_ACK, 5) == 0) {
                                    memcpy(rcv_bitmap, rp + 5, 10);
                                    got_ack2 = 1;
                                }
                                atk_mw1278d_uart_rx_restart();
                            }
                            delay_ms(10);
                        }
                    }
                }
            }
            blk = win_end;
        }
    }

    g_dbg_slave_state = 3;
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_STATUS_Y, 319, UI_FOOTER_Y-2, WHITE);
    lcd_show_string(60, UI_STATUS_Y, 200, 16, 16, "\xb5\xc8\xb4\xfd\xb6\xd4\xb7\xbd\xc8\xb7\xc8\xcf...", DARKBLUE);

    {
        uint8_t got_nok = 0;
        uint8_t round;
        for (round = 0; round < 5 && !got_nok; round++) {
            send_data((uint8_t*)CMD_DONE, 5);
            uint16_t tick2;
            for (tick2 = 0; tick2 < 50 && !got_nok; tick2++) {
                if ((tick2 % 10) == 0) {
                    char dbuf[32];
                    snprintf(dbuf, sizeof(dbuf), "DONE(%d/5) %lus               ", round+1, (unsigned long)(5-tick2/10));
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_show_string(60, UI_STATUS_Y+18, 200, 16, 16, dbuf, DARKBLUE);
                }
                for (uint8_t sub = 0; sub < 10 && !got_nok; sub++) {
                    uint8_t *rp = atk_mw1278d_uart_rx_get_frame();
                    if (rp) {
                        uint16_t rl = atk_mw1278d_uart_rx_get_frame_len();
                        if (rl >= 5 && memcmp(rp, CMD_NOK, 5) == 0) {
                            got_nok = 1;
                        }
                        if (rl >= ACK_FRAME_LEN && memcmp(rp, CMD_ACK, 5) == 0) {
                            uint8_t rcv_bm2[10];
                            memcpy(rcv_bm2, rp + 5, 10);
                            uint8_t miss = 0;
                            uint32_t b2;
                            for (b2 = 0; b2 < TOTAL_BLOCKS; b2++) {
                                if (!(rcv_bm2[b2/8] & (1<<(b2%8)))) miss++;
                            }
                            if (miss > 0) {
                                lcd_scan_dir(DFT_SCAN_DIR);
                                lcd_show_string(60, UI_STATUS_Y+18, 200, 16, 16, "\xbc\xec\xb2\xe2\xb5\xbd\xb6\xaa\xb0\xfc\xa3\xac\xd5\xfd\xd4\xda\xd6\xd8\xb4\xab...       ", RED);
                                g_retx_cnt++;
                                for (b2 = 0; b2 < TOTAL_BLOCKS; b2++) {
                                    if (!(rcv_bm2[b2/8] & (1<<(b2%8)))) {
                                        uint8_t pkt;
                                        for (pkt = 0; pkt < PKTS_PER_BLOCK; pkt++) {
                                            uint8_t fr[DAT_FRAME_LEN];
                                            memcpy(fr, CMD_DAT, 5);
                                            fr[5] = (uint8_t)b2;
                                            fr[6] = pkt;
                                            memcpy(fr+7, img_buf + b2*BLOCK_SIZE + pkt*SEND_CHUNK, SEND_CHUNK);
                                            uint16_t c = crc16_calc(fr+7, SEND_CHUNK);
                                            fr[7+SEND_CHUNK] = (uint8_t)(c>>8);
                                            fr[7+SEND_CHUNK+1] = (uint8_t)(c&0xFF);
                                            send_data(fr, DAT_FRAME_LEN);
                                            delay_ms(PKT_DELAY_MS);
                                        }
                                    }
                                }
                                send_data((uint8_t*)CMD_DONE, 5);
                            }
                        }
                        atk_mw1278d_uart_rx_restart();
                    }
                    delay_ms(10);
                }
            }
        }

        lcd_scan_dir(DFT_SCAN_DIR);
        lcd_fill(0, UI_STATUS_Y, 319, UI_FOOTER_Y-2, WHITE);
        if (got_nok) {
            lcd_show_string(80, UI_STATUS_Y+4, 160, 20, 16, "\xb7\xa2\xcb\xcd\xcd\xea\xb3\xc9\xa3\xa1", GREEN);
        } else {
            lcd_show_string(80, UI_STATUS_Y+4, 160, 20, 16, "\xc1\xac\xbd\xd3\xb3\xac\xca\xb1", RED);
        }
    }

    if (s_slave_img_buf) myfree(SRAMEX, s_slave_img_buf);
    s_slave_img_buf = img_buf;
    g_dbg_slave_state = 4;
    return 0;
}

/* ===== 主机断点续传接收 ===== */
static void master_start_receive_resume(uint8_t *raw_buf, uint8_t *bitmap, uint32_t done)
{
    uint8_t  rcv_bitmap[10];
    uint8_t  disp_bitmap[10] = {0};
    uint8_t  blk_pkt_cnt[TOTAL_BLOCKS] = {0};
    uint32_t last_rx_tick = HAL_GetTick();
    uint32_t frame_cnt = 0;
    uint8_t  last_pct = 0xFF;
    uint8_t  done_retry_cnt = 0;

    memcpy(rcv_bitmap, bitmap, 10);
    g_debug_info[0] = '\0';
    g_crc_err_cnt = 0;
    g_dbg_rcv_buf = raw_buf;
    g_dbg_raw_buf = raw_buf;

    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header_preview(1);
    ui_draw_frame();
    {
        char rmsg[36];
        snprintf(rmsg, 36, "Resume: %lu/75 blocks", (unsigned long)done);
        lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, rmsg, DARKBLUE);
        ui_draw_progress_bar((uint8_t)(done * 100 / TOTAL_BLOCKS));
    }
    ui_draw_footer();

    for (uint8_t blk = 0; blk < TOTAL_BLOCKS; blk++) {
        uint8_t byte_idx = blk / 8;
        uint8_t bit_idx  = blk % 8;
        if (rcv_bitmap[byte_idx] & (1 << bit_idx)) {
            uint32_t px_y = blk * BLOCK_SIZE / (IMG_WIDTH * 2);
            if (px_y < IMG_HEIGHT) {
                lcd_scan_dir(DFT_SCAN_DIR);
                LCD_ShowImage(0, UI_IMG_Y, IMG_WIDTH, IMG_HEIGHT, raw_buf);
            }
            disp_bitmap[byte_idx] |= (1 << bit_idx);
        }
    }

    while (1) {
        delay_ms(1);

        if (frame_cnt == 0 && HAL_GetTick() - last_rx_tick > RX_STALL_MS) {
            uint8_t ack[ACK_FRAME_LEN];
            memcpy(ack, CMD_ACK, 5);
            memcpy(ack + 5, rcv_bitmap, 10);
            send_data(ack, ACK_FRAME_LEN);
            lcd_scan_dir(DFT_SCAN_DIR);
            lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
            lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "ACK resent", RED);
            last_rx_tick = HAL_GetTick();
        }

        if (frame_cnt == 0 && HAL_GetTick() - last_rx_tick > RX_TIMEOUT_MS) {
            lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
            lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "Resume timeout!", RED);
            break;
        }

        if (frame_cnt > 0 && HAL_GetTick() - last_rx_tick > RX_STALL_MS) {
            uint8_t ack[ACK_FRAME_LEN];
            memcpy(ack, CMD_ACK, 5);
            memcpy(ack + 5, rcv_bitmap, 10);
            send_data(ack, ACK_FRAME_LEN);
            lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
            lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "Stall! ACK sent", RED);
            last_rx_tick = HAL_GetTick();
        }

        if (frame_cnt > 0 && HAL_GetTick() - last_rx_tick > RX_TIMEOUT_MS) {
            lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+24, WHITE);
            ui_show_centered24(UI_STATUS_Y, "Timeout!", RED);
            break;
        }

        uint8_t *rx = atk_mw1278d_uart_rx_get_frame();
        if (!rx) continue;
        uint16_t len = atk_mw1278d_uart_rx_get_frame_len();
        frame_cnt++;
        last_rx_tick = HAL_GetTick();
        atk_mw1278d_uart_rx_restart();

        if (len < 5) continue;
        uint8_t *rp = (uint8_t*)rx;

        if (len == 5 && memcmp(rp, CMD_DONE, 5) == 0) {
            uint8_t cnt = 0, by, bi;
            for (by = 0; by < 10; by++)
                for (bi = 0; bi < 8; bi++) {
                    if (by * 8 + bi >= TOTAL_BLOCKS) break;
                    if (rcv_bitmap[by] & (1 << bi)) cnt++;
                }
            if (cnt >= TOTAL_BLOCKS) {
                uint8_t nok[5];
                memcpy(nok, CMD_NOK, 5);
                send_data(nok, 5);
                break;
            }
            done_retry_cnt++;
            if (done_retry_cnt > 5) {
                lcd_show_string(10, UI_STATUS_Y+16, 300, 16, 16, "Max retry!", RED);
                break;
            }
            uint8_t ack[ACK_FRAME_LEN];
            memcpy(ack, CMD_ACK, 5);
            memcpy(ack + 5, rcv_bitmap, 10);
            send_data(ack, ACK_FRAME_LEN);
            lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
            lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "ACK sent (retry)", RED);
            last_rx_tick = HAL_GetTick();
            continue;
        }

        if (len >= DAT_FRAME_LEN && memcmp(rp, CMD_DAT, 5) == 0) {
            uint8_t  blk_num = rp[5];
            uint8_t  pkt_idx = rp[6];
            uint8_t *data    = rp + 7;
            uint16_t recv_crc = ((uint16_t)rp[7 + SEND_CHUNK] << 8) | rp[7 + SEND_CHUNK + 1];
            uint16_t calc_crc = crc16_calc(data, SEND_CHUNK);
            if (blk_num < TOTAL_BLOCKS && pkt_idx < PKTS_PER_BLOCK && recv_crc == calc_crc) {
                uint8_t byte_idx = blk_num / 8;
                uint8_t bit_idx  = blk_num % 8;
                if (!(rcv_bitmap[byte_idx] & (1 << bit_idx))) {
                    uint32_t dst = (uint32_t)blk_num * BLOCK_SIZE + (uint32_t)pkt_idx * SEND_CHUNK;
                    if (dst + SEND_CHUNK <= RAW_SIZE) {
                        memcpy(raw_buf + dst, data, SEND_CHUNK);
                    }
                    blk_pkt_cnt[blk_num]++;
                    if (blk_pkt_cnt[blk_num] >= PKTS_PER_BLOCK) {
                        rcv_bitmap[byte_idx] |= (1 << bit_idx);
                        uint8_t ack[ACK_FRAME_LEN];
                        memcpy(ack, CMD_ACK, 5);
                        memcpy(ack + 5, rcv_bitmap, 10);
                        send_data(ack, ACK_FRAME_LEN);
                    }
                }
            } else if (recv_crc != calc_crc) {
                g_crc_err_cnt++;
            }
            uint8_t ndone = 0, by, bi;
            for (by = 0; by < 10; by++)
                for (bi = 0; bi < 8; bi++) {
                    if (by * 8 + bi >= TOTAL_BLOCKS) break;
                    if (rcv_bitmap[by] & (1 << bi)) ndone++;
                }
            uint8_t pct = (uint8_t)((uint32_t)ndone * 100 / TOTAL_BLOCKS);
            if (pct != last_pct) {
                last_pct = pct;
                lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
                char p[36];
                snprintf(p, 36, "Receiving %d%% (%d/75 blk)", pct, ndone);
                lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, p, DARKBLUE);
                ui_draw_progress_bar(pct);
            }
        }
    }

    {
        uint8_t cnt = 0, by, bi;
        for (by = 0; by < 10; by++)
            for (bi = 0; bi < 8; bi++) {
                if (by * 8 + bi >= TOTAL_BLOCKS) break;
                if (rcv_bitmap[by] & (1 << bi)) cnt++;
            }
        g_dbg_master_state = (cnt >= TOTAL_BLOCKS) ? 2 : 3;
        g_dbg_rgb565_buf = raw_buf;

        if (cnt < TOTAL_BLOCKS) {
            lcd_scan_dir(DFT_SCAN_DIR);
            lcd_fill(0, UI_STATUS_Y, 319, UI_FOOTER_Y-2, WHITE);
            if (cnt > 0) {
                memcpy(s_pause_bitmap, rcv_bitmap, 10);
                s_pause_done = cnt;
                s_pause_buf = raw_buf;
                s_paused = 1;
                char emsg[36];
                snprintf(emsg, 36, "Paused: %d/75 blocks", cnt);
                lcd_show_string(10, UI_STATUS_Y+4, 300, 16, 16, emsg, RED);
            } else {
                char emsg[36];
                snprintf(emsg, 36, "RX fail: %d/75 CRC:%d", cnt, g_crc_err_cnt);
                lcd_show_string(10, UI_STATUS_Y+4, 300, 16, 16, emsg, RED);
                myfree(SRAMEX, raw_buf);
            }
            delay_ms(2000);
            return;
        }
    }

    sd_save_photo(raw_buf, RAW_SIZE);
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header_preview(1);
    ui_draw_frame();
    ui_draw_footer();
    LCD_ShowImage(0, UI_IMG_Y, IMG_WIDTH, IMG_HEIGHT, raw_buf);
    {
        uint32_t pcnt = sd_get_photo_count();
        char okmsg[36];
        snprintf(okmsg, 36, "Saved #%lu", (unsigned long)pcnt);
        lcd_show_string(10, UI_STATUS_Y, 200, 16, 16, okmsg, GREEN);
        snprintf(g_debug_info, 40, "OK#%lu CRC:%d", (unsigned long)pcnt, g_crc_err_cnt);
    }
    delay_ms(5000);
    myfree(SRAMEX, raw_buf);
}

/* ===== 主机接收: SR选择重传 + CRC16 + 帧内扫描 ===== */
static void master_start_receive(void)
{
    uint8_t  rcv_bitmap[10] = {0};
    uint8_t  disp_bitmap[10] = {0};
    uint8_t  blk_pkt_cnt[TOTAL_BLOCKS] = {0};
    uint32_t last_rx_tick = HAL_GetTick();
    uint32_t frame_cnt = 0;
    uint8_t  *raw_buf;
    uint8_t  last_pct = 0xFF;
    uint8_t  done_retry_cnt = 0;

    g_debug_info[0] = '\0';
    g_crc_err_cnt = 0;

    if (s_pause_buf) {
        myfree(SRAMEX, s_pause_buf);
        s_pause_buf = NULL;
        s_paused = 0;
    }

    raw_buf = mymalloc(SRAMEX, RAW_SIZE);
    if (!raw_buf) {
        ui_show_centered24(IMG_HEIGHT/2, "No mem!", RED);
        return;
    }
    g_dbg_rcv_buf = raw_buf;
    g_dbg_raw_buf = raw_buf;

    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_IMG_Y, lcddev.width - 1, UI_IMG_Y + IMG_HEIGHT - 1, WHITE);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header("MASTER");
    ui_draw_frame_placeholder();
    lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, "Wait slave...", DARKBLUE);
    ui_draw_progress_bar(0);
    ui_draw_footer();

    while (1) {
        delay_ms(1);

        if (frame_cnt == 0 && HAL_GetTick() - last_rx_tick > 3000) {
            ui_show_centered24(UI_STATUS_Y+16, "No response!", RED);
            break;
        }

        if (frame_cnt > 0 && HAL_GetTick() - last_rx_tick > RX_STALL_MS) {
            uint8_t ack[ACK_FRAME_LEN];
            memcpy(ack, CMD_ACK, 5);
            memcpy(ack + 5, rcv_bitmap, 10);
            send_data(ack, ACK_FRAME_LEN);
            lcd_scan_dir(DFT_SCAN_DIR);
            lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
            lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "Stall! ACK sent", RED);
            last_rx_tick = HAL_GetTick();
        }

        if (frame_cnt > 0 && HAL_GetTick() - last_rx_tick > RX_TIMEOUT_MS) {
            lcd_scan_dir(DFT_SCAN_DIR);
            lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+24, WHITE);
            ui_show_centered24(UI_STATUS_Y, "Timeout!", RED);
            break;
        }

        uint8_t *f = atk_mw1278d_uart_rx_get_frame();
        if (!f) continue;
        uint16_t len = atk_mw1278d_uart_rx_get_frame_len();

        g_dbg_master_frames++;
        g_dbg_master_last_len = len;

        if (frame_cnt == 0) {
            lcd_scan_dir(DFT_SCAN_DIR);
            lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
            ui_draw_header_preview(1);
            ui_draw_frame();
            lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, "Receiving 0% (0/75 blk)", DARKBLUE);
            ui_draw_progress_bar(0);
            ui_draw_footer();
        }

        if (len >= 5) {
            uint16_t si;
            for (si = 0; si + 5 <= len; si++) {

                if (si + DAT_FRAME_LEN <= len && memcmp(f + si, CMD_DAT, 5) == 0) {
                    uint8_t  blk_num = f[si + 5];
                    uint8_t  pkt_idx = f[si + 6];
                    uint8_t *data    = f + si + 7;
                    uint16_t recv_crc = ((uint16_t)f[si + 7 + SEND_CHUNK] << 8) | f[si + 7 + SEND_CHUNK + 1];
                    uint16_t calc_crc = crc16_calc(data, SEND_CHUNK);

                    if (blk_num < TOTAL_BLOCKS && pkt_idx < PKTS_PER_BLOCK && recv_crc == calc_crc) {
                        uint32_t offset = (uint32_t)blk_num * BLOCK_SIZE + (uint32_t)pkt_idx * SEND_CHUNK;
                        if (offset + SEND_CHUNK <= RAW_SIZE) {
                            memcpy(raw_buf + offset, data, SEND_CHUNK);
                        }
                        blk_pkt_cnt[blk_num]++;
                        if (blk_pkt_cnt[blk_num] >= PKTS_PER_BLOCK) {
                            rcv_bitmap[blk_num / 8] |= (uint8_t)(1 << (blk_num % 8));
                            done_retry_cnt = 0;

                            if (!(disp_bitmap[blk_num / 8] & (1 << (blk_num % 8)))) {
                                disp_bitmap[blk_num / 8] |= (uint8_t)(1 << (blk_num % 8));
                                uint32_t pix_start = (uint32_t)blk_num * 1024;
                                uint16_t row = pix_start / IMG_WIDTH;
                                uint16_t col = pix_start % IMG_WIDTH;
                                uint16_t first_px = IMG_WIDTH - col;
                                uint16_t mid_pixels = 1024 - first_px;
                                uint16_t mid_rows = mid_pixels / IMG_WIDTH;
                                uint16_t last_px = mid_pixels % IMG_WIDTH;
                                uint8_t *blk_data = raw_buf + (uint32_t)blk_num * BLOCK_SIZE;
                                lcd_scan_dir(DFT_SCAN_DIR);
                                LCD_ShowImage(col, UI_IMG_Y + row, first_px, 1, blk_data);
                                if (mid_rows > 0)
                                    LCD_ShowImage(0, UI_IMG_Y + row + 1, IMG_WIDTH, mid_rows, blk_data + first_px * 2);
                                if (last_px > 0)
                                    LCD_ShowImage(0, UI_IMG_Y + row + 1 + mid_rows, last_px, 1, blk_data + (first_px + mid_rows * IMG_WIDTH) * 2);
                            }
                        }
                    } else if (blk_num < TOTAL_BLOCKS) {
                        g_crc_err_cnt++;
                    }
                    frame_cnt++;
                    last_rx_tick = HAL_GetTick();
                    si += DAT_FRAME_LEN - 1;
                    continue;
                }

                if (memcmp(f + si, CMD_WIN, 5) == 0) {
                    uint8_t by2, bi2;
                    for (by2 = 0; by2 < 10; by2++)
                        for (bi2 = 0; bi2 < 8; bi2++) {
                            uint8_t bn = by2 * 8 + bi2;
                            if (bn >= TOTAL_BLOCKS) break;
                            if (!(rcv_bitmap[by2] & (1 << bi2))) {
                                blk_pkt_cnt[bn] = 0;
                            }
                        }
                    uint8_t ack[ACK_FRAME_LEN];
                    memcpy(ack, CMD_ACK, 5);
                    memcpy(ack + 5, rcv_bitmap, 10);
                    send_data(ack, ACK_FRAME_LEN);
                    frame_cnt++;
                    last_rx_tick = HAL_GetTick();
                    si += 4;
                    continue;
                }

                if (memcmp(f + si, CMD_DONE, 5) == 0) {
                    uint8_t done = 0, by, bi;
                    for (by = 0; by < 10; by++)
                        for (bi = 0; bi < 8; bi++) {
                            if (by * 8 + bi >= TOTAL_BLOCKS) break;
                            if (rcv_bitmap[by] & (1 << bi)) done++;
                        }
                    if (done >= TOTAL_BLOCKS) {
                        send_data((uint8_t *)CMD_NOK, 5);
                        lcd_scan_dir(DFT_SCAN_DIR);
                        lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
                        lcd_show_string(10, UI_STATUS_Y, 280, 16, 16, "RX complete! Saving...", GREEN);
                        frame_cnt++;
                        last_rx_tick = HAL_GetTick();
                        atk_mw1278d_uart_rx_restart();
                        goto rx_exit;
                    } else {
                        done_retry_cnt++;
                        if (done_retry_cnt >= 5) {
                            lcd_scan_dir(DFT_SCAN_DIR);
                            lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
                            {
                                char mbuf[36];
                                snprintf(mbuf, 36, "RX fail: %d/75 after 5 reTX", done);
                                lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, mbuf, RED);
                            }
                            frame_cnt++;
                            atk_mw1278d_uart_rx_restart();
                            goto rx_exit;
                        }
                        {
                            uint8_t by3, bi3;
                            for (by3 = 0; by3 < 10; by3++)
                                for (bi3 = 0; bi3 < 8; bi3++) {
                                    uint8_t bn = by3 * 8 + bi3;
                                    if (bn >= TOTAL_BLOCKS) break;
                                    if (!(rcv_bitmap[by3] & (1 << bi3))) {
                                        blk_pkt_cnt[bn] = 0;
                                    }
                                }
                        }
                        uint8_t ack[ACK_FRAME_LEN];
                        memcpy(ack, CMD_ACK, 5);
                        memcpy(ack + 5, rcv_bitmap, 10);
                        send_data(ack, ACK_FRAME_LEN);
                        lcd_scan_dir(DFT_SCAN_DIR);
                        lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
                        {
                            char mbuf[36];
                            snprintf(mbuf, 36, "miss %d, reTX %d/5", TOTAL_BLOCKS - done, done_retry_cnt);
                            lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, mbuf, RED);
                        }
                        frame_cnt++;
                        last_rx_tick = HAL_GetTick();
                        atk_mw1278d_uart_rx_restart();
                        continue;
                    }
                }
            }

            atk_mw1278d_uart_rx_restart();

            {
                uint8_t done = 0, by, bi;
                for (by = 0; by < 10; by++)
                    for (bi = 0; bi < 8; bi++) {
                        if (by * 8 + bi >= TOTAL_BLOCKS) break;
                        if (rcv_bitmap[by] & (1 << bi)) done++;
                    }
                g_dbg_master_off = done;
                {
                    uint8_t pct = (uint8_t)(done * 100 / TOTAL_BLOCKS);
                    if (pct != last_pct) {
                        last_pct = pct;
                        lcd_scan_dir(DFT_SCAN_DIR);
                        lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y+16, WHITE);
                        {
                            char p[36];
                            snprintf(p, 36, "Receiving %d%% (%d/75 blk)", pct, done);
                            lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, p, DARKBLUE);
                        }
                        ui_draw_progress_bar(pct);
                        if (g_crc_err_cnt > 0) {
                            char e[24];
                            snprintf(e, 24, "CRC err:%d", g_crc_err_cnt);
                            lcd_show_string(20, UI_STATUS_Y+16, 200, 16, 16, e, RED);
                        }
                    }
                }
            }
            continue;
        }

        atk_mw1278d_uart_rx_restart();
    }

rx_exit:
    {
        uint8_t done = 0, by, bi;
        for (by = 0; by < 10; by++)
            for (bi = 0; bi < 8; bi++) {
                if (by * 8 + bi >= TOTAL_BLOCKS) break;
                if (rcv_bitmap[by] & (1 << bi)) done++;
            }
        g_dbg_master_state = (done >= TOTAL_BLOCKS) ? 2 : 3;
        g_dbg_rgb565_buf = raw_buf;

        if (done < TOTAL_BLOCKS) {
            lcd_scan_dir(DFT_SCAN_DIR);
            lcd_fill(0, UI_STATUS_Y, 319, UI_FOOTER_Y-2, WHITE);
            if (done > 0) {
                memcpy(s_pause_bitmap, rcv_bitmap, 10);
                s_pause_done = done;
                s_pause_buf = raw_buf;
                s_paused = 1;
                char emsg[36];
                snprintf(emsg, 36, "Paused: %d/75 blocks", done);
                lcd_show_string(10, UI_STATUS_Y+4, 300, 16, 16, emsg, RED);
            } else {
                char emsg[36];
                snprintf(emsg, 36, "RX fail: %d/75 CRC:%d", done, g_crc_err_cnt);
                lcd_show_string(10, UI_STATUS_Y+4, 300, 16, 16, emsg, RED);
                myfree(SRAMEX, raw_buf);
            }
            delay_ms(2000);
            return;
        }
    }

    sd_save_photo(raw_buf, RAW_SIZE);
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header_preview(1);
    ui_draw_frame();
    ui_draw_footer();
    LCD_ShowImage(0, UI_IMG_Y, IMG_WIDTH, IMG_HEIGHT, raw_buf);
    {
        uint32_t pcnt = sd_get_photo_count();
        char okmsg[36];
        snprintf(okmsg, 36, "Saved #%lu", (unsigned long)pcnt);
        lcd_show_string(10, UI_STATUS_Y, 200, 16, 16, okmsg, GREEN);
        snprintf(g_debug_info, 40, "OK#%lu CRC:%d", (unsigned long)pcnt, g_crc_err_cnt);
    }
    delay_ms(5000);
    myfree(SRAMEX, raw_buf);
}

/* ===== 首页重绘辅助函数 ===== */
static void slave_draw_home(void)
{
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_IMG_Y, lcddev.width - 1, UI_IMG_Y + IMG_HEIGHT - 1, WHITE);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header("SLAVE");
    ui_draw_frame_placeholder();
    ui_draw_footer();
}

static void master_draw_home(void)
{
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_IMG_Y, lcddev.width - 1, UI_IMG_Y + IMG_HEIGHT - 1, WHITE);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header("MASTER");
    ui_draw_frame_placeholder();
    if (g_debug_info[0]) {
        lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, g_debug_info, DARKBLUE);
    }
    if (s_paused) {
        char rmsg[36];
        snprintf(rmsg, 36, "Paused: %lu/75 blocks", (unsigned long)s_pause_done);
        lcd_show_string(10, UI_STATUS_Y + 18, 300, 16, 16, rmsg, RED);
    }
    ui_draw_footer();
}

/* 从机续传重发: 收到ACK+bitmap后重传缺失块 */
static void slave_resume_send(uint8_t *bitmap)
{
    if (!s_slave_img_buf) return;

    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
    ui_draw_header_preview(0);
    ui_draw_frame();
    lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, "Resume reTX...", DARKBLUE);
    ui_draw_progress_bar(0);
    ui_draw_footer();

    uint8_t missing = 0;
    for (uint16_t b = 0; b < TOTAL_BLOCKS; b++) {
        if (!(bitmap[b / 8] & (1 << (b % 8)))) missing++;
    }
    {
        char mmsg[32];
        snprintf(mmsg, 32, "Missing: %d blocks", missing);
        lcd_show_string(20, UI_STATUS_Y + 18, 280, 16, 16, mmsg, RED);
    }

    uint8_t sent_cnt = 0;
    for (uint16_t b = 0; b < TOTAL_BLOCKS; b++) {
        if (!(bitmap[b / 8] & (1 << (b % 8)))) {
            for (uint8_t pkt = 0; pkt < PKTS_PER_BLOCK; pkt++) {
                uint8_t frame[DAT_FRAME_LEN];
                memcpy(frame, CMD_DAT, 5);
                frame[5] = (uint8_t)b;
                frame[6] = pkt;
                memcpy(frame + 7, s_slave_img_buf + b * BLOCK_SIZE + pkt * SEND_CHUNK, SEND_CHUNK);
                uint16_t crc = crc16_calc(frame + 7, SEND_CHUNK);
                frame[7 + SEND_CHUNK]     = (uint8_t)(crc >> 8);
                frame[7 + SEND_CHUNK + 1] = (uint8_t)(crc & 0xFF);
                send_data(frame, DAT_FRAME_LEN);
                delay_ms(PKT_DELAY_MS);
            }
            sent_cnt++;
            if (sent_cnt % 5 == 0) {
                char pmsg[32];
                snprintf(pmsg, 32, "Resume %d/%d", sent_cnt, missing);
                lcd_fill(20, UI_STATUS_Y, 300, UI_STATUS_Y + 16, WHITE);
                lcd_show_string(20, UI_STATUS_Y, 280, 16, 16, pmsg, DARKBLUE);
                ui_draw_progress_bar((uint8_t)((uint32_t)sent_cnt * 100 / missing));
            }
        }
    }

    send_data((uint8_t*)CMD_DONE, 5);
    ui_draw_progress_bar(100);
    lcd_show_string(20, UI_STATUS_Y + 18, 280, 16, 16, "Done! Wait confirm...  ", GREEN);

    uint8_t got_nok = 0;
    for (uint8_t round = 0; round < 5 && !got_nok; round++) {
        send_data((uint8_t*)CMD_DONE, 5);
        for (uint16_t tick = 0; tick < 50 && !got_nok; tick++) {
            uint8_t *rp = atk_mw1278d_uart_rx_get_frame();
            if (rp) {
                uint16_t rl = atk_mw1278d_uart_rx_get_frame_len();
                if (rl >= 5 && memcmp(rp, CMD_NOK, 5) == 0) {
                    got_nok = 1;
                }
                if (rl >= ACK_FRAME_LEN && memcmp(rp, CMD_ACK, 5) == 0) {
                    uint8_t bm2[10];
                    memcpy(bm2, rp + 5, 10);
                    for (uint16_t b2 = 0; b2 < TOTAL_BLOCKS; b2++) {
                        if (!(bm2[b2 / 8] & (1 << (b2 % 8)))) {
                            for (uint8_t pkt = 0; pkt < PKTS_PER_BLOCK; pkt++) {
                                uint8_t fr[DAT_FRAME_LEN];
                                memcpy(fr, CMD_DAT, 5);
                                fr[5] = (uint8_t)b2;
                                fr[6] = pkt;
                                memcpy(fr + 7, s_slave_img_buf + b2 * BLOCK_SIZE + pkt * SEND_CHUNK, SEND_CHUNK);
                                uint16_t c = crc16_calc(fr + 7, SEND_CHUNK);
                                fr[7 + SEND_CHUNK]     = (uint8_t)(c >> 8);
                                fr[7 + SEND_CHUNK + 1] = (uint8_t)(c & 0xFF);
                                send_data(fr, DAT_FRAME_LEN);
                                delay_ms(PKT_DELAY_MS);
                            }
                        }
                    }
                    send_data((uint8_t*)CMD_DONE, 5);
                }
                atk_mw1278d_uart_rx_restart();
            }
            delay_ms(10);
        }
    }

    if (got_nok) {
        lcd_show_string(80, UI_STATUS_Y, 160, 16, 16, "Resume OK!", GREEN);
    } else {
        lcd_show_string(80, UI_STATUS_Y, 160, 16, 16, "Resume timeout", RED);
    }
    delay_ms(2000);
}

/* ======================================================================== */
/* 从机主循环：等待 REQ -> 拍照 -> 压缩 -> Base64 编码 -> LoRa 发送            */
/* KEY2 切换：首页 / 信道设置                                                 */
/* ======================================================================== */
static void mode_slave(void)
{
    uint8_t cam_ok = 0;
    g_is_slave = 1;

    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_clear(WHITE);
    ui_draw_header("SLAVE");

    lcd_show_string(10, UI_STATUS_Y, 240, 16, 16, "Init...", RED);

    g_lora_ch = rom_load_channel();

    if (SD_Init() == SD_OK) {
        g_sd_ok = 1;
        sd_validate_photo_count();
    } else {
        g_sd_ok = 0;
    }

    if (lora_init_hw() != 0) {
        ui_show_centered24(IMG_HEIGHT/2 - 12, "LoRa Init Fail", RED);
        while (1);
    }

    lcd_show_string(10, 50, 240, 16, 16, "Init Camera...", RED);
    if (camera_init() == 0) {
        cam_ok = 1;
    }
    lcd_clear(WHITE);

    if (!cam_ok) {
        ui_show_centered24(IMG_HEIGHT/2 - 12, "Camera not found", RED);
    }

    slave_draw_home();
    drain_at_responses();

    while (1) {
        uint8_t key = key_scan(0);

        if (key == KEY2_PRES) {
            while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
            if (g_settings_mode == 1) {
                uint8_t ch_changed = (g_lora_ch != g_ch_original);
                g_settings_mode = 0;
                if (ch_changed) {
                    uint8_t new_ch = g_lora_ch;
                    if (request_peer_channel_change(new_ch) != 0) {
                        g_lora_ch = g_ch_original;
                        lcd_scan_dir(DFT_SCAN_DIR);
                        lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y + 16, WHITE);
                        lcd_show_string(10, UI_STATUS_Y, 300, 16, 16,
                                        "Sync failed, CH restored", RED);
                        delay_ms(2000);
                    }
                }
                slave_draw_home();
            } else {
                g_ch_original = g_lora_ch;
                g_settings_mode = 1;
                lcd_enter_settings(g_lora_ch, g_sd_ok, sd_get_photo_count());
            }
        }

        if (g_settings_mode == 1) {
            if (key == KEY1_PRES) {
                g_lora_ch = (g_lora_ch >= 31) ? 0 : g_lora_ch + 1;
                lcd_update_ch(g_lora_ch);
                while (HAL_GPIO_ReadPin(KEY1_GPIO_PORT, KEY1_GPIO_PIN) == 0) delay_ms(5);
                { uint32_t _s = 0; while (_s < 100) { if (HAL_GPIO_ReadPin(KEY1_GPIO_PORT, KEY1_GPIO_PIN) == 0) _s = 0; else { delay_ms(1); _s++; } } }
                continue;
            }
            if (key == KEY0_PRES) {
                g_lora_ch = (g_lora_ch == 0) ? 31 : g_lora_ch - 1;
                lcd_update_ch(g_lora_ch);
                while (HAL_GPIO_ReadPin(KEY0_GPIO_PORT, KEY0_GPIO_PIN) == 0) delay_ms(5);
                {
                    uint32_t s = 0;
                    while (s < 120) {
                        if (HAL_GPIO_ReadPin(KEY0_GPIO_PORT, KEY0_GPIO_PIN) == 0)
                            s = 0;
                        else { delay_ms(1); s++; }
                    }
                }
                continue;
            }
        }

        uint8_t *f = atk_mw1278d_uart_rx_get_frame();
        if (f) {
            uint16_t len = atk_mw1278d_uart_rx_get_frame_len();

            if (len >= 5 && memcmp(f, CMD_REQ, 5) == 0) {
#if MODE_JPEG
                uint8_t cap_ret = slave_capture_send_jpeg();
#else
                uint8_t cap_ret = slave_capture_and_send();
#endif

                if (cap_ret != 0) {
                    char ef[24];
                    snprintf(ef, 24, "Capture fail:%d", cap_ret);
                    lcd_scan_dir(DFT_SCAN_DIR);
                    ui_show_centered24(IMG_HEIGHT/2, ef, RED);
                    delay_ms(3000);
                }

                atk_mw1278d_uart_rx_restart();
                slave_draw_home();
                continue;
            }

            if (len >= ACK_FRAME_LEN && memcmp(f, CMD_ACK, 5) == 0 && s_slave_img_buf) {
                uint8_t bitmap[10];
                memcpy(bitmap, f + 5, 10);
                uint8_t missing = 0;
                for (uint16_t bi = 0; bi < TOTAL_BLOCKS; bi++) {
                    if (!(bitmap[bi / 8] & (1 << (bi % 8)))) missing++;
                }
                if (missing > 0 && missing < TOTAL_BLOCKS) {
                    atk_mw1278d_uart_rx_restart();
                    slave_resume_send(bitmap);
                    slave_draw_home();
                    continue;
                }
            }

            if (len >= 6 && memcmp(f, CMD_CHN, 5) == 0) {
                uint8_t new_ch = f[5];
                if (new_ch <= 31) {
                    accept_peer_channel_change(new_ch);
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y + 16, WHITE);
                    {
                        char chmsg[24];
                        snprintf(chmsg, 24, "CH->%d by Master", new_ch);
                        lcd_show_string(10, UI_STATUS_Y, 200, 16, 16, chmsg, GREEN);
                    }
                    ui_draw_footer();
                    delay_ms(2000);
                }
                atk_mw1278d_uart_rx_restart();
                slave_draw_home();
                continue;
            }

            if (len >= 5 && memcmp(f, CMD_RST, 5) == 0) {
                send_data((uint8_t*)CMD_OK, 5);
                delay_ms(100);
                lcd_scan_dir(DFT_SCAN_DIR);
                lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y + 16, WHITE);
                ui_show_centered24(UI_STATUS_Y, "Remote Reset!", RED);
                delay_ms(1000);
                NVIC_SystemReset();
            }

            if (len >= 5 && memcmp(f, CMD_STS, 5) == 0) {
                uint8_t reply[10];
                memcpy(reply, CMD_OK, 5);
                reply[5] = g_lora_ch;
                reply[6] = g_sd_ok;
                uint16_t pcnt = (uint16_t)sd_get_photo_count();
                reply[7] = (uint8_t)(pcnt & 0xFF);
                reply[8] = (uint8_t)(pcnt >> 8);
                reply[9] = cam_ok;
                send_data(reply, 10);
                lcd_scan_dir(DFT_SCAN_DIR);
                lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y + 16, WHITE);
                lcd_show_string(10, UI_STATUS_Y, 200, 16, 16, "Status reported", GREEN);
                delay_ms(1000);
                atk_mw1278d_uart_rx_restart();
                slave_draw_home();
                continue;
            }

            atk_mw1278d_uart_rx_restart();
        }

        if (g_dbg_force_req) {
            g_dbg_force_req = 0;

#if MODE_JPEG
            uint8_t cap_ret = slave_capture_send_jpeg();
#else
            uint8_t cap_ret = slave_capture_and_send();
#endif
            if (cap_ret != 0) {
                char ef[24];
                snprintf(ef, 24, "SWD cap fail:%d", cap_ret);
                lcd_scan_dir(DFT_SCAN_DIR);
                ui_show_centered24(IMG_HEIGHT/2, ef, RED);
                delay_ms(3000);
            }
            atk_mw1278d_uart_rx_restart();
            slave_draw_home();
            continue;
        }

        if (cam_ok && !g_settings_mode) {
            atk_mc2640_get_frame((uint32_t)&LCD->LCD_RAM,
                ATK_MC2640_GET_TYPE_DTS_16B_NOINC, demo_reset_lcd);
        }
    }
}

/* SD 卡删除照片: 将末尾照片覆盖到被删位置, 计数减1 */
static uint8_t sd_delete_photo(uint32_t del_idx, uint8_t *tmp_buf)
{
    uint8_t buf[512];
    uint32_t cnt;

    if (!g_sd_ok || del_idx == 0) return 1;
    if (SD_ReadDisk(buf, SD_PHOTO_CNT_SEC, 1)) return 1;
    cnt = *(uint32_t *)buf;
    if (del_idx > cnt || cnt == 0) return 1;

    if (del_idx < cnt) {
        uint32_t src_sec = SD_PHOTO_DATA_SEC + (cnt - 1) * SD_SECTORS_PER_PHOTO;
        uint32_t dst_sec = SD_PHOTO_DATA_SEC + (del_idx - 1) * SD_SECTORS_PER_PHOTO;
        for (uint32_t i = 0; i < SD_SECTORS_PER_PHOTO; i++) {
            if (SD_ReadDisk(tmp_buf, src_sec + i, 1)) return 1;
            if (SD_WriteDisk(tmp_buf, dst_sec + i, 1)) return 1;
        }
    }

    cnt--;
    memcpy(buf, &cnt, 4);
    if (SD_WriteDisk(buf, SD_PHOTO_CNT_SEC, 1)) return 1;
    return 0;
}

/* 透明化照片(像素与白色50%混合) */
static void sd_browse_fade(uint8_t *buf)
{
    for (uint32_t i = 0; i < RAW_SIZE; i += 2) {
        uint16_t px = (uint16_t)buf[i] | ((uint16_t)buf[i + 1] << 8);
        uint16_t r = (px >> 11) & 0x1F;
        uint16_t g = (px >> 5) & 0x3F;
        uint16_t b = px & 0x1F;
        r = (r + 31) / 2;
        g = (g + 63) / 2;
        b = (b + 31) / 2;
        uint16_t out = (r << 11) | (g << 5) | b;
        buf[i]     = (uint8_t)(out & 0xFF);
        buf[i + 1] = (uint8_t)(out >> 8);
    }
    lcd_scan_dir(DFT_SCAN_DIR);
    LCD_ShowImage(0, UI_IMG_Y, IMG_WIDTH, IMG_HEIGHT, buf);
}

/* 刷新照片显示+信息 */
static void sd_browse_refresh(uint8_t *buf, uint32_t idx, uint32_t tot, char *pmsg)
{
    uint32_t sec = SD_PHOTO_DATA_SEC + (idx - 1) * SD_SECTORS_PER_PHOTO;
    for (uint32_t i = 0; i < SD_SECTORS_PER_PHOTO; i++)
        SD_ReadDisk(buf + i * 512, sec + i, 1);
    lcd_scan_dir(DFT_SCAN_DIR);
    LCD_ShowImage(0, UI_IMG_Y, IMG_WIDTH, IMG_HEIGHT, buf);
    ui_draw_header_preview(1);
    ui_draw_frame();
    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_Y + 36, WHITE);
    snprintf(pmsg, 32, "Photo: %lu / %lu", (unsigned long)idx, (unsigned long)tot);
    lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, pmsg, DARKBLUE);
    ui_draw_footer();
}

/* SD 卡照片浏览 */
static void sd_browse_photos(void)
{
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_clear(WHITE);
    ui_draw_header("MASTER");
    ui_draw_footer();
    if (!g_sd_ok) {
        ui_show_centered24(120, "NO SD CARD!", RED);
        while (key_scan(0) != KEY2_PRES);
        while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
        return;
    }
    uint32_t total = sd_get_photo_count();
    uint8_t *sd_photo_buf = mymalloc(SRAMEX, RAW_SIZE);
    if (!sd_photo_buf) {
        ui_show_centered24(120, "No mem!", RED);
        while (key_scan(0) != KEY2_PRES);
        while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
        return;
    }
    if (total == 0) {
        ui_show_centered24(120, "No photos!", RED);
        while (key_scan(0) != KEY2_PRES);
        while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
        if (sd_photo_buf) myfree(SRAMEX, sd_photo_buf);
        return;
    }
    uint32_t index = total;
    uint8_t browsing = 1;
    char pmsg[32];

    lcd_clear(WHITE);
    sd_browse_refresh(sd_photo_buf, index, total, pmsg);

    while (browsing) {
        uint8_t k = key_scan(0);

        if (k == WKUP_PRES) {
            uint32_t hold = 0;
            while (HAL_GPIO_ReadPin(WKUP_GPIO_PORT, WKUP_GPIO_PIN) == 1) {
                delay_ms(10);
                hold += 10;
                if (hold > 600) break;
            }

            if (hold > 600) {
                while (HAL_GPIO_ReadPin(WKUP_GPIO_PORT, WKUP_GPIO_PIN) == 1) delay_ms(5);
                sd_browse_fade(sd_photo_buf);
                lcd_scan_dir(DFT_SCAN_DIR);
                ui_show_centered24(UI_IMG_Y + 100, "Delete ALL?", RED);
                uint8_t confirmed = 0;
                while (1) {
                    uint8_t ck = key_scan(0);
                    if (ck == WKUP_PRES) {
                        while (HAL_GPIO_ReadPin(WKUP_GPIO_PORT, WKUP_GPIO_PIN) == 1) delay_ms(5);
                        delay_ms(120);
                        confirmed = 1;
                        break;
                    }
                    if (ck == KEY2_PRES) {
                        while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
                        break;
                    }
                }
                if (confirmed) {
                    uint8_t zbuf[4] = {0};
                    if (SD_WriteDisk(zbuf, SD_PHOTO_CNT_SEC, 1) == 0) {
                        total = 0;
                        lcd_clear(WHITE);
                        ui_draw_header("MASTER");
                        ui_draw_footer();
                        ui_show_centered24(120, "All deleted!", GREEN);
                        while (key_scan(0) != KEY2_PRES);
                        while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
                        browsing = 0;
                    } else {
                        lcd_scan_dir(DFT_SCAN_DIR);
                        lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
                        lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, "Delete failed!", RED);
                        delay_ms(2000);
                        {
                            uint32_t sec2 = SD_PHOTO_DATA_SEC + (index - 1) * SD_SECTORS_PER_PHOTO;
                            for (uint32_t i2 = 0; i2 < SD_SECTORS_PER_PHOTO; i2++)
                                SD_ReadDisk(sd_photo_buf + i2 * 512, sec2 + i2, 1);
                        }
                        sd_browse_refresh(sd_photo_buf, index, total, pmsg);
                    }
                } else {
                    {
                        uint32_t sec2 = SD_PHOTO_DATA_SEC + (index - 1) * SD_SECTORS_PER_PHOTO;
                        for (uint32_t i2 = 0; i2 < SD_SECTORS_PER_PHOTO; i2++)
                            SD_ReadDisk(sd_photo_buf + i2 * 512, sec2 + i2, 1);
                    }
                    sd_browse_refresh(sd_photo_buf, index, total, pmsg);
                }
            } else {
                sd_browse_fade(sd_photo_buf);
                lcd_scan_dir(DFT_SCAN_DIR);
                ui_show_centered24(UI_IMG_Y + 100, "Delete this?", RED);
                uint8_t confirmed = 0;
                while (1) {
                    uint8_t ck = key_scan(0);
                    if (ck == WKUP_PRES) {
                        while (HAL_GPIO_ReadPin(WKUP_GPIO_PORT, WKUP_GPIO_PIN) == 1) delay_ms(5);
                        delay_ms(120);
                        confirmed = 1;
                        break;
                    }
                    if (ck == KEY2_PRES) {
                        while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
                        break;
                    }
                }
                if (confirmed) {
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
                    lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, "Deleting...", RED);
                    if (sd_delete_photo(index, sd_photo_buf) == 0) {
                        total = sd_get_photo_count();
                        if (total == 0) {
                            lcd_clear(WHITE);
                            ui_draw_header("MASTER");
                            ui_draw_footer();
                            ui_show_centered24(120, "No photos!", RED);
                            while (key_scan(0) != KEY2_PRES);
                            while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
                            browsing = 0;
                        } else {
                            if (index > total) index = total;
                            sd_browse_refresh(sd_photo_buf, index, total, pmsg);
                            lcd_show_string(10, UI_STATUS_Y + 16, 300, 16, 16, "Deleted!", GREEN);
                        }
                    } else {
                        lcd_scan_dir(DFT_SCAN_DIR);
                        lcd_fill(0, UI_STATUS_Y, lcddev.width - 1, UI_STATUS_CLEAR_Y2, WHITE);
                        lcd_show_string(10, UI_STATUS_Y, 300, 16, 16, "Delete failed!", RED);
                        delay_ms(2000);
                        {
                            uint32_t sec2 = SD_PHOTO_DATA_SEC + (index - 1) * SD_SECTORS_PER_PHOTO;
                            for (uint32_t i2 = 0; i2 < SD_SECTORS_PER_PHOTO; i2++)
                                SD_ReadDisk(sd_photo_buf + i2 * 512, sec2 + i2, 1);
                        }
                        sd_browse_refresh(sd_photo_buf, index, total, pmsg);
                    }
                } else {
                    {
                        uint32_t sec2 = SD_PHOTO_DATA_SEC + (index - 1) * SD_SECTORS_PER_PHOTO;
                        for (uint32_t i2 = 0; i2 < SD_SECTORS_PER_PHOTO; i2++)
                            SD_ReadDisk(sd_photo_buf + i2 * 512, sec2 + i2, 1);
                    }
                    sd_browse_refresh(sd_photo_buf, index, total, pmsg);
                }
            }
            continue;
        }

        if (k == KEY2_PRES) {
            while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
            browsing = 0;
            break;
        }

        if (k == KEY1_PRES && total > 0) {
            index = (index >= total) ? 1 : index + 1;
            sd_browse_refresh(sd_photo_buf, index, total, pmsg);
            while (HAL_GPIO_ReadPin(KEY1_GPIO_PORT, KEY1_GPIO_PIN) == 0) delay_ms(5);
        }

        if (k == KEY0_PRES && total > 0) {
            index = (index <= 1) ? total : index - 1;
            sd_browse_refresh(sd_photo_buf, index, total, pmsg);
            while (HAL_GPIO_ReadPin(KEY0_GPIO_PORT, KEY0_GPIO_PIN) == 0) delay_ms(5);
        }
    }
    myfree(SRAMEX, sd_photo_buf);
}

/* ======================================================================== */
/* 主机远程控制功能                                                          */
/* ======================================================================== */

static uint8_t master_remote_change_ch(uint8_t new_ch)
{
    return request_peer_channel_change(new_ch);
}

static uint8_t master_remote_reset(void)
{
    uint16_t tick;

    send_data((uint8_t*)CMD_RST, 5);

    for (tick = 0; tick < 200; tick++) {
        uint8_t *rp = atk_mw1278d_uart_rx_get_frame();
        if (rp) {
            uint16_t rl = atk_mw1278d_uart_rx_get_frame_len();
            if (rl >= 5 && memcmp(rp, CMD_OK, 5) == 0) {
                atk_mw1278d_uart_rx_restart();
                return 0;
            }
            atk_mw1278d_uart_rx_restart();
        }
        delay_ms(10);
    }
    return 1;
}

static uint8_t master_remote_status(uint8_t *ch, uint8_t *sd_ok,
                                     uint16_t *photo_cnt, uint8_t *cam_ok)
{
    uint16_t tick;

    send_data((uint8_t*)CMD_STS, 5);

    for (tick = 0; tick < 300; tick++) {
        uint8_t *rp = atk_mw1278d_uart_rx_get_frame();
        if (rp) {
            uint16_t rl = atk_mw1278d_uart_rx_get_frame_len();
            if (rl >= 10 && memcmp(rp, CMD_OK, 5) == 0) {
                *ch = rp[5];
                *sd_ok = rp[6];
                *photo_cnt = (uint16_t)rp[7] | ((uint16_t)rp[8] << 8);
                *cam_ok = rp[9];
                atk_mw1278d_uart_rx_restart();
                return 0;
            }
            atk_mw1278d_uart_rx_restart();
        }
        delay_ms(10);
    }
    return 1;
}

/* ======================================================================== */
/* 主机主循环：KEY1发送REQ -> 接收 -> 解码 -> LCD显示 -> SD保存             */
/* KEY2循环：首页 / 信道设置 / SD浏览                                      */
/* ======================================================================== */
static void mode_master(void)
{
    lcd_scan_dir(DFT_SCAN_DIR);
    lcd_clear(WHITE);
    ui_draw_header("MASTER");

    lcd_show_string(10, UI_STATUS_Y, 240, 16, 16, "Init...", RED);

    g_lora_ch = rom_load_channel();

    lcd_show_string(10, UI_STATUS_Y+16, 240, 16, 16, "Init SD...", RED);
    if (SD_Init() == SD_OK) {
        g_sd_ok = 1;
        sd_validate_photo_count();
    }

    if (lora_init_hw() != 0) {
        ui_show_centered24(IMG_HEIGHT/2 - 12, "LoRa Init Fail", RED);
        while (1);
    }
    master_draw_home();
    drain_at_responses();

    while (1) {
        uint8_t key = key_scan(0);

        /* KEY2: 三档循环 */
        if (key == KEY2_PRES) {
            while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
            if (g_settings_mode == 0) {
                g_ch_original = g_lora_ch;
                g_settings_mode = 1;
                lcd_enter_settings(g_lora_ch, g_sd_ok, sd_get_photo_count());
            } else if (g_settings_mode == 1) {
                uint8_t ch_changed = (g_lora_ch != g_ch_original);
                g_settings_mode = 2;
                if (ch_changed) {
                    uint8_t new_ch = g_lora_ch;
                    if (request_peer_channel_change(new_ch) != 0) {
                        g_lora_ch = g_ch_original;
                        lcd_scan_dir(DFT_SCAN_DIR);
                        lcd_fill(0, UI_STATUS_Y, 319, UI_STATUS_Y + 16, WHITE);
                        lcd_show_string(10, UI_STATUS_Y, 300, 16, 16,
                                        "Sync failed, CH restored", RED);
                        delay_ms(2000);
                    }
                }
                lcd_scan_dir(DFT_SCAN_DIR);
                lcd_clear(WHITE);
                sd_browse_photos();
                g_settings_mode = 0;
                master_draw_home();
            } else {
                g_settings_mode = 0;
                master_draw_home();
            }
        }
        if (g_settings_mode == 1) {
            if (key == KEY1_PRES) {
                g_lora_ch = (g_lora_ch >= 31) ? 0 : g_lora_ch + 1;
                lcd_update_ch(g_lora_ch);
                while (HAL_GPIO_ReadPin(KEY1_GPIO_PORT, KEY1_GPIO_PIN) == 0) delay_ms(5);
                { uint32_t _s = 0; while (_s < 100) { if (HAL_GPIO_ReadPin(KEY1_GPIO_PORT, KEY1_GPIO_PIN) == 0) _s = 0; else { delay_ms(1); _s++; } } }
                continue;
            }
            if (key == KEY0_PRES) {
                g_lora_ch = (g_lora_ch == 0) ? 31 : g_lora_ch - 1;
                lcd_update_ch(g_lora_ch);
                while (HAL_GPIO_ReadPin(KEY0_GPIO_PORT, KEY0_GPIO_PIN) == 0) delay_ms(5);
                {
                    uint32_t s = 0;
                    while (s < 120) {
                        if (HAL_GPIO_ReadPin(KEY0_GPIO_PORT, KEY0_GPIO_PIN) == 0)
                            s = 0;
                        else { delay_ms(1); s++; }
                    }
                }
                continue;
            }
        }

        if (key == KEY1_PRES) {
            while (HAL_GPIO_ReadPin(KEY1_GPIO_PORT, KEY1_GPIO_PIN) == 0) delay_ms(5);
            if (s_paused && s_pause_buf) {
                uint8_t ack[ACK_FRAME_LEN];
                memcpy(ack, CMD_ACK, 5);
                memcpy(ack + 5, s_pause_bitmap, 10);
                send_data(ack, ACK_FRAME_LEN);
                atk_mw1278d_uart_rx_restart();
                master_start_receive_resume(s_pause_buf, s_pause_bitmap, s_pause_done);
                s_pause_buf = NULL;
                s_paused = 0;
            } else {
                send_data((uint8_t*)CMD_REQ, 5);
                atk_mw1278d_uart_rx_restart();
                master_start_receive();
            }
            lcd_scan_dir(DFT_SCAN_DIR);
            lcd_fill(0, IMG_HEIGHT, lcddev.width - 1, lcddev.height - 1, WHITE);
            master_draw_home();
            atk_mw1278d_uart_rx_restart();
            continue;
        }

        if (key == KEY0_PRES && s_paused) {
            while (HAL_GPIO_ReadPin(KEY0_GPIO_PORT, KEY0_GPIO_PIN) == 0) delay_ms(5);
            if (s_pause_buf) {
                myfree(SRAMEX, s_pause_buf);
                s_pause_buf = NULL;
            }
            s_paused = 0;
            memset(s_pause_bitmap, 0, 10);
            s_pause_done = 0;
            master_draw_home();
            continue;
        }

        if (g_usart_rx_sta & 0x8000) {
            g_usart_rx_buf[g_usart_rx_sta & 0x3FFF] = '\0';
            if (strstr((char*)g_usart_rx_buf, "KEY1") ||
                strstr((char*)g_usart_rx_buf, "REQ")) {
                lcd_show_string(10, 30, 300, 16, 16, "REQ已发送，等待中...", BLUE);
                send_data((uint8_t*)CMD_REQ, 5);
                master_start_receive();
                lcd_fill(0, IMG_HEIGHT, lcddev.width - 1, lcddev.height - 1, WHITE);
                master_draw_home();
                atk_mw1278d_uart_rx_restart();
            }
            else if (g_usart_rx_buf[0] == 'C' && g_usart_rx_buf[1] == 'H') {
                uint8_t new_ch = (uint8_t)atoi((char*)&g_usart_rx_buf[2]);
                if (new_ch <= 31) {
                    char chmsg[32];
                    lcd_scan_dir(DFT_SCAN_DIR);
                    snprintf(chmsg, 32, "Set slave CH:%d ...", new_ch);
                    lcd_show_string(10, UI_STATUS_Y - 16, 300, 16, 16, chmsg, BLUE);
                    uint8_t ret = master_remote_change_ch(new_ch);
                    if (ret == 0) {
                        snprintf(chmsg, 32, "Slave CH->%d OK!", new_ch);
                        lcd_show_string(10, UI_STATUS_Y - 16, 300, 16, 16, chmsg, GREEN);
                    } else {
                        lcd_show_string(10, UI_STATUS_Y - 16, 300, 16, 16, "Slave CH timeout!", RED);
                    }
                    delay_ms(2000);
                    master_draw_home();
                }
            }
            else if (strstr((char*)g_usart_rx_buf, "RST")) {
                lcd_show_string(10, UI_STATUS_Y - 16, 300, 16, 16, "Remote reset...", BLUE);
                uint8_t ret = master_remote_reset();
                if (ret == 0) {
                    lcd_show_string(10, UI_STATUS_Y - 16, 300, 16, 16, "Slave reset OK!", GREEN);
                } else {
                    lcd_show_string(10, UI_STATUS_Y - 16, 300, 16, 16, "Slave no response!", RED);
                }
                delay_ms(2000);
                master_draw_home();
            }
            else if (strstr((char*)g_usart_rx_buf, "STS")) {
                uint8_t ch, sd_ok, cam_ok;
                uint16_t pcnt;
                lcd_show_string(10, UI_STATUS_Y - 16, 300, 16, 16, "Query slave...", BLUE);
                uint8_t ret = master_remote_status(&ch, &sd_ok, &pcnt, &cam_ok);
                if (ret == 0) {
                    lcd_scan_dir(DFT_SCAN_DIR);
                    lcd_fill(0, UI_STATUS_Y - 16, 319, UI_STATUS_CLEAR_Y2, WHITE);
                    {
                        char s1[32], s2[32], s3[32];
                        snprintf(s1, 32, "Slave CH:%d", ch);
                        snprintf(s2, 32, "SD:%s Photos:%d", sd_ok ? "OK" : "NO", pcnt);
                        snprintf(s3, 32, "Camera:%s", cam_ok ? "OK" : "NO");
                        lcd_show_string(10, UI_STATUS_Y - 16,      300, 16, 16, s1, DARKBLUE);
                        lcd_show_string(10, UI_STATUS_Y - 16 + 18, 300, 16, 16, s2, DARKBLUE);
                        lcd_show_string(10, UI_STATUS_Y - 16 + 36, 300, 16, 16, s3, DARKBLUE);
                    }
                    while (key_scan(0) != KEY2_PRES);
                    while (HAL_GPIO_ReadPin(KEY2_GPIO_PORT, KEY2_GPIO_PIN) == 0) delay_ms(5);
                } else {
                    lcd_show_string(10, UI_STATUS_Y - 16, 300, 16, 16, "Slave no response!", RED);
                    delay_ms(2000);
                }
                master_draw_home();
            }
            g_usart_rx_sta = 0;
            continue;
        }

        uint8_t *f = atk_mw1278d_uart_rx_get_frame();
        if (f) {
            uint16_t len = atk_mw1278d_uart_rx_get_frame_len();
            if (len >= 6 && memcmp(f, CMD_CHN, 5) == 0) {
                uint8_t new_ch = f[5];
                if (new_ch <= 31) {
                    accept_peer_channel_change(new_ch);
                    g_settings_mode = 0;
                    master_draw_home();
                }
                atk_mw1278d_uart_rx_restart();
                continue;
            }
            if (len >= 5 && memcmp(f, CMD_PHO, 5) == 0) {
#if MODE_JPEG
                /* JPEG 新协议头: ?PHO? + len_hi + len_lo (7B) */
                uint16_t jlen = ((uint16_t)f[5] << 8) | f[6];
                atk_mw1278d_uart_rx_restart();
                master_receive_jpeg(jlen);
#else
                master_start_receive();
                lcd_fill(0, IMG_HEIGHT, lcddev.width - 1, lcddev.height - 1, WHITE);
                master_draw_home();
#endif
            }
            atk_mw1278d_uart_rx_restart();
        }
    }
}

/* ===== 编译时角色选择 ===== */
/* 启动模式：KEY0按住=SLAVE，松开=MASTER */

//#define FORCE_SLAVE
//#define FORCE_MASTER
void demo_run(void)
{
#ifdef FORCE_MASTER
    g_dbg_role = 1;
    mode_master();
#elif defined(FORCE_SLAVE)
    g_dbg_role = 2;
    mode_slave();
#else
    if (KEY0 == 0) {
        g_dbg_role = 2;
        mode_slave();
        return;
    }
    g_dbg_role = 1;
    mode_master();
#endif
}
