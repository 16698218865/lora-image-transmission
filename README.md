# LoRa 无线图传系统（STM32F103ZET6 主从一体机）

基于 STM32F103ZET6 的 LoRa 无线图像传输系统，同一份固件通过开机按键选择主/从角色：

- **从机（SLAVE）**：OV2640 拍照 → JPEG 硬件压缩 → 分块经 LoRa 发送
- **主机（MASTER）**：LoRa 接收 → TJpgDec 解码 → 3.5 寸 LCD 显示 + SD 卡存储

## 硬件平台

| 模块 | 型号 | 说明 |
| --- | --- | --- |
| MCU | STM32F103ZET6 | 72MHz / FSMC 驱动 LCD |
| 摄像头 | OV2640（ATK-MC2640） | 支持 RGB565 / JPEG 双格式输出 |
| LoRa | ATK-MW1278D | 19.2kbps 空中速率 |
| 显示 | 3.5 寸 TFT LCD | 320x480，FSMC 接口 |
| 存储 | SD 卡 | SDIO 接口，照片按扇区存储 |

## 传输协议（SR 选择重传）

- 图像按 2KB 分块，滑动窗口 4 块，每包 256B + CRC16-CCITT 校验
- 窗口发完发 `?WIN?` 请求 ACK，主机返回 10 字节位图，仅重传丢失块
- 支持断点续传：传输中断后从机保留图像缓冲，主机以位图触发续传
- JPEG 模式：从机发 `?PHO?+长度头`，主机按长度接收后 TJpgDec 解码显示

## 其他功能

- 信道设置（0~31）持久化到内部 Flash，主机可远程下发 `?CHN?` 同步从机信道
- 远程重启 `?RST?`、状态查询 `?STS?`
- SD 卡照片相册浏览

## 构建

Keil MDK（ARMCC v5）打开 `Projects/MDK-ARM/atk_f103_MASTER.uvprojx` 编译。
注意：Flash 读取魔数的代码对 `-O2` 优化敏感，相关函数已用 `#pragma O0` 局部关闭优化。
