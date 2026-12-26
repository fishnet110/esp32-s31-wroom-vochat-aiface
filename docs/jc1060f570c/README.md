# JC1060F570C (I&W Y) 板型移植文档

本目录存放 **JC1060F570C** 一体板（ESP32-S31-WROOM-1，兼容 I&W Y 出厂固件硬件）在本仓库的移植开发文档。

## 文档索引

| 文档 | 内容 |
| --- | --- |
| [JC1060F570C_移植改动清单.md](JC1060F570C_移植改动清单.md) | 相对原 VoCat 工程的移植改动：引脚映射、分区表、板级配置、各阶段改动明细 |
| [JC1060F570C_I_W_Y_出厂固件分析.md](JC1060F570C_I_W_Y_出厂固件分析.md) | I&W Y 出厂固件逆向分析：分区布局、固件结构、硬件初始化流程 |
| [JC1060F570C_I_W_Y_技术资料汇总.md](JC1060F570C_I_W_Y_技术资料汇总.md) | 硬件技术资料：I2S TDM 引脚、I2C 地址、ES8389/GT911 配置、关键参数速查 |

## 移植工程代码

完整工程源码位于 [`../../jc1060f570c_port/`](../../jc1060f570c_port/)（独立 ESP-IDF 工程，与仓库根目录的 VoCat 应用互不影响）。

- `main/phase3_main.c`：当前主编译目标（v7.1）
- `main/phase1_main.c` / `phase2_main.c`：显示/音频阶段参考留存（不参与编译）

## 构建与烧录

要求 ESP-IDF **v6.2+**（esp32s31 为预览芯片，设置 target 需带 `--preview`）：

```bash
cd jc1060f570c_port
idf.py --preview set-target esp32s31
idf.py build
idf.py -p <串口> flash monitor
```

## 当前状态（2026-12-26）

| 阶段 | 状态 | 要点 |
| --- | --- | --- |
| 阶段一 · 显示+触摸 | ✅ | 1024×600 RGB + GT911 全屏触摸；修复右偏 320px（set_offset/set_gap 归零）与 LCD underrun |
| 阶段二 · 音频输出 | ✅ | ES8389 DAC 16kHz 干净播放（16kHz 是消除 no_mclk 噪声的关键）；ES8389→NS4150(GPIO42)→J3 喇叭 |
| 阶段三 · 麦克风录音回放 | ✅ v7.1 | v7 修复录音缓冲 2x 指针越界（v6 内存损坏崩溃根因）+ 触摸诊断 UI；v7.1 动态录音时长文案 + 日志格式修复；实测 5 轮录音回放零失败 |
| 阶段四 · 对话链路 | ⏳ 未开始 | 计划接入小智 WebSocket/MQTT |