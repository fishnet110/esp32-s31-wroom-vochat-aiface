/*
 * JC1060F570C Phase 5 (外设全接入): ESP32-S31 + 小智 AI 服务
 *   - 继承 Phase 4 对话链路 (esp_xiaozhi WS/OTA, emoji+气泡 UI, 音量修复)
 *   - 新增外设与接口:
 *       1) RX8025 RTC (I2C 0x32, 复用板级 i2c_master 总线):
 *          上电读 RTC 校准系统时间; SNTP 同步成功后把系统时间(UTC)回写 RTC,
 *          断电重启时间不丢。
 *       2) RJ45 以太网 (IP101 PHY, RMII, esp_eth + ethernet_init 组件):
 *          "插网线优先、拔线回退 Wi-Fi" 策略; DHCP 自动获取地址;
 *          开机以太网先拿到 IP 则跳过 Wi-Fi 连接与配网。
 *       3) SNTP 时间同步 (esp_netif_sntp, 首个 IP 事件后启动)。
 *       4) 离线唤醒词 (esp-sr WakeNet9 "你好小智", 模型在 flash model 分区):
 *          独立 WakeNet 接口 (不经 AFE 框架, 省 ~52KB 内部 RAM): 音频任务
 *          持续下混喂 detect() (不依赖说话态), 命中后任务通知 p5_wake_task;
 *          唤醒后走与手动按钮相同路径 (只发 start_listening, 不发唤醒词,
 *          避免服务器 greeting TTS 打断聆听 —— Phase 4 的修复同样适用)。
 *       5) 蓝牙 BLE (NimBLE host): 开机广播 "Xiaozhi-AI" (完整本地名),
 *          断连/连接失败自动恢复广播; 当前仅广播, 无 GATT 服务 (预留扩展)。
 *
 * 线程模型 (沿用 Phase 3 原则: 音频任务绝不调 LVGL):
 *   - p4_audio_task (core1): 采集+下混+WakeNet detect+opus编码+上行, 只写 volatile/调 chat API
 *   - p4_tts_task   (core0): TTS 槽队列 -> 解码+播放
 *   - p5_wake_task  (core0): 等唤醒通知 -> p5_on_wake_word -> 触发聆听
 *   - p4_chat_connect_task (core0, 一次性): 解析服务器配置 -> get_info -> init -> start
 *   - chat 事件/ESP 事件回调: 只写无锁桥 (消息环/emoji/状态), 不碰 LVGL
 *   - LVGL timer (100ms): 轮询无锁桥, 渲染 emoji/状态/消息气泡
 */
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/idf_additions.h"   /* xTaskCreatePinnedToCoreWithCaps (PSRAM 任务栈) */
#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "esp_lcd_panel_io.h"
#include "esp_lv_adapter.h"
#include "lvgl.h"
#include "esp_board_manager_includes.h"
#include "opus.h"
#include "font_emoji.h"
#include "esp_xiaozhi_chat.h"
#include "esp_xiaozhi_info.h"
#include "esp_mcp_engine.h"
#include "wifi_provisioning.h"
/* Phase 5 */
#include <errno.h>
#include "sys/time.h"          /* settimeofday / timegm / gmtime_r */
#include "rx8025.h"            /* RX8025 RTC 驱动 (components/rx8025) */
#include "ethernet_init.h"     /* ethernet_init_all() (IP101/RMII, Kconfig 引脚) */
#include "esp_eth_netif_glue.h" /* esp_eth_new_netif_glue() */
#include "esp_netif_sntp.h"    /* esp_netif_sntp_init + sync 回调 */
/* 独立 WakeNet 接口 (不经 AFE 框架, 省内部 RAM; 见 p5_wakeword_init 注释) */
#include "esp_wn_iface.h"      /* esp_wn_iface_t: create/get_samp_chunksize/detect */
#include "esp_wn_models.h"     /* esp_wn_handle_from_name() + ESP_WN_PREFIX */
#include "model_path.h"        /* esp_srmodel_init / srmodel_list_t */
/* Phase 5: 蓝牙 BLE (NimBLE host + ESP32-S31 BLE 控制器) */
#include "esp_bt.h"                      /* esp_bt_controller_* (分步初始化诊断) */
#include "nimble/nimble_port.h"          /* nimble_port_init/run/deinit */
#include "nimble/nimble_port_freertos.h" /* nimble_port_freertos_init() */
#include "host/ble_hs.h"                 /* ble_hs_cfg / ble_hs_adv_* */
#include "host/ble_hs_id.h"              /* ble_hs_id_infer_auto() */
#include "host/util/util.h"              /* ble_hs_util_ensure_addr() */
#include "services/gap/ble_svc_gap.h"    /* GAP 服务 (设备名) */
/* Phase 5: USB MSC (TF 卡 -> PC U盘, 高速 Type-C 口) */
#include "usb_msc_device.h"

static const char *TAG = "PHASE5";

/* ============ 音频参数 ============ */
#define AUDIO_SAMPLE_RATE       16000
#define AUDIO_CHANNELS          2
#define AUDIO_BITS              16
#define AUDIO_CHUNK_FRAMES      (AUDIO_SAMPLE_RATE / 100)  /* 10 ms = 160 帧 */
/* 音量修复 (#11): 回放太小 -> 输出音量拉满 + 麦增益提高 + TTS 软件增益 1.5x */
#define AUDIO_VOLUME            100                 /* ES8389 DAC 输出 0..100 (原 70) */
#define AUDIO_REC_GAIN          30.0f               /* ES8389 MIC PGA dB (原 24) */
#define TTS_GAIN_X16            24                  /* TTS 软件增益 24/16 = 1.5x 定点 */
#define OPUS_FRAME_SAMPLES      960                 /* 60 ms @16kHz (与 hello 协商一致) */
#define OPUS_BITRATE_BPS        32000
#define LCD_PCLK_HZ             24000000
#define LISTEN_TIMEOUT_MS       120000              /* 聆听态 120s 无操作自动停止 */
/* 唤醒幅度门限: 唤醒词判定阈值调低后, quiet 噪声也会误触; 真实唤醒词峰值
 * 2200+ / 误触 <600, 取 800 作放行下限 (兼顾轻声唤醒)。 */
#define WAKE_MIN_PEAK           800

/* 状态机 */
typedef enum {
    P4_ST_OFFLINE = 0,   /* 未连上服务器 */
    P4_ST_CONNECTING,    /* 传输已启动, 等 CONNECTED/音频通道 */
    P4_ST_IDLE,          /* 空闲, 可开始说话 */
    P4_ST_LISTENING,     /* 上行收集中 (MANUAL) */
    P4_ST_THINKING,      /* 已停止上行, 等服务器回复 */
    P4_ST_SPEAKING,      /* TTS 播放中 */
    P4_ST_ERROR,         /* 配置/连接错误 */
} p4_state_t;

static volatile uint8_t s_state = P4_ST_OFFLINE;
static volatile uint32_t s_state_seq = 0;
static volatile uint8_t s_channel_open = 0;   /* 音频通道 (hello) 已打开 */
static volatile uint8_t s_talk = 0;           /* 正在上行音频 */
static volatile uint32_t s_listen_start = 0;  /* 进入 LISTENING 的 tick */
static volatile esp_xiaozhi_chat_handle_t s_chat = 0;
static volatile uint8_t s_want_open = 0;      /* CONNECTED 到达 -> 需打开音频通道 */

/* 中文字体 (78/xiaozhi-fonts: 普惠体, 覆盖 GB2312+ASCII) */
LV_FONT_DECLARE(font_puhui_20_4);
LV_FONT_DECLARE(font_puhui_16_4);

/* ============ emoji (imgfont, 21 种) ============ */
static const lv_font_t *s_emoji_font = NULL;

/* 状态 -> 默认表情码点 */
static uint32_t p4_state_emoji(p4_state_t st)
{
    switch (st) {
    case P4_ST_OFFLINE:
    case P4_ST_CONNECTING: return 0x1F636; /* neutral  😶 */
    case P4_ST_IDLE:       return 0x1F642; /* happy    🙂 */
    case P4_ST_LISTENING:  return 0x1F62F; /* surprised 😯 */
    case P4_ST_THINKING:   return 0x1F914; /* thinking  🤔 */
    case P4_ST_SPEAKING:   return 0x1F606; /* laughing  😆 */
    case P4_ST_ERROR:      return 0x1F614; /* sad      😢 */
    default:               return 0x1F636;
    }
}

/* LLM 情绪名 -> 码点 (与 font_emoji 内置表一致) */
static const struct { const char *name; uint32_t cp; } s_emotion_map[] = {
    {"neutral", 0x1F636}, {"happy", 0x1F642}, {"laughing", 0x1F606}, {"funny", 0x1F602},
    {"sad", 0x1F614}, {"angry", 0x1F620}, {"crying", 0x1F62D}, {"loving", 0x1F60D},
    {"embarrassed", 0x1F633}, {"surprised", 0x1F62F}, {"shocked", 0x1F631},
    {"thinking", 0x1F914}, {"winking", 0x1F609}, {"cool", 0x1F60E}, {"relaxed", 0x1F60C},
    {"delicious", 0x1F924}, {"kissy", 0x1F618}, {"confident", 0x1F60F},
    {"sleepy", 0x1F634}, {"silly", 0x1F61C}, {"confused", 0x1F644},
};

/* chat 事件推送的情绪覆盖 (无锁桥) */
static volatile uint32_t s_emoji_cp = 0;
static volatile uint8_t s_emoji_over = 0;

static uint32_t p4_emotion_name_to_cp(const char *name)
{
    for (size_t i = 0; i < sizeof(s_emotion_map) / sizeof(s_emotion_map[0]); i++) {
        if (strcmp(s_emotion_map[i].name, name) == 0) {
            return s_emotion_map[i].cp;
        }
    }
    return 0; /* 未知情绪: 不覆盖 */
}

/* 码点 -> UTF-8 (本组件表情均在 U+1F600..U+1F9FF, 4 字节编码) */
static void p4_cp_to_utf8(uint32_t cp, char *out)
{
    if (cp < 0x80) {
        out[0] = (char)cp; out[1] = '\0';
    } else if (cp < 0x800) {
        out[0] = (char)(0xC0 | (cp >> 6));
        out[1] = (char)(0x80 | (cp & 0x3F)); out[2] = '\0';
    } else if (cp < 0x10000) {
        out[0] = (char)(0xE0 | (cp >> 12));
        out[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
        out[2] = (char)(0x80 | (cp & 0x3F)); out[3] = '\0';
    } else {
        out[0] = (char)(0xF0 | (cp >> 18));
        out[1] = (char)(0x80 | ((cp >> 12) & 0x3F));
        out[2] = (char)(0x80 | ((cp >> 6) & 0x3F));
        out[3] = (char)(0x80 | (cp & 0x3F)); out[4] = '\0';
    }
}

/* ============ 状态机 (跨任务调用, 临界区保护) ============ */
static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;

static void p4_set_state(p4_state_t st)
{
    portENTER_CRITICAL(&s_state_mux);
    uint8_t changed = (s_state != (uint8_t)st);
    s_state = (uint8_t)st;
    s_state_seq++;
    s_emoji_over = 0;   /* 状态变化时清除情绪覆盖, 回到状态默认表情 */
    portEXIT_CRITICAL(&s_state_mux);
    if (changed) {
        ESP_LOGI(TAG, "state -> %d", (int)st);
    }
}

/* ============ 消息环 (chat 事件 -> UI, 无锁桥) ============ */
#define P4_MSG_MAX        30
#define P4_MSG_TEXT_MAX   192
typedef struct {
    uint8_t role;   /* 0=user 1=assistant */
    char text[P4_MSG_TEXT_MAX];
} p4_msg_t;

static p4_msg_t s_msgs[P4_MSG_MAX];
static portMUX_TYPE s_msg_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_msg_pushed = 0;    /* 累计推送 */
static volatile uint32_t s_msg_consumed = 0;  /* UI 已消费 */

static void p4_msg_push(uint8_t role, const char *text)
{
    if (!text || !text[0]) return;
    portENTER_CRITICAL(&s_msg_mux);
    uint32_t idx = s_msg_pushed % P4_MSG_MAX;
    s_msgs[idx].role = role;
    strncpy(s_msgs[idx].text, text, P4_MSG_TEXT_MAX - 1);
    s_msgs[idx].text[P4_MSG_TEXT_MAX - 1] = '\0';
    s_msg_pushed++;
    portEXIT_CRITICAL(&s_msg_mux);
}

/* ============ TTS 槽队列 (chat audio 回调 -> tts 任务) ============ */
#define TTS_SLOTS        16
#define TTS_SLOT_BYTES   1400
typedef struct {
    uint8_t slot;
    uint16_t len;
    uint32_t gen;   /* 打断代号: 与 s_tts_gen 不一致的排队项作废 */
} p4_tts_item_t;

/* 槽数据放 PSRAM (22.4KB), 内部 RAM 留给 WiFi/ETH/AFE */
static uint8_t (*s_tts_slots)[TTS_SLOT_BYTES] = NULL;   /* [TTS_SLOTS][TTS_SLOT_BYTES] 动态 PSRAM */
static uint32_t s_tts_len[TTS_SLOTS];
static uint8_t s_tts_busy[TTS_SLOTS];
static QueueHandle_t s_tts_q = NULL;
static SemaphoreHandle_t s_tts_mux = NULL; /* 保护槽分配/释放/打断清理 */
static volatile int8_t s_tts_active = -1;  /* 正在解码播放的槽 (打断时不清理) */
static volatile uint32_t s_tts_gen = 0;    /* 打断代号, 每次 flush +1 */
static volatile uint32_t s_tts_dropped = 0;

/* ============ opus 编解码 ============ */
static OpusEncoder *s_opus_enc = NULL;
static OpusDecoder *s_opus_dec = NULL;

/* ============ 音频 codec (与 Phase 3 相同句柄) ============ */
static esp_codec_dev_handle_t s_play_codec = NULL;
static esp_codec_dev_handle_t s_rec_codec = NULL;

/* ============ Phase 5: RX8025 RTC ============ */
static rx8025_handle_t s_rtc = NULL;   /* NULL = RTC 不可用 (功能降级, 不影响主流程) */

/* ============ Phase 5: 以太网 (IP101/RMII) ============ */
static esp_netif_t *s_eth_netif = NULL;
static volatile uint8_t s_eth_got_ip = 0;  /* 以太网已拿到 IP (优先链路标志) */

/* ============ Phase 5: TF 卡 (SDMMC 4-bit) ============ */
static volatile uint8_t s_sd_mounted = 0;   /* 挂载成功标志 (VFS 路径 /sdcard) */

/* ============ Phase 5: 离线唤醒词 (WakeNet9 "你好小智") ============
 * 独立 WakeNet 接口 (model->create/detect), 不创建完整 AFE 框架:
 * AFE 的 create 会额外吃掉 ~67KB 内部 RAM (任务/环形缓冲/前处理),
 * 而 BLE+WiFi 共存时 esp_wifi_init 峰值需 ~52KB 内部 RAM, 装不下.
 * 我们只用唤醒检测, 所以主采集任务下混后直接 detect(), 命中后通过
 * 任务通知交给 p5_wake_task 处理 (p5_on_wake_word 可能发 WS, 不阻塞采集). */
static const esp_wn_iface_t *s_wn_iface = NULL;
static model_iface_data_t *s_wn_data = NULL;
static srmodel_list_t *s_wn_models = NULL;  /* 保活: 模型名在 mmap 区 */
static int s_wn_chunksize = 0;              /* detect 每帧采样数 (16kHz 单声道) */
static int16_t *s_wn_buf = NULL;            /* 跨 10ms 块累积缓冲 (PSRAM) */
static int s_wn_buf_samples = 0;
static TaskHandle_t s_wake_task_h = NULL;   /* p5_wake_task 句柄 (任务通知用) */
static volatile int s_wake_idx = 0;         /* 待处理唤醒词索引 (1-based) */

static void p5_sntp_start(void);  /* 前向声明: IP 事件处理器 (下文) 会调用 */

/* ============ 网络状态桥 ============ */
static volatile uint8_t s_ip_valid = 0;    /* 当前有可用 IP (用于界面显示) */
static volatile uint8_t s_wifi_got_ip = 0; /* Wi-Fi 链路在线 (与以太网区分) */
static char s_ip_str[20] = {0};
static volatile uint32_t s_ip_seq = 0;
static char s_server_desc[96] = "默认OTA";

/* ============ 上行音频任务: MIC -> opus -> WebSocket ============ */
static void p4_audio_task(void *arg)
{
    (void)arg;
    static int16_t chunk[AUDIO_CHUNK_FRAMES * AUDIO_CHANNELS]; /* 10ms 双声道 */
    static int16_t mono_tmp[AUDIO_CHUNK_FRAMES];               /* 本块下混结果 (AFE/opus 共用) */
    static int16_t mono_acc[OPUS_FRAME_SAMPLES];               /* 60ms 单声道累积 */
    static uint8_t opus_buf[4000];
    uint32_t acc_len = 0;
    int wn_len = 0;    /* WakeNet 暂存累积样本数 (跨 10ms 块, 必须保持) */
    int send_fails = 0;
    uint32_t last_hb = 0;
    /* 诊断 (唤醒词排查): 每秒打印一次电平/调用计数 */
    int16_t diag_peak = 0, diag_lpeak = 0, diag_rpeak = 0;
    uint32_t diag_detect_calls = 0;
    int diag_max_ret = 0;   /* 本秒内 detect() 最大返回值 (0=始终未命中) */

    ESP_LOGI(TAG, "p4_audio_task start (core1): mic -> opus %dHz/%dms/%dbps",
             AUDIO_SAMPLE_RATE, OPUS_FRAME_SAMPLES * 1000 / AUDIO_SAMPLE_RATE, OPUS_BITRATE_BPS);

    /* 首块丢弃: ADC 刚启动数据未稳定 (沿用 Phase 3 经验) */
    esp_codec_dev_read(s_rec_codec, chunk, sizeof(chunk));

    while (1) {
        int ret = esp_codec_dev_read(s_rec_codec, chunk, sizeof(chunk));
        if (ret != ESP_CODEC_DEV_OK) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        /* 双声道 -> 单声道 (唤醒词 WakeNet 与 opus 上行共用)。
         * 本板 ES8389 ADC 两声道为差分接法 (L=+, R=-): 直接 (L+R)/2 会相互
         * 抵消 (实测 L/R 峰值 ~7600 时下混后仅 ~960), 唤醒词收不到声音。
         * 按块比较 (L+R)/2 与 (L-R)/2 的能量, 取能量大者作单声道, 自适应
         * 共相/差分两种接法, 保证喂给模型的信号幅度完整。 */
        int64_t e_sum = 0, e_diff = 0;
        for (int i = 0; i < AUDIO_CHUNK_FRAMES; i++) {
            int32_t l = chunk[i * 2], r = chunk[i * 2 + 1];
            int32_t s = (l + r) / 2, d = (l - r) / 2;
            mono_tmp[i] = (int16_t)s;   /* 默认同相; 差分能量更大时下面整体改写 */
            e_sum += (int64_t)s * s;
            e_diff += (int64_t)d * d;
        }
        if (e_diff > e_sum) {
            for (int i = 0; i < AUDIO_CHUNK_FRAMES; i++) {
                mono_tmp[i] = (int16_t)((chunk[i * 2] - chunk[i * 2 + 1]) / 2);
            }
        }
        for (int i = 0; i < AUDIO_CHUNK_FRAMES; i++) {
            int16_t l = chunk[i * 2], r = chunk[i * 2 + 1];
            int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
            if (al > diag_lpeak) diag_lpeak = al;
            if (ar > diag_rpeak) diag_rpeak = ar;
            int32_t am = mono_tmp[i] < 0 ? -mono_tmp[i] : mono_tmp[i];
            if (am > diag_peak) diag_peak = am;
        }

        /* Phase 5 唤醒词: 不论说话态都把下混单声道喂 WakeNet (需持续运行才能检测)。
         * detect 每次必须恰好 get_samp_chunksize() 样本 (典型 512=32ms), 而采集块
         * 只有 160 样本: wn_len 必须跨 10ms 块累积 (不能在块内清零, 否则永远
         * 凑不满一帧, 模型收不到音频 -> 唤醒词永远不触发)。返回 >0 即唤醒词索引
         * (1-based), 0 未检测; 命中后通知 p5_wake_task 处理, 不阻塞采集。 */
        if (s_wn_iface && s_wn_data && s_wn_buf) {
            for (int i = 0; i < AUDIO_CHUNK_FRAMES && wn_len < s_wn_buf_samples; i++) {
                s_wn_buf[wn_len++] = mono_tmp[i];
            }
            while (wn_len >= s_wn_chunksize) {
                int widx = (int)s_wn_iface->detect(s_wn_data, s_wn_buf);
                diag_detect_calls++;
                if (widx > diag_max_ret) diag_max_ret = widx;
                int remain = wn_len - s_wn_chunksize;
                if (remain > 0) {
                    memmove(s_wn_buf, s_wn_buf + s_wn_chunksize,
                            (size_t)remain * sizeof(int16_t));
                }
                wn_len = remain;
                if (widx > 0) {
                    /* 幅度门限: 阈值调低后 quiet 噪声也会误触 (实测误触 peak<600,
                     * 真实唤醒词 peak 2200+), 这里要求当前峰值达标才放行。 */
                    if (diag_peak >= WAKE_MIN_PEAK) {
                        ESP_LOGI(TAG, "WAKENET hit idx=%d (peak=%d)", widx, diag_peak);
                        if (s_wake_task_h) {
                            s_wake_idx = widx;
                            xTaskNotifyGive(s_wake_task_h);
                        }
                    } else {
                        ESP_LOGD(TAG, "WAKENET idx=%d ignored (peak=%d < %d)",
                                 widx, diag_peak, WAKE_MIN_PEAK);
                    }
                }
            }
        }

        /* 诊断: 每秒打印电平与 detect 调用数 (调试用, 默认 LOGD 不刷屏) */
        uint32_t now_hb = pdTICKS_TO_MS(xTaskGetTickCount());
        if (now_hb - last_hb >= 1000) {
            ESP_LOGD(TAG, "mic diag: peak=%d L=%d R=%d, detect=%u/s maxret=%d, talk=%d ch=%d state=%d",
                     diag_peak, diag_lpeak, diag_rpeak,
                     (unsigned)diag_detect_calls, diag_max_ret, s_talk, s_channel_open, s_state);
            diag_peak = 0; diag_lpeak = 0; diag_rpeak = 0;
            diag_detect_calls = 0;
            diag_max_ret = 0;
            last_hb = now_hb;
        }

        if (!s_talk || !s_channel_open || s_chat == 0) {
            acc_len = 0;   /* 非说话态: 采集数据丢弃并复位累积器 */
        } else {
            memcpy(mono_acc + acc_len, mono_tmp,
                   AUDIO_CHUNK_FRAMES * sizeof(int16_t));
            acc_len += AUDIO_CHUNK_FRAMES;
            if (acc_len >= OPUS_FRAME_SAMPLES) {
                int n = opus_encode(s_opus_enc, mono_acc, OPUS_FRAME_SAMPLES,
                                    opus_buf, sizeof(opus_buf));
                if (n > 0) {
                    esp_err_t sr = esp_xiaozhi_chat_send_audio_data(s_chat, (const char *)opus_buf, (size_t)n);
                    if (sr == ESP_OK) {
                        send_fails = 0;
                    } else if (++send_fails >= 3) {
                        ESP_LOGW(TAG, "uplink failed x3 (%s), stop talking", esp_err_to_name(sr));
                        s_talk = 0;
                        acc_len = 0;
                        if (s_state == P4_ST_LISTENING) {
                            p4_set_state(P4_ST_IDLE);
                        }
                    }
                } else {
                    ESP_LOGW(TAG, "opus encode error %d", n);
                }
                acc_len = 0;
            }
        }

        uint32_t now = pdTICKS_TO_MS(xTaskGetTickCount());
        if (now - last_hb >= 2000) {
            last_hb = now;
            ESP_LOGD(TAG, "uplink: talk=%d ch=%d state=%d", s_talk, s_channel_open, s_state);
        }
    }
}

/* ============ TTS 播放任务: 槽队列 -> opus 解码 -> 增益 -> 播放 ============ */
static void p4_tts_task(void *arg)
{
    (void)arg;
    static int16_t pcm[1920];     /* 解码输出 (最大 120ms) */
    static int16_t out_stereo[3840];
    p4_tts_item_t item;

    ESP_LOGI(TAG, "p4_tts_task start (core0): opus decode + gain x%.1f", TTS_GAIN_X16 / 16.0f);

    while (1) {
        if (xQueueReceive(s_tts_q, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (!s_tts_mux || xSemaphoreTake(s_tts_mux, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        uint8_t slot = item.slot;
        /* 已被"打断"作废 (gen 变化) 或槽已释放: 丢弃, 不碰 busy */
        if (item.gen != s_tts_gen || slot >= TTS_SLOTS || !s_tts_busy[slot]) {
            xSemaphoreGive(s_tts_mux);
            continue;
        }
        uint32_t len = s_tts_len[slot];
        s_tts_active = (int8_t)slot;   /* 标记使用中: 打断清理时跳过它 */
        xSemaphoreGive(s_tts_mux);

        int n = opus_decode(s_opus_dec, s_tts_slots[slot], (opus_int32)len,
                            pcm, (int)(sizeof(pcm) / sizeof(pcm[0])), 0);
        if (n <= 0) {
            ESP_LOGW(TAG, "tts decode error %d", n);
        } else {
            /* 软件增益 1.5x (定点) + 削峰, 修复回放音量过小 */
            for (int i = 0; i < n; i++) {
                int32_t v = ((int32_t)pcm[i] * TTS_GAIN_X16) >> 4;
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                int16_t g = (int16_t)v;
                out_stereo[i * 2] = g;
                out_stereo[i * 2 + 1] = g;
            }
            int wret = esp_codec_dev_write(s_play_codec, out_stereo, (size_t)n * 4);
            if (wret != ESP_CODEC_DEV_OK) {
                ESP_LOGW(TAG, "tts write failed: %d", wret);
            }
        }
        /* 释放槽 (打断清理跳过 active 槽, 所以只有这里能释放它) */
        if (xSemaphoreTake(s_tts_mux, portMAX_DELAY) == pdTRUE) {
            s_tts_busy[slot] = 0;
            s_tts_active = -1;
            xSemaphoreGive(s_tts_mux);
        }
    }
}

/* chat 组件 TTS 数据回调 (chat 任务上下文): 只做拷贝入槽, 绝不阻塞 */
static void p4_chat_audio_cb(const uint8_t *data, int len, void *ctx)
{
    (void)ctx;
    if (len <= 0 || len > TTS_SLOT_BYTES) {
        s_tts_dropped++;
        return;
    }
    if (!s_tts_mux || xSemaphoreTake(s_tts_mux, pdMS_TO_TICKS(5)) != pdTRUE) {
        s_tts_dropped++;
        return;
    }
    uint32_t gen = s_tts_gen;
    for (int i = 0; i < TTS_SLOTS; i++) {
        if (!s_tts_busy[i]) {
            memcpy(s_tts_slots[i], data, (size_t)len);
            s_tts_len[i] = (uint32_t)len;
            s_tts_busy[i] = 1;
            p4_tts_item_t item = {
                .slot = (uint8_t)i, .len = (uint16_t)len, .gen = gen,
            };
            if (xQueueSend(s_tts_q, &item, 0) != pdTRUE) {
                s_tts_busy[i] = 0;
                s_tts_dropped++;
            }
            xSemaphoreGive(s_tts_mux);
            return;
        }
    }
    xSemaphoreGive(s_tts_mux);
    s_tts_dropped++;   /* 队列满: 丢弃 (TTS 丢包只损失半句, 不会崩溃) */
    if (s_tts_dropped % 50 == 1) {
        ESP_LOGW(TAG, "tts slots full, dropped=%lu", (unsigned long)s_tts_dropped);
    }
}

/* chat 协议事件回调 (chat 任务上下文): 只写无锁桥 */
static void p4_chat_event_cb(esp_xiaozhi_chat_event_t event, void *event_data, void *ctx)
{
    (void)ctx;
    switch (event) {
    case ESP_XIAOZHI_CHAT_EVENT_CHAT_TEXT: {
        esp_xiaozhi_chat_text_data_t *td = (esp_xiaozhi_chat_text_data_t *)event_data;
        if (td && td->text) {
            p4_msg_push(td->role == ESP_XIAOZHI_CHAT_TEXT_ROLE_USER ? 0 : 1, td->text);
        }
        break;
    }
    case ESP_XIAOZHI_CHAT_EVENT_CHAT_EMOJI: {
        uint32_t cp = p4_emotion_name_to_cp((const char *)event_data);
        if (cp) {
            s_emoji_cp = cp;
            s_emoji_over = 1;
        }
        break;
    }
    case ESP_XIAOZHI_CHAT_EVENT_CHAT_TTS_STATE: {
        esp_xiaozhi_chat_tts_state_t *tts = (esp_xiaozhi_chat_tts_state_t *)event_data;
        if (!tts) break;
        if (tts->state == ESP_XIAOZHI_CHAT_TTS_STATE_START) {
            s_talk = 0;   /* 服务器开口了: 立即停止上行, 避免边放边录/回声 */
            p4_set_state(P4_ST_SPEAKING);
        } else if (tts->state == ESP_XIAOZHI_CHAT_TTS_STATE_STOP) {
            p4_set_state(P4_ST_IDLE);
        }
        /* SENTENCE_START: 文本已由 CHAT_TEXT 推送, 不重复处理 */
        break;
    }
    case ESP_XIAOZHI_CHAT_EVENT_CHAT_ERROR: {
        esp_xiaozhi_chat_error_info_t *ei = (esp_xiaozhi_chat_error_info_t *)event_data;
        ESP_LOGW(TAG, "chat error: code=%s source=%s",
                 ei ? esp_err_to_name(ei->code) : "?", ei && ei->source ? ei->source : "?");
        break;
    }
    case ESP_XIAOZHI_CHAT_EVENT_CHAT_SYSTEM_CMD: {
        const char *cmd = (const char *)event_data;
        ESP_LOGI(TAG, "system cmd: %s", cmd ? cmd : "(null)");
        /* 测试期安全: "reboot" 只记日志不执行 */
        break;
    }
    default:
        break;   /* SPEECH_STARTED/STOPPED 为旧事件, TTS_STATE 已覆盖 */
    }
}

/* ============ ESP 事件: 连接/通道状态 ============ */
/* 打开音频通道 (会阻塞等 server hello, 最长 10s): 只能在普通任务里调用,
 * 绝不能在默认事件循环的回调里调用, 否则事件循环被卡住. */
static esp_err_t p4_open_channel_once(void)
{
    if (s_chat == 0 || s_channel_open) return ESP_OK;
    esp_err_t r = esp_xiaozhi_chat_open_audio_channel(s_chat, NULL, NULL, 0);
    if (r == ESP_OK) {
        ESP_LOGI(TAG, "audio channel opened (hello sent)");
    } else {
        ESP_LOGW(TAG, "open audio channel failed: %s", esp_err_to_name(r));
    }
    return r;
}

static void p4_xiaozhi_event_handler(void *arg, esp_event_base_t base,
                                     int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    switch (id) {
    case ESP_XIAOZHI_CHAT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "chat transport connected");
        p4_set_state(P4_ST_CONNECTING);
        /* 只置标志, 由 p4_chat_connect_task 的监督循环真正开通道 */
        s_want_open = 1;
        break;
    case ESP_XIAOZHI_CHAT_EVENT_AUDIO_CHANNEL_OPENED:
        s_channel_open = 1;
        s_want_open = 0;   /* 通道已开, 清掉残留请求 */
        p4_set_state(P4_ST_IDLE);
        break;
    case ESP_XIAOZHI_CHAT_EVENT_AUDIO_CHANNEL_CLOSED:
        s_channel_open = 0;
        s_talk = 0;
        break;
    case ESP_XIAOZHI_CHAT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "chat disconnected");
        s_channel_open = 0;
        s_talk = 0;
        s_want_open = 0;
        p4_set_state(P4_ST_OFFLINE);
        break;
    case ESP_XIAOZHI_CHAT_EVENT_SERVER_GOODBYE:
        ESP_LOGI(TAG, "server goodbye");
        s_channel_open = 0;
        s_talk = 0;
        s_want_open = 0;
        p4_set_state(P4_ST_OFFLINE);
        break;
    default:
        break;
    }
}

static void p4_ip_event_handler(void *arg, esp_event_base_t base,
                                int32_t id, void *data)
{
    (void)arg; (void)base;
    if (id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&e->ip_info.ip));
        s_ip_valid = 1;
        s_wifi_got_ip = 1;
        s_ip_seq++;
        ESP_LOGI(TAG, "WiFi IP acquired: %s", s_ip_str);
        p5_sntp_start();
        /* Phase 5 以太网优先: 若以太网已有 IP, Wi-Fi 让路 (避免双默认路由) */
        if (s_eth_got_ip) {
            ESP_LOGI(TAG, "ETH preferred: disconnecting WiFi");
            wifi_set_auto_reconnect(false);
            esp_wifi_disconnect();
        }
    } else if (id == IP_EVENT_STA_LOST_IP) {
        s_wifi_got_ip = 0;
        if (!s_eth_got_ip) {   /* 没有以太网兜底: 界面清空 IP */
            s_ip_valid = 0;
            s_ip_seq++;
        }
        ESP_LOGW(TAG, "WiFi IP lost");
    }
}

/* ============ 连接任务: 解析服务器配置 -> init -> start (一次性) ============ */
static void p4_read_app_cfg(char *server, size_t server_sz, char *token, size_t token_sz)
{
    if (server && server_sz) server[0] = '\0';
    if (token && token_sz) token[0] = '\0';
    nvs_handle_t nvs;
    if (nvs_open("app_cfg", NVS_READONLY, &nvs) != ESP_OK) return;
    if (server && server_sz) {
        size_t len = server_sz;
        if (nvs_get_str(nvs, "server_url", server, &len) != ESP_OK) server[0] = '\0';
    }
    if (token && token_sz) {
        size_t len = token_sz;
        if (nvs_get_str(nvs, "token", token, &len) != ESP_OK) token[0] = '\0';
    }
    nvs_close(nvs);
}

static void p4_write_websocket_nvs(const char *url, const char *token)
{
    nvs_handle_t nvs;
    if (nvs_open("websocket", NVS_READWRITE, &nvs) != ESP_OK) {
        ESP_LOGE(TAG, "open websocket nvs failed");
        return;
    }
    nvs_set_str(nvs, "url", url);
    if (token && token[0]) {
        nvs_set_str(nvs, "token", token);
    } else {
        nvs_erase_key(nvs, "token");
    }
    nvs_set_i32(nvs, "version", 1);
    nvs_commit(nvs);
    nvs_close(nvs);
    ESP_LOGI(TAG, "websocket config written to NVS (url=%s, token=%s)",
             url, (token && token[0]) ? "set" : "none");
}

static void p4_write_ota_override(const char *url)
{
    nvs_handle_t nvs;
    if (nvs_open("app_cfg", NVS_READWRITE, &nvs) != ESP_OK) {
        ESP_LOGE(TAG, "open app_cfg nvs failed");
        return;
    }
    nvs_set_str(nvs, "ota_url", url);
    nvs_commit(nvs);
    nvs_close(nvs);
    ESP_LOGI(TAG, "OTA url override written: %s", url);
}

static void p4_chat_connect_task(void *arg)
{
    while (1) {
        p4_set_state(P4_ST_CONNECTING);

        char server[192] = {0}, token[96] = {0};
        p4_read_app_cfg(server, sizeof(server), token, sizeof(token));

        bool has_mqtt = false, has_ws = false, skip_info = false;

        if (server[0] != '\0') {
            if (strncmp(server, "ws://", 5) == 0 || strncmp(server, "wss://", 5) == 0) {
                ESP_LOGI(TAG, "server mode: direct WebSocket %s", server);
                p4_write_websocket_nvs(server, token);
                has_ws = true;
                skip_info = true;
            } else if (strncmp(server, "http://", 7) == 0 || strncmp(server, "https://", 8) == 0) {
                ESP_LOGI(TAG, "server mode: OTA endpoint %s", server);
                p4_write_ota_override(server);
            } else {
                ESP_LOGE(TAG, "invalid server URL (need ws:// wss:// http:// https://): %s", server);
                p4_set_state(P4_ST_ERROR);
                vTaskDelay(pdMS_TO_TICKS(10000));
                continue;
            }
        } else {
            ESP_LOGI(TAG, "server mode: default OTA (%s)", CONFIG_XIAOZHI_OTA_URL);
        }

        esp_xiaozhi_chat_info_t info = {0};
        if (!skip_info) {
            esp_err_t r = esp_xiaozhi_chat_get_info(&info);
            if (r != ESP_OK) {
                ESP_LOGE(TAG, "get_info failed: %s (retry 10s)", esp_err_to_name(r));
                p4_set_state(P4_ST_ERROR);
                vTaskDelay(pdMS_TO_TICKS(10000));
                continue;
            }
            has_mqtt = info.has_mqtt_config;
            has_ws = info.has_websocket_config;
            ESP_LOGI(TAG, "get_info ok: mqtt=%d ws=%d serial=%s",
                     has_mqtt, has_ws, info.has_serial_number ? info.serial_number : "?");
        }

        if (!has_mqtt && !has_ws) {
            ESP_LOGE(TAG, "server provided no transport config (retry 10s)");
            if (!skip_info) esp_xiaozhi_chat_free_info(&info);
            p4_set_state(P4_ST_ERROR);
            vTaskDelay(pdMS_TO_TICKS(10000));
            continue;
        }
        if (!skip_info) esp_xiaozhi_chat_free_info(&info);

        esp_mcp_t *mcp = NULL;
        esp_err_t r = esp_mcp_create(&mcp);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "mcp create failed: %s (retry 5s)", esp_err_to_name(r));
            p4_set_state(P4_ST_ERROR);
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }

        esp_xiaozhi_chat_config_t cfg = ESP_XIAOZHI_CHAT_DEFAULT_CONFIG();
        cfg.audio_callback = p4_chat_audio_cb;
        cfg.event_callback = p4_chat_event_cb;
        cfg.mcp_engine = mcp;
        cfg.owns_mcp_engine = true;
        cfg.has_mqtt_config = has_mqtt;
        cfg.has_websocket_config = has_ws;

        esp_xiaozhi_chat_handle_t chat = 0;
        r = esp_xiaozhi_chat_init(&cfg, &chat);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "chat init failed: %s (retry 5s)", esp_err_to_name(r));
            esp_mcp_destroy(mcp);
            p4_set_state(P4_ST_ERROR);
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        mcp = NULL;   /* 所有权已移交 chat (owns_mcp_engine) */

        r = esp_xiaozhi_chat_start(chat);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "chat start failed: %s (retry 5s)", esp_err_to_name(r));
            esp_xiaozhi_chat_deinit(chat);
            p4_set_state(P4_ST_ERROR);
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }

        s_chat = chat;
        ESP_LOGI(TAG, "chat session started (%s), waiting for transport...",
                 has_ws ? "websocket" : "mqtt");

        /* 监督循环 (本任务常驻): 负责打开音频通道.
         * open_audio_channel 内部要阻塞等 server hello (最长 10s), 必须在本任务里做,
         * 不能放进默认事件循环的回调; 失败 5s 后重试, 断线重连后 CONNECTED 会再次置位. */
        while (1) {
            if (s_want_open && !s_channel_open && s_chat != 0) {
                s_want_open = 0;
                if (p4_open_channel_once() != ESP_OK) {
                    vTaskDelay(pdMS_TO_TICKS(5000));
                    if (s_state != P4_ST_OFFLINE) {
                        s_want_open = 1;   /* 仍在线: 重试 */
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    vTaskDelete(NULL);
}

/* ============ UI ============ */
static lv_obj_t *s_emoji_label = NULL;
static lv_obj_t *s_status_label = NULL;
static lv_obj_t *s_info_label = NULL;
static lv_obj_t *s_talk_btn = NULL;
static lv_obj_t *s_chat_container = NULL;
static lv_obj_t *s_bubbles[P4_MSG_MAX];
static int s_bubble_count = 0;

static uint32_t s_shown_state = 0xFF;
static uint32_t s_shown_cp = 0;
static uint32_t s_shown_ip_seq = 0;
static uint32_t s_last_info_refresh = 0;

static const char *const s_state_txt[] = {
    [P4_ST_OFFLINE]    = "服务器未连接",
    [P4_ST_CONNECTING] = "正在连接服务器...",
    [P4_ST_IDLE]       = "点击按钮开始对话",
    [P4_ST_LISTENING]  = "聆听中...",
    [P4_ST_THINKING]   = "思考中...",
    [P4_ST_SPEAKING]   = "小智正在说话",
    [P4_ST_ERROR]      = "连接出错",
};

static void p4_add_bubble(uint8_t role, const char *text)
{
    if (!s_chat_container) return;

    /* 气泡上限: 超出删最旧 */
    if (s_bubble_count >= P4_MSG_MAX) {
        lv_obj_del(s_bubbles[0]);
        memmove(&s_bubbles[0], &s_bubbles[1], (P4_MSG_MAX - 1) * sizeof(lv_obj_t *));
        s_bubble_count--;
    }

    lv_obj_t *b = lv_label_create(s_chat_container);
    char buf[P4_MSG_TEXT_MAX + 8];
    snprintf(buf, sizeof(buf), "%s%s", role ? "小智: " : "我: ", text);
    lv_label_set_text(b, buf);
    lv_obj_set_width(b, 510);
    lv_label_set_long_mode(b, LV_LABEL_LONG_WRAP);
    lv_obj_set_size(b, 510, LV_SIZE_CONTENT);
    lv_obj_set_style_text_font(b, &font_puhui_16_4, 0);
    lv_obj_set_style_pad_all(b, 10, 0);
    lv_obj_set_style_radius(b, 10, 0);
    if (role) {
        lv_obj_set_style_bg_color(b, lv_color_hex(0x243447), 0);
        lv_obj_set_style_text_color(b, lv_color_hex(0xE2E8F0), 0);
    } else {
        lv_obj_set_style_bg_color(b, lv_color_hex(0x2E5A8F), 0);
        lv_obj_set_style_text_color(b, lv_color_white(), 0);
    }
    lv_obj_set_style_border_width(b, 0, 0);

    s_bubbles[s_bubble_count++] = b;
    lv_obj_scroll_to_view(b, LV_ANIM_OFF);
}

/* LVGL timer (100ms): 轮询无锁桥渲染 UI; 音频/事件任务绝不调 LVGL */
static void p4_ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;

    /* 1) 消息环 -> 气泡 */
    uint32_t pushed = s_msg_pushed;
    if (s_msg_consumed < pushed) {
        if (pushed - s_msg_consumed > P4_MSG_MAX) {
            /* 落后太多: 跳至最新, 提示丢失 */
            s_msg_consumed = pushed;
            p4_add_bubble(1, "……(部分消息已省略)");
        }
        while (s_msg_consumed < pushed) {
            uint32_t idx = s_msg_consumed % P4_MSG_MAX;
            uint8_t role = s_msgs[idx].role;
            char text[P4_MSG_TEXT_MAX];
            memcpy(text, s_msgs[idx].text, sizeof(text));
            s_msg_consumed++;
            p4_add_bubble(role, text);
        }
    }

    /* 2) emoji (情绪覆盖优先, 否则状态默认) */
    uint8_t over = s_emoji_over;
    uint32_t cp = over ? s_emoji_cp : p4_state_emoji((p4_state_t)s_state);
    if (cp && cp != s_shown_cp && s_emoji_label) {
        char utf8[8];
        p4_cp_to_utf8(cp, utf8);
        lv_label_set_text(s_emoji_label, utf8);
        s_shown_cp = cp;
    }

    /* 3) 状态文字 + 按钮文字 */
    if ((uint32_t)s_state != s_shown_state) {
        s_shown_state = (uint32_t)s_state;
        if (s_status_label) {
            lv_label_set_text(s_status_label, s_state_txt[s_shown_state]);
        }
        if (s_talk_btn) {
            const char *btn_txt =
                s_shown_state == P4_ST_LISTENING ? "停止说话" :
                s_shown_state == P4_ST_SPEAKING ? "打断" :
                s_shown_state == P4_ST_THINKING ? "请稍候..." : "开始说话";
            lv_obj_t *lbl = lv_obj_get_child(s_talk_btn, 0);
            if (lbl) lv_label_set_text(lbl, btn_txt);
        }
    }

    /* 4) 顶栏信息: 状态 + IP + 服务器 (IP 变化或每 1s 刷新) */
    uint32_t now = pdTICKS_TO_MS(xTaskGetTickCount());
    if (s_info_label && (now - s_last_info_refresh >= 1000 || s_ip_seq != s_shown_ip_seq)) {
        s_last_info_refresh = now;
        s_shown_ip_seq = s_ip_seq;
        char buf[160];
        snprintf(buf, sizeof(buf), "%s | IP %s | %s",
                 s_state_txt[s_state], s_ip_valid ? s_ip_str : "----", s_server_desc);
        lv_label_set_text(s_info_label, buf);
    }

    /* 5) 聆听超时自动停止 */
    if (s_state == P4_ST_LISTENING && s_chat) {
        uint32_t elapsed = now - pdTICKS_TO_MS(s_listen_start);
        if (elapsed > LISTEN_TIMEOUT_MS) {
            ESP_LOGW(TAG, "listening timeout (%lus), auto stop", (unsigned long)(LISTEN_TIMEOUT_MS / 1000));
            esp_xiaozhi_chat_send_stop_listening(s_chat);
            s_talk = 0;
            p4_set_state(P4_ST_THINKING);
        }
    }
}

/* 说话按钮点击 (LVGL 任务上下文): tap-to-talk */
static void p4_talk_btn_cb(lv_event_t *e)
{
    (void)e;
    if (s_chat == 0) {
        ESP_LOGW(TAG, "talk pressed but chat not ready (state=%d)", s_state);
        return;
    }
    switch (s_state) {
    case P4_ST_IDLE:
        if (!s_channel_open) {
            ESP_LOGW(TAG, "talk pressed but audio channel not open");
            return;
        }
        {
            /* 手动按钮只发 start_listening (小智标准手动流程).
             * 不再发唤醒词: 唤醒词会触发服务器回一句 greeting TTS("您请说,我正听着"),
             * 该 TTS 一来 s_talk 被置 0, 播完回 IDLE, 而服务器 STT 会话仍开着等用户说话,
             * 导致用户说话时板子已停发麦克风音频 -> "不聆听". 只发 start_listening 可避免. */
            esp_err_t r2 = esp_xiaozhi_chat_send_start_listening(
                                s_chat, ESP_XIAOZHI_CHAT_LISTENING_MODE_MANUAL);
            if (r2 != ESP_OK) {
                ESP_LOGW(TAG, "start talk failed: listen=%s", esp_err_to_name(r2));
                return;   /* 保持 IDLE, 等下次点击 */
            }
        }
        s_talk = 1;
        s_listen_start = xTaskGetTickCount();
        p4_set_state(P4_ST_LISTENING);
        ESP_LOGI(TAG, "talk start (manual listening)");
        break;
    case P4_ST_LISTENING:
        esp_xiaozhi_chat_send_stop_listening(s_chat);
        s_talk = 0;
        p4_set_state(P4_ST_THINKING);
        ESP_LOGI(TAG, "talk stop -> thinking");
        break;
    case P4_ST_SPEAKING:
        esp_xiaozhi_chat_send_abort_speaking(s_chat,
            ESP_XIAOZHI_CHAT_ABORT_SPEAKING_REASON_STOP_LISTENING);
        /* 丢掉本地还没播的 TTS 包, 让"打断"立即生效 (最多只留当前正在写的一帧) */
        xQueueReset(s_tts_q);
        if (s_tts_mux && xSemaphoreTake(s_tts_mux, portMAX_DELAY) == pdTRUE) {
            s_tts_gen++;   /* 作废在途/排队项 (gen 不匹配会被 tts 任务丢弃) */
            for (int i = 0; i < TTS_SLOTS; i++) {
                if (i != s_tts_active) s_tts_busy[i] = 0;   /* 保留正在解码的槽 */
            }
            xSemaphoreGive(s_tts_mux);
        }
        ESP_LOGI(TAG, "abort speaking requested (+local tts flush)");
        break;
    default:
        break;   /* CONNECTING/THINKING/OFFLINE/ERROR: 忽略 */
    }
}

static void create_chat_ui(void)
{
    s_emoji_font = font_emoji_64_init();
    if (!s_emoji_font) {
        ESP_LOGE(TAG, "emoji font init failed");
    }

    esp_lv_adapter_lock(-1);
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101828), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    /* ---- 顶栏 ---- */
    lv_obj_t *top_bar = lv_obj_create(scr);
    lv_obj_set_size(top_bar, 1024, 52);
    lv_obj_set_pos(top_bar, 0, 0);
    lv_obj_set_style_bg_color(top_bar, lv_color_hex(0x0B1220), 0);
    lv_obj_set_style_border_width(top_bar, 0, 0);
    lv_obj_set_style_radius(top_bar, 0, 0);
    lv_obj_set_clickable(top_bar, false);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "小智 AI 对话");
    lv_obj_set_style_text_font(title, &font_puhui_20_4, 0);
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 20, 12);

    s_info_label = lv_label_create(scr);
    lv_label_set_text(s_info_label, "connecting...");
    lv_obj_set_style_text_font(s_info_label, &font_puhui_16_4, 0);
    lv_obj_set_style_text_color(s_info_label, lv_color_hex(0x9FB3C8), 0);
    lv_obj_align(s_info_label, LV_ALIGN_TOP_RIGHT, -20, 16);

    /* ---- 左侧: emoji 状态区 ---- */
    lv_obj_t *circle = lv_obj_create(scr);
    lv_obj_set_size(circle, 230, 230);
    lv_obj_set_pos(circle, 100, 90);
    lv_obj_set_style_radius(circle, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(circle, lv_color_hex(0x1D2B4F), 0);
    lv_obj_set_style_border_width(circle, 2, 0);
    lv_obj_set_style_border_color(circle, lv_color_hex(0x3B5998), 0);
    lv_obj_set_clickable(circle, false);

    s_emoji_label = lv_label_create(scr);
    if (s_emoji_font) {
        lv_obj_set_style_text_font(s_emoji_label, s_emoji_font, 0);
    }
    char utf8[8];
    p4_cp_to_utf8(p4_state_emoji(P4_ST_OFFLINE), utf8);
    lv_label_set_text(s_emoji_label, utf8);
    lv_obj_set_style_text_color(s_emoji_label, lv_color_white(), 0);
    lv_obj_align_to(s_emoji_label, circle, LV_ALIGN_CENTER, 0, 0);

    s_status_label = lv_label_create(scr);
    lv_label_set_text(s_status_label, "正在初始化...");
    lv_obj_set_style_text_font(s_status_label, &font_puhui_20_4, 0);
    lv_obj_set_style_text_color(s_status_label, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_width(s_status_label, 380);
    lv_label_set_long_mode(s_status_label, LV_LABEL_LONG_WRAP);
    lv_obj_align_to(s_status_label, circle, LV_ALIGN_OUT_BOTTOM_MID, 0, 16);

    s_talk_btn = lv_button_create(scr);
    lv_obj_set_size(s_talk_btn, 260, 64);
    lv_obj_set_pos(s_talk_btn, 85, 430);
    lv_obj_set_style_bg_color(s_talk_btn, lv_color_hex(0x3B82F6), 0);
    lv_obj_set_style_radius(s_talk_btn, 32, 0);
    lv_obj_set_style_border_width(s_talk_btn, 0, 0);
    lv_obj_add_event_cb(s_talk_btn, p4_talk_btn_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *btn_lbl = lv_label_create(s_talk_btn);
    lv_label_set_text(btn_lbl, "开始说话");
    lv_obj_set_style_text_font(btn_lbl, &font_puhui_20_4, 0);
    lv_obj_set_style_text_color(btn_lbl, lv_color_white(), 0);
    lv_obj_center(btn_lbl);

    /* ---- 右侧: 对话记录 ---- */
    s_chat_container = lv_obj_create(scr);
    lv_obj_set_size(s_chat_container, 562, 516);
    lv_obj_set_pos(s_chat_container, 446, 68);
    lv_obj_set_style_bg_color(s_chat_container, lv_color_hex(0x16233B), 0);
    lv_obj_set_style_border_color(s_chat_container, lv_color_hex(0x2A3B5C), 0);
    lv_obj_set_style_border_width(s_chat_container, 1, 0);
    lv_obj_set_style_radius(s_chat_container, 12, 0);
    lv_obj_set_style_pad_all(s_chat_container, 12, 0);
    lv_obj_set_flex_flow(s_chat_container, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_chat_container, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    lv_obj_set_style_pad_row(s_chat_container, 8, 0);

    /* 欢迎语气泡 */
    p4_add_bubble(1, "你好！我是小智，点击左下方按钮开始说话。");

    lv_timer_create(p4_ui_timer_cb, 100, NULL);
    esp_lv_adapter_unlock();

    ESP_LOGI(TAG, "chat UI ready");
}

/* PSRAM 任务栈创建: 内部 RAM 紧张, 大栈任务把栈放 PSRAM
 * (CONFIG_SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY=y) */
static BaseType_t p5_task_create_psram(TaskFunction_t fn, const char *name, uint32_t stack,
                                       void *arg, UBaseType_t prio,
                                       TaskHandle_t *out, BaseType_t core)
{
    return xTaskCreatePinnedToCoreWithCaps(fn, name, stack, arg, prio, out, core,
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

/* ============ 音频初始化 (codec + opus + 任务) ============ */
static esp_err_t audio_init(void)
{
    esp_codec_dev_sample_info_t fs = {
        .sample_rate = AUDIO_SAMPLE_RATE,
        .bits_per_sample = AUDIO_BITS,
        .channel = AUDIO_CHANNELS,
        .channel_mask = BIT(0) | BIT(1),
        .mclk_multiple = 0,
    };

    /* 1) 播放设备 (ES8389 DAC -> NS4150 PA GPIO42 -> J3) */
    esp_err_t ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_AUDIO_DAC);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "audio_dac init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    dev_audio_codec_handles_t *dac_h = NULL;
    ret = esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_AUDIO_DAC, (void **)&dac_h);
    if (ret != ESP_OK || !dac_h || !dac_h->codec_dev) {
        ESP_LOGE(TAG, "get audio_dac handle failed");
        return ESP_FAIL;
    }
    s_play_codec = dac_h->codec_dev;
    ret = esp_codec_dev_open(s_play_codec, &fs);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "play codec open failed: %d", ret);
        return ESP_FAIL;
    }
    /* 音量修复: 输出拉满 100 */
    esp_codec_dev_set_out_vol(s_play_codec, AUDIO_VOLUME);
    int vol = -1;
    esp_codec_dev_get_out_vol(s_play_codec, &vol);
    ESP_LOGI(TAG, "ES8389 DAC open OK, vol=%d (fixed: 70->100)", vol);

    /* 2) 录音设备 (MSM381 mic -> ES8389 ADC) */
    ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_AUDIO_ADC);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "audio_adc init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    dev_audio_codec_handles_t *adc_h = NULL;
    ret = esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_AUDIO_ADC, (void **)&adc_h);
    if (ret != ESP_OK || !adc_h || !adc_h->codec_dev) {
        ESP_LOGE(TAG, "get audio_adc handle failed");
        return ESP_FAIL;
    }
    s_rec_codec = adc_h->codec_dev;
    ret = esp_codec_dev_open(s_rec_codec, &fs);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "record codec open failed: %d", ret);
        return ESP_FAIL;
    }
    /* 增益必须在 open 之后设置; 音量修复: 24 -> 30 dB */
    ret = esp_codec_dev_set_in_gain(s_rec_codec, AUDIO_REC_GAIN);
    float gain = -1.0f;
    esp_codec_dev_get_in_gain(s_rec_codec, &gain);
    ESP_LOGI(TAG, "ES8389 ADC open OK, in_gain=%.1f dB (fixed: 24->30, set=%s)",
             gain, esp_err_to_name(ret));

    /* 3) opus 编码器 (上行: 16kHz 单声道 VOIP 32kbps) */
    int oerr = 0;
    s_opus_enc = opus_encoder_create(AUDIO_SAMPLE_RATE, 1, OPUS_APPLICATION_VOIP, &oerr);
    if (!s_opus_enc) {
        ESP_LOGE(TAG, "opus encoder create failed: %d", oerr);
        return ESP_FAIL;
    }
    opus_encoder_ctl(s_opus_enc, OPUS_SET_BITRATE(OPUS_BITRATE_BPS));

    /* 4) opus 解码器 (下行 TTS) */
    oerr = 0;
    s_opus_dec = opus_decoder_create(AUDIO_SAMPLE_RATE, 1, &oerr);
    if (!s_opus_dec) {
        ESP_LOGE(TAG, "opus decoder create failed: %d", oerr);
        return ESP_FAIL;
    }

    /* 5) TTS 槽队列 + 互斥锁 + 两个音频任务 */
    s_tts_slots = heap_caps_malloc((size_t)TTS_SLOTS * TTS_SLOT_BYTES, MALLOC_CAP_SPIRAM);
    if (!s_tts_slots) {
        ESP_LOGE(TAG, "tts slots (PSRAM) alloc failed");
        return ESP_ERR_NO_MEM;
    }
    s_tts_q = xQueueCreate(TTS_SLOTS, sizeof(p4_tts_item_t));
    if (!s_tts_q) {
        ESP_LOGE(TAG, "tts queue create failed");
        return ESP_ERR_NO_MEM;
    }
    s_tts_mux = xSemaphoreCreateMutex();
    if (!s_tts_mux) {
        ESP_LOGE(TAG, "tts mux create failed");
        return ESP_ERR_NO_MEM;
    }
    /* 32KB: 这条任务跑 opus_encode -> silk_Encode -> silk_NSQ_del_dec_c ->
     * silk_noise_shape_quantizer_del_dec (SILK 编码器内部有数 KB 的 VLA 局部数组),
     * 再加上 发送 WS 帧 的调用链。实测 16KB 触发 stack overflow 检测复位,
     * 24KB 仍会在 opus 编码峰值处越界写坏堆上相邻的 lvgl display node
     * (表现为 display_manager_flush_cb_v9 读 node->bridge 野值崩溃),
     * 用硬件 watchpoint 定位后提到 32KB (实测峰值 ~27KB, 余量 ~5KB)。
     * p4_tts 解码链峰值 ~7KB, 给 10KB 留余量。 */
    if (p5_task_create_psram(p4_audio_task, "p4_audio", 32768, NULL, 6, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "p4_audio_task create failed");
        return ESP_ERR_NO_MEM;
    }
    if (p5_task_create_psram(p4_tts_task, "p4_tts", 10240, NULL, 5, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "p4_tts_task create failed");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* ============ LVGL adapter (沿用 Phase 3) ============ */
static esp_err_t lvgl_adapter_init(void)
{
    esp_lv_adapter_config_t cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    cfg.task_priority = 4;
    cfg.task_stack_size = 6 * 1024;
    cfg.task_core_id = 1;
    cfg.tick_period_ms = 5;
    cfg.task_max_delay_ms = 500;
    cfg.stack_in_psram = true;   /* 6KB LVGL 任务栈放 PSRAM (SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY=y), 省内部 RAM */
    return esp_lv_adapter_init(&cfg);
}

/* 诊断: 打印内部 RAM / PSRAM 余量 */
static void p5_log_heap(const char *stage)
{
    ESP_LOGI(TAG, "heap[%s]: int free=%u largest=%u, psram free=%u",
             stage,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

#if CONFIG_ESP_BOARD_DEV_DISPLAY_LCD_SUB_RGB_SUPPORT
static esp_lv_adapter_tear_avoid_mode_t lcd_tear_mode(uint8_t num_fbs)
{
    if (num_fbs >= 3) return ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL;
    if (num_fbs == 2) return ESP_LV_ADAPTER_TEAR_AVOID_MODE_DOUBLE_PARTIAL;
    return ESP_LV_ADAPTER_TEAR_AVOID_MODE_NONE;
}
#endif

/* 读取服务器地址用于状态栏展示 */
static void p4_read_server_desc(void)
{
    char server[sizeof(s_server_desc)] = {0};
    p4_read_app_cfg(server, sizeof(server), NULL, 0);
    if (server[0]) {
        snprintf(s_server_desc, sizeof(s_server_desc), "%s", server);
    } else {
        snprintf(s_server_desc, sizeof(s_server_desc), "默认OTA");
    }
}

/* =====================================================================
 * Phase 5 模块: RX8025 RTC / SNTP / 以太网 / 离线唤醒词
 * ===================================================================== */

/* ---- RX8025 RTC ------------------------------------------------------
 * 复用板级 i2c_master 总线 (与 ES8389 同总线, 地址 0x32 不冲突)。
 * 时间统一按 UTC 存取: 上电读 RTC -> settimeofday; SNTP 同步后 -> 回写 RTC。
 * RTC 不可用时所有函数静默降级, 不影响主流程。 */
static esp_err_t p5_rtc_init(void)
{
    i2c_master_bus_handle_t bus = NULL;
    esp_err_t r = esp_board_manager_get_periph_handle(
                     ESP_BOARD_PERIPH_NAME_I2C_MASTER, (void **)&bus);
    if (r != ESP_OK || !bus) {
        ESP_LOGW(TAG, "i2c_master periph not found (%s), RTC disabled",
                 esp_err_to_name(r));
        return r;
    }
    rx8025_config_t cfg = {
        .bus_handle = bus,
        .device_address = 0x32,
        .scl_speed_hz = RX8025_DEFAULT_SCL_SPEED_HZ,   /* 400kHz (本板实测可用) */
        .timeout_ms = RX8025_DEFAULT_TIMEOUT_MS,
        .model = RX8025_MODEL_RX8025,
    };
    r = rx8025_new(&cfg, &s_rtc);
    if (r != ESP_OK || !s_rtc) {
        ESP_LOGW(TAG, "rx8025_new failed: %s, RTC disabled", esp_err_to_name(r));
        s_rtc = NULL;
        return r;
    }

    rx8025_status_t st = {0};
    if (rx8025_read_status(s_rtc, &st) == ESP_OK &&
        (st.voltage_drop || st.oscillator_stopped)) {
        ESP_LOGW(TAG, "RX8025 power lost (vdrop=%d osc_stop=%d), RTC invalid",
                 st.voltage_drop, st.oscillator_stopped);
        return ESP_OK;
    }
    rx8025_datetime_t dt = {0};
    if (rx8025_read_time(s_rtc, &dt) != ESP_OK || dt.year < 2024) {
        ESP_LOGW(TAG, "RX8025 time invalid, keep system default");
        return ESP_OK;
    }
    struct tm tm_utc = {
        .tm_year = (int)(dt.year - 1900),
        .tm_mon = (int)(dt.month - 1),
        .tm_mday = (int)dt.day,
        .tm_hour = (int)dt.hour,
        .tm_min = (int)dt.minute,
        .tm_sec = (int)dt.second,
        .tm_wday = (int)(dt.weekday % 7),   /* RX8025: 0=周日..6=周六, 与 tm_wday 一致 */
    };
    struct timeval tv = { .tv_sec = timegm(&tm_utc), .tv_usec = 0 };
    settimeofday(&tv, NULL);
    ESP_LOGI(TAG, "RTC -> system time: %04d-%02d-%02d %02d:%02d:%02d UTC",
             dt.year, dt.month, dt.day, dt.hour, dt.minute, dt.second);
    return ESP_OK;
}

/* 把当前系统时间 (UTC) 回写 RTC —— SNTP 同步成功后调用 */
static void p5_rtc_write_from_system(void)
{
    if (!s_rtc) return;
    time_t now = time(NULL);
    struct tm tm_utc;
    gmtime_r(&now, &tm_utc);
    rx8025_datetime_t dt = {
        .year = (uint16_t)(tm_utc.tm_year + 1900),
        .month = (uint8_t)(tm_utc.tm_mon + 1),
        .day = (uint8_t)(tm_utc.tm_mday),
        .weekday = (uint8_t)tm_utc.tm_wday,
        .hour = (uint8_t)tm_utc.tm_hour,
        .minute = (uint8_t)tm_utc.tm_min,
        .second = (uint8_t)tm_utc.tm_sec,
    };
    esp_err_t r = rx8025_set_time(s_rtc, &dt);
    ESP_LOGI(TAG, "RTC writeback (%s): %04d-%02d-%02d %02d:%02d:%02d UTC",
             esp_err_to_name(r), dt.year, dt.month, dt.day,
             dt.hour, dt.minute, dt.second);
}

/* ---- SNTP ---- */
static void p5_sntp_sync_cb(struct timeval *tv)
{
    ESP_LOGI(TAG, "SNTP synced: %ld", (long)tv->tv_sec);
    p5_rtc_write_from_system();
}

static void p5_sntp_start(void)
{
    static bool s_sntp_started = false;
    if (s_sntp_started) return;
    esp_sntp_config_t cfg = {
        .smooth_sync = false,
        .server_from_dhcp = false,
        .wait_for_sync = false,
        .start = true,
        .sync_cb = p5_sntp_sync_cb,
        .renew_servers_after_new_IP = false,
        .ip_event_to_renew = IP_EVENT_STA_GOT_IP,
        .index_of_first_server = 0,
        .num_of_servers = 2,
        .servers = { "ntp.aliyun.com", "cn.ntp.org.cn" },
    };
    esp_err_t r = esp_netif_sntp_init(&cfg);
    ESP_LOGI(TAG, "sntp init: %s", esp_err_to_name(r));
    /* 只有成功 (或已初始化) 才置位; 瞬时失败时下一个 IP 事件可重试 */
    if (r == ESP_OK || r == ESP_ERR_INVALID_STATE) {
        s_sntp_started = true;
    }
}

/* ---- 以太网 (IP101/RMII) ---------------------------------------------
 * ethernet_init_all() 按 sdkconfig.defaults 的 CONFIG_ETHERNET_RMII_* 引脚
 * 初始化 MAC+PHY; 此处创建 netif (DHCP) 并实现 "以太网优先, Wi-Fi 回退":
 *   - ETH 拿到 IP  -> 若 Wi-Fi 在线则断开并禁止自动重连
 *   - ETH 掉线丢IP -> 恢复 Wi-Fi 自动重连 (Wi-Fi 未初始化过则提示配网) */
static void p5_eth_event_handler(void *arg, esp_event_base_t base,
                                 int32_t id, void *data)
{
    (void)arg;
    if (base == ETH_EVENT) {
        if (id == ETHERNET_EVENT_CONNECTED) {
            ESP_LOGI(TAG, "ETH link up");
        } else if (id == ETHERNET_EVENT_DISCONNECTED) {
            ESP_LOGI(TAG, "ETH link down");
        }
        return;
    }
    if (base != IP_EVENT) return;
    if (id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        s_eth_got_ip = 1;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&e->ip_info.ip));
        s_ip_valid = 1;
        s_ip_seq++;
        ESP_LOGI(TAG, "ETH IP acquired: %s", s_ip_str);
        p5_sntp_start();
        if (s_wifi_got_ip) {   /* Wi-Fi 已在线 -> 让路 (避免双默认路由) */
            ESP_LOGI(TAG, "ETH preferred: disconnecting WiFi");
            wifi_set_auto_reconnect(false);
            esp_wifi_disconnect();
        }
    } else if (id == IP_EVENT_ETH_LOST_IP) {
        s_eth_got_ip = 0;
        if (!s_wifi_got_ip) {   /* 没有 Wi-Fi 兜底: 界面清空 IP */
            s_ip_valid = 0;
            s_ip_seq++;
        }
        ESP_LOGW(TAG, "ETH IP lost - falling back to WiFi");
        wifi_fallback_on_eth_lost();
    }
}

static esp_err_t p5_eth_init(void)
{
    esp_eth_handle_t *eth_handles = NULL;
    uint8_t eth_cnt = 0;
    esp_err_t r = ethernet_init_all(&eth_handles, &eth_cnt);
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "ethernet_init_all failed: %s (WiFi only)",
                 esp_err_to_name(r));
        return r;
    }
    if (!eth_handles || eth_cnt == 0) {
        ESP_LOGW(TAG, "no ethernet device found (WiFi only)");
        return ESP_ERR_NOT_FOUND;
    }
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_eth_netif = esp_netif_new(&netif_cfg);
    if (!s_eth_netif) {
        ESP_LOGE(TAG, "eth netif create failed");
        return ESP_ERR_NO_MEM;
    }
    esp_netif_attach(s_eth_netif, esp_eth_new_netif_glue(eth_handles[0]));
    esp_event_handler_instance_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                        &p5_eth_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_ETH_GOT_IP,
                                        &p5_eth_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_ETH_LOST_IP,
                                        &p5_eth_event_handler, NULL, NULL);
    r = esp_eth_start(eth_handles[0]);
    ESP_LOGI(TAG, "ETH init: %s (DHCP auto)", esp_err_to_name(r));
    return r;
}

/* ---- 离线唤醒词 (WakeNet9 "你好小智") --------------------------------
 * 模型镜像由 esp-sr 组件按 CONFIG_SR_WN_WN9_NIHAOXIAOZHI_TTS 自动打包到
 * build/srmodels/srmodels.bin 并烧入 model 分区; 运行时 esp_srmodel_init
 * 从分区 mmap 读取 (不占 RAM)。AFE 只保留 WakeNet (SE/NS/VAD/AGC/AEC 全关),
 * 内存优先 PSRAM。上行音频仍用原始下混流 (不经 AFE 输出), 行为与 Phase 4 一致。 */
static void p5_on_wake_word(int word_index)
{
    if (!s_channel_open || s_chat == 0) {
        ESP_LOGI(TAG, "wake word #%d detected, but chat channel not ready - ignored",
                 word_index);
        return;
    }
    if (s_state == P4_ST_LISTENING) {
        return;   /* 已在聆听, 忽略重复唤醒 */
    }
    if (s_state != P4_ST_IDLE) {
        ESP_LOGI(TAG, "wake word #%d ignored (state=%d)", word_index, s_state);
        return;
    }
    /* 与手动按钮同路径: 只发 start_listening, 不发唤醒词 (避免服务器
     * greeting TTS 把 s_talk 置 0 打断聆听 —— Phase 4 修复同样适用) */
    esp_err_t r = esp_xiaozhi_chat_send_start_listening(
                       s_chat, ESP_XIAOZHI_CHAT_LISTENING_MODE_MANUAL);
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "wake -> start_listening failed: %s", esp_err_to_name(r));
        return;
    }
    s_talk = 1;
    s_listen_start = xTaskGetTickCount();
    p4_set_state(P4_ST_LISTENING);
    ESP_LOGI(TAG, "wake word #%d -> listening", word_index);
}

static void p5_wake_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "p5_wake_task start: WakeNet9 offline wake word (standalone API)");
    while (1) {
        /* 音频任务 detect() 命中后通知 (索引 1-based); 不轮询不占 CPU */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        p5_on_wake_word(s_wake_idx);
    }
}

static esp_err_t p5_wakeword_init(void)
{
    srmodel_list_t *models = esp_srmodel_init("model");
    if (!models) {
        ESP_LOGW(TAG, "srmodel partition empty/unreadable - wake word disabled");
        return ESP_ERR_NOT_FOUND;
    }
    s_wn_models = models;
    ESP_LOGI(TAG, "srmodel loaded: %d model(s)", models->num);
    const char *wn_name = NULL;
    for (int i = 0; i < models->num; i++) {
        const char *nm = models->model_name[i];
        ESP_LOGI(TAG, "  model[%d]: %s", i, nm ? nm : "?");
        if (!wn_name && nm && strncmp(nm, ESP_WN_PREFIX, strlen(ESP_WN_PREFIX)) == 0) {
            wn_name = nm;
        }
    }
    p5_log_heap("after-srmodel");
    if (!wn_name) {
        ESP_LOGW(TAG, "no wake word model in srmodel partition - wake word disabled");
        return ESP_ERR_NOT_FOUND;
    }

    s_wn_iface = esp_wn_handle_from_name(wn_name);
    if (!s_wn_iface) {
        ESP_LOGE(TAG, "esp_wn_handle_from_name(%s) failed", wn_name);
        return ESP_FAIL;
    }
    p5_log_heap("pre-wn-create");
    s_wn_data = s_wn_iface->create(wn_name, DET_MODE_90);
    if (!s_wn_data) {
        ESP_LOGE(TAG, "WakeNet create(%s) failed", wn_name);
        return ESP_ERR_NO_MEM;
    }
    p5_log_heap("post-wn-create");
    s_wn_chunksize = s_wn_iface->get_samp_chunksize(s_wn_data);
    int ch = s_wn_iface->get_channel_num ? s_wn_iface->get_channel_num(s_wn_data) : 1;
    int rate = s_wn_iface->get_samp_rate ? s_wn_iface->get_samp_rate(s_wn_data) : 0;
    ESP_LOGI(TAG, "WakeNet: model=%s chunksize=%d ch=%d rate=%d",
             wn_name, s_wn_chunksize, ch, rate);
    /* 灵敏度: 独立 WakeNet 不经 AFE 自动增益归一化, 默认阈值 (~0.63) 对原始
     * 输入偏保守, 调低以提高唤醒命中率 (误触略升, 稳定后可上调)。 */
    if (s_wn_iface->set_det_threshold) {
        int wn_num = s_wn_iface->get_word_num ? s_wn_iface->get_word_num(s_wn_data) : 1;
        for (int w = 1; w <= (wn_num > 0 ? wn_num : 1); w++) {
            int ok = s_wn_iface->set_det_threshold(s_wn_data, 0.45f, w);
            float th = s_wn_iface->get_det_threshold
                           ? s_wn_iface->get_det_threshold(s_wn_data, w) : 0.0f;
            ESP_LOGI(TAG, "WakeNet word#%d threshold -> %.3f (set=%d)", w, th, ok);
        }
    }
    if (s_wn_chunksize <= 0) {
        ESP_LOGE(TAG, "invalid WakeNet chunksize %d", s_wn_chunksize);
        return ESP_FAIL;
    }
    /* 累积缓冲: 一帧 + 一块余量, 走 PSRAM (任务侧 memmove 用) */
    s_wn_buf_samples = s_wn_chunksize + AUDIO_CHUNK_FRAMES;
    s_wn_buf = heap_caps_malloc((size_t)s_wn_buf_samples * sizeof(int16_t),
                                MALLOC_CAP_SPIRAM);
    if (!s_wn_buf) {
        ESP_LOGE(TAG, "WakeNet staging buffer alloc failed");
        return ESP_ERR_NO_MEM;
    }
    /* 8KB 栈在 PSRAM: 唤醒时 p5_on_wake_word -> cJSON + WS 发送, 4KB 偏紧 */
    if (p5_task_create_psram(p5_wake_task, "p5_wake", 8192, NULL, 4,
                             &s_wake_task_h, 0) != pdPASS) {
        ESP_LOGE(TAG, "p5_wake_task create failed");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "wake word ready: detect=%d samples/frame (%.0f ms)",
             s_wn_chunksize, s_wn_chunksize * 1000.0f / AUDIO_SAMPLE_RATE);
    return ESP_OK;
}

/* ---- TF 卡 (SDMMC) ----------------------------------------------------
 * 板级设备 "fs_sdcard" (SDMMC slot0 / 4-bit / 挂载点 /sdcard, 引脚见
 * gen_board_metadata.yaml: clk=24 cmd=25 d0..d3=20..23)。
 * 放后台任务: 无卡时 SDMMC 探测会耗时数秒, 不阻塞开机链路。
 * 挂载成功后写一个 marker 文件做读写冒烟测试。 */
/* ================= Phase 5: USB MSC (TF 卡 -> PC U盘) =================
 * 把已挂载的 TF 卡作为 USB 大容量存储设备暴露给 PC (高速 Type-C 口,
 * 与烧录用的 Serial/JTAG 口物理分离)。usb_msc_device_start() 内部会:
 * 引用计数式获取 fs_sdcard 设备 -> 卸载本地 VFS (/sdcard 交还给 PC) ->
 * 安装 tinyusb MSC 驱动; PC 拔出后自动重新挂载本地 VFS。
 * 无卡时 p5_sd_task 提前退出, 不启动 MSC ( gracefully degrade)。 */

static void p5_msc_event_cb(const usb_msc_device_event_t *event, void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "USB MSC event: kind=%d attached=%d err=%s",
             (int)event->kind, (int)event->attached, esp_err_to_name(event->error));
}

static void p5_usb_msc_start(void)
{
    usb_msc_device_config_t cfg = USB_MSC_DEVICE_CONFIG_DEFAULT();
    cfg.event_callback = p5_msc_event_cb;
    usb_msc_device_handle_t msc = NULL;
    esp_err_t ret = usb_msc_device_init(&cfg, &msc);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "USB MSC init failed: %s", esp_err_to_name(ret));
        return;
    }
    ret = usb_msc_device_start(msc);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "USB MSC start failed: %s", esp_err_to_name(ret));
        usb_msc_device_deinit(msc);
        return;
    }
    ESP_LOGI(TAG, "USB MSC ready - plug HS Type-C into a PC, TF card shows as U-disk");
}

static void p5_sd_task(void *arg)
{
    (void)arg;
    esp_err_t r = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_FS_SDCARD);
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "TF card not mounted (%s) - slot empty or error",
                 esp_err_to_name(r));
        vTaskDelete(NULL);
        return;
    }
    dev_fs_fat_handle_t *h = NULL;
    if (esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_FS_SDCARD,
                                            (void **)&h) != ESP_OK || !h) {
        ESP_LOGE(TAG, "TF card handle missing");
        vTaskDelete(NULL);
        return;
    }
    s_sd_mounted = 1;
    ESP_LOGI(TAG, "TF card mounted at %s", h->mount_point);

    /* 读写冒烟测试: 写 marker -> 读回校验 -> 报容量 */
    FILE *f = fopen("/sdcard/.phase5_marker", "w");
    if (f) {
        fputs("phase5 boot marker\n", f);
        fclose(f);
        char rb[32] = {0};
        f = fopen("/sdcard/.phase5_marker", "r");
        if (f) {
            if (fgets(rb, sizeof(rb), f) && strcmp(rb, "phase5 boot marker\n") == 0) {
                ESP_LOGI(TAG, "TF card write/read smoke test: OK");
            } else {
                ESP_LOGW(TAG, "TF card read-back mismatch: \"%s\"", rb);
            }
            fclose(f);
        } else {
            ESP_LOGW(TAG, "TF card marker read failed (%s)", strerror(errno));
        }
    } else {
        ESP_LOGW(TAG, "TF card marker write failed (%s)", strerror(errno));
    }
    sdmmc_card_t *card = h->card;
    if (card) {
        /* cid.name 由驱动以 '\0' 结尾 (SD_CID_PNM_CPY); 容量 = 扇区数 x 扇区大小 */
        ESP_LOGI(TAG, "TF card: %s %.1fMB", card->cid.name,
                 (double)card->csd.capacity * card->csd.sector_size
                 / 1024.0 / 1024.0);
    }

    /* 卡就绪后启动 USB MSC (内部会卸载本地 VFS 交给 PC; 拔卡自动回挂) */
    p5_usb_msc_start();
    vTaskDelete(NULL);
}

/* ================= Phase 5: BLE (NimBLE, 仅广播) =================
 * ESP32-S31 内置 BLE 控制器 (SOC_BT_SUPPORTED=1), host 用 NimBLE
 * (CONFIG_BT_NIMBLE_ENABLED). nimble_port_init() 内部完成:
 * 控制器 init/enable(BLE) + HCI 传输 + host 栈初始化。
 * 行为: 开机广播 "Xiaozhi-AI" (flags + 完整本地名), 断连或连接失败
 * 自动恢复广播; duration=0 永久广播。当前无 GATT 服务, 预留扩展。 */

#define P5_BLE_DEV_NAME "Xiaozhi-AI"

static void p5_ble_start_adv(void);

static int p5_ble_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) {
            /* 连接失败 (如超时): 恢复广播 */
            ESP_LOGW(TAG, "BLE: connect failed (%d), restart adv",
                     event->connect.status);
            p5_ble_start_adv();
        } else {
            ESP_LOGI(TAG, "BLE: connected (conn_handle=%u)",
                     event->connect.conn_handle);
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "BLE: disconnected (reason=%d), restart adv",
                 event->disconnect.reason);
        p5_ble_start_adv();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        /* 广播按期结束 (duration>0 或出错): 恢复广播 */
        p5_ble_start_adv();
        break;
    default:
        break;
    }
    return 0;
}

static void p5_ble_start_adv(void)
{
    uint8_t own_addr_type = 0;
    if (ble_hs_id_infer_auto(0, &own_addr_type) != 0) {
        ESP_LOGE(TAG, "BLE: addr infer failed");
        return;
    }

    struct ble_hs_adv_fields fields = { 0 };
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    /* 完整本地名: 3(flags) + 2(长度) + 10(名字) = 15 字节 <= 31 */
    fields.name = (const uint8_t *)P5_BLE_DEV_NAME;
    fields.name_len = (uint8_t)strlen(P5_BLE_DEV_NAME);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "BLE: adv set fields failed (%d)", rc);
        return;
    }

    struct ble_gap_adv_params adv_params = { 0 };
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;  /* 无方向, 可连接 */
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;  /* 通用可发现 */
    /* 注意: NimBLE legacy 广播 duration_ms=0 会设置 0-tick 定时器立即结束广播,
     * 必须传 BLE_HS_FOREVER 才是永久广播 (否则 ADV_COMPLETE 反复重启成死循环) */
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER /* 永久 */, &adv_params,
                           p5_ble_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "BLE: adv start failed (%d)", rc);
        return;
    }
    ESP_LOGI(TAG, "BLE: advertising as \"%s\"", P5_BLE_DEV_NAME);
}

static void p5_ble_on_reset(int reason)
{
    ESP_LOGW(TAG, "BLE: host reset (reason=%d)", reason);
}

static void p5_ble_on_sync(void)
{
    if (ble_hs_util_ensure_addr(0) != 0) {
        ESP_LOGE(TAG, "BLE: no address available");
        return;
    }
    p5_ble_start_adv();
}

static void p5_ble_host_task(void *param)
{
    ESP_LOGI(TAG, "BLE: nimble host task started");
    nimble_port_run();               /* 仅当 nimble_port_stop() 时返回 */
    nimble_port_freertos_deinit();
}

static void p5_ble_init(void)
{
    /* 分步初始化 (与 nimble_port_init 内部一致), 便于定位卡点 */
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_LOGI(TAG, "BLE: controller init ...");
    esp_err_t ret = esp_bt_controller_init(&bt_cfg);
    ESP_LOGI(TAG, "BLE: controller init -> %s", esp_err_to_name(ret));
    if (ret != ESP_OK) {
        return;
    }
    ESP_LOGI(TAG, "BLE: controller enable (BLE) ...");
    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    ESP_LOGI(TAG, "BLE: controller enable -> %s", esp_err_to_name(ret));
    if (ret != ESP_OK) {
        return;
    }
    ESP_LOGI(TAG, "BLE: nimble host init ...");
    ret = esp_nimble_init();
    ESP_LOGI(TAG, "BLE: nimble host init -> %s", esp_err_to_name(ret));
    if (ret != ESP_OK) {
        return;
    }
    ble_hs_cfg.reset_cb = p5_ble_on_reset;
    ble_hs_cfg.sync_cb = p5_ble_on_sync;
    /* GAP 服务: 连接后 central 可读到设备名 (广播包里也直接带名字) */
    ble_svc_gap_init();
    ble_svc_gap_device_name_set(P5_BLE_DEV_NAME);
    if (nimble_port_freertos_init(p5_ble_host_task) != 0) {
        ESP_LOGE(TAG, "BLE: host task create failed");
        return;
    }
    ESP_LOGI(TAG, "BLE (NimBLE) initialized");
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== JC1060F570C Phase 5: chat link + RTC + ETH + wake word ===");

    /* NVS */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* 显示硬件三件套 */
    ESP_ERROR_CHECK(esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_DISPLAY_LCD));
    ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_LCD_TOUCH);
    ESP_LOGI(TAG, "lcd_touch init: %s", esp_err_to_name(ret));
    ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_LCD_BRIGHTNESS);
    ESP_LOGI(TAG, "lcd_brightness init: %s", esp_err_to_name(ret));

    /* 音频 (codec + opus + 任务) */
    ret = audio_init();
    ESP_LOGI(TAG, "audio_init: %s", esp_err_to_name(ret));
    if (ret != ESP_OK) {
        return;
    }

    /* Phase 5: RX8025 RTC (断电保时) + 离线唤醒词 (WakeNet9, 失败均降级不阻塞) */
    p5_log_heap("boot");
    p5_rtc_init();
    p5_wakeword_init();
    p5_log_heap("after-wake");

    /* Phase 5: BLE 广播 (不依赖网络; 必须早于配网流程启动:
     * provisioning_enter() 阻塞不返回, 放末尾会导致配网模式下扫不到蓝牙) */
    p5_ble_init();

    /* Phase 5: TF 卡后台探测挂载 (无卡不阻塞开机); 栈 8K: 挂载+冒烟+USB MSC 启动 */
    if (p5_task_create_psram(p5_sd_task, "p5_sd", 8192, NULL, 3, NULL, tskNO_AFFINITY) != pdPASS) {
        ESP_LOGE(TAG, "p5_sd_task create failed");
    }

    /* LVGL */
    p5_log_heap("pre-lvgl");
    ESP_ERROR_CHECK(lvgl_adapter_init());

    dev_display_lcd_config_t *lcd_cfg = NULL;
    dev_display_lcd_handles_t *lcd_handles = NULL;
    ESP_ERROR_CHECK(esp_board_manager_get_device_config("display_lcd", (void **)&lcd_cfg));
    ESP_ERROR_CHECK(esp_board_manager_get_device_handle("display_lcd", (void **)&lcd_handles));

    esp_lv_adapter_display_config_t disp_cfg;
    if (strcmp(lcd_cfg->sub_type, ESP_BOARD_DEVICE_LCD_SUB_TYPE_RGB) == 0) {
#if CONFIG_ESP_BOARD_DEV_DISPLAY_LCD_SUB_RGB_SUPPORT
        disp_cfg = ESP_LV_ADAPTER_DISPLAY_RGB_DEFAULT_CONFIG(
            lcd_handles->panel_handle, lcd_handles->io_handle,
            lcd_cfg->lcd_width, lcd_cfg->lcd_height, ESP_LV_ADAPTER_ROTATE_0);
        disp_cfg.tear_avoid_mode = lcd_tear_mode(lcd_cfg->sub_cfg.rgb.panel_config.num_fbs);
        /* 内部 RAM 吃紧 (~18KB 空闲): adapter 在 * _PARTIAL 模式下的绘制缓冲固定走内部 SRAM,
         * 默认 50 行 = 1024*50*2 = 100KB。这里降到 20 行 (~40KB), 省出 60KB 给 WiFi/lwIP/任务栈,
         * 3 帧 RGB framebuffer 在 PSRAM 里, 不受影响。 */
        disp_cfg.profile.buffer_height = 12;
#else
        ESP_LOGE(TAG, "RGB support not enabled");
        return;
#endif
    } else {
        ESP_LOGE(TAG, "Unexpected LCD sub_type: %s", lcd_cfg->sub_type);
        return;
    }
    lv_display_t *disp = esp_lv_adapter_register_display(&disp_cfg);
    if (!disp) {
        ESP_LOGE(TAG, "Failed to register display");
        return;
    }
    esp_lcd_rgb_panel_set_pclk(lcd_handles->panel_handle, LCD_PCLK_HZ);

#ifdef CONFIG_ESP_BOARD_DEV_LCD_TOUCH_SUPPORT
    void *touch_handle = NULL;
    if (esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_LCD_TOUCH, &touch_handle) == ESP_OK && touch_handle) {
        dev_lcd_touch_handles_t *touch_h = (dev_lcd_touch_handles_t *)touch_handle;
        const esp_lv_adapter_touch_config_t tcfg = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, touch_h->touch_handle);
        if (esp_lv_adapter_register_touch(&tcfg)) {
            ESP_LOGI(TAG, "GT911 touch registered");
        } else {
            ESP_LOGW(TAG, "touch register failed");
        }
    }
#endif

    ESP_ERROR_CHECK(esp_lv_adapter_start());
    create_chat_ui();
    p5_log_heap("post-ui");

    /* netif/lwIP + 事件循环 + 小智事件 + IP 事件 (顺序: netif 必须先于事件循环与 WiFi) */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        ESP_XIAOZHI_CHAT_EVENTS, ESP_EVENT_ANY_ID, &p4_xiaozhi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &p4_ip_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_LOST_IP, &p4_ip_event_handler, NULL, NULL));

    /* Phase 5: 以太网 (IP101/RMII)。以太网优先, Wi-Fi 回退 */
    p5_log_heap("pre-eth");
    ret = p5_eth_init();
    uint8_t eth_inited = (ret == ESP_OK);
    p5_log_heap("post-eth");

    /* Phase 5: 若以太网已初始化, 给 DHCP 一个短窗口 (最长 5s) 先拿 IP;
     * 拿到则完全跳过 Wi-Fi 连接与配网。以太网初始化失败时零开销直接走 Wi-Fi。 */
    if (eth_inited) {
        for (int i = 0; i < 50 && !s_eth_got_ip; i++) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    /* WiFi: 已配网则直连, 否则进入 SoftAP 配网 (提交后重启, 不返回)。
     * Phase 5: 以太网已有 IP 时跳过 (无需 Wi-Fi 凭据也能工作) */
    if (!s_eth_got_ip) {
        ret = wifi_sta_connect_from_nvs(15000);
        if (ret != ESP_OK && !s_eth_got_ip) {
            ESP_LOGW(TAG, "WiFi not connected, entering provisioning...");
            provisioning_enter();
        }
        /* 关闭 WiFi 省电: modem sleep 下 TCP 回包偶发收不到, 表现为 WS 升级握手 10s 超时 */
        esp_err_t ps_r = esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "wifi power-save disabled: %s", esp_err_to_name(ps_r));
    } else {
        ESP_LOGI(TAG, "ETH has IP - skipping WiFi connect/provisioning");
    }

    p4_read_server_desc();
    p5_log_heap("post-wifi");
    ESP_LOGI(TAG, "server desc: %s", s_server_desc);

    /* 注意: chat_conn 栈必须在内部 RAM —— 它会调用 p4_read_app_cfg()/NVS 读写
     * (nvs_get_str/nvs_set_str -> 关 flash cache), 而 cache-disable 时当前任务
     * 栈若在 PSRAM 会直接触发 assert esp_task_stack_is_sane_cache_disabled()。
     * 独立 WakeNet 已省出 ~52KB 内部 RAM, 12KB 内部栈放得下。 */
    if (xTaskCreatePinnedToCore(p4_chat_connect_task, "chat_conn", 12288, NULL, 5, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "chat_connect_task create failed");
    }
}