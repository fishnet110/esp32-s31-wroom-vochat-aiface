/*
 * JC1060F570C Phase 4 (对话链路): ESP32-S31 + 小智 AI 服务
 *   - 继承 Phase 3 底座: 1024x600 RGB + GT911 触摸 + ES8389 编解码 (16kHz/2ch)
 *   - 新增小智对话链路 (esp_xiaozhi 组件, WebSocket/MQTT 传输):
 *       MIC -> ES8389 ADC -> 16kHz 双声道 -> 下混单声道 -> opus 编码 (60ms 帧)
 *       -> WebSocket 二进制帧 -> 小智服务器 (ASR + LLM + TTS)
 *       -> opus TTS 包 -> 解码 + 软件增益 + 上混双声道 -> ES8389 DAC -> NS4150
 *   - 服务器地址预留接口 (配网页面收集, NVS "app_cfg"/server_url):
 *       留空        = 官方默认 OTA (CONFIG_XIAOZHI_OTA_URL)
 *       ws(s)://... = 直连本地 docker 小智服务器 (写 NVS "websocket")
 *       http(s):// = 本地 OTA 端点 (覆盖 NVS "app_cfg"/ota_url, 再 get_info)
 *   - UI: 左侧 64px emoji 状态脸 (xiaozhi-fonts imgfont, 21 种表情),
 *         右侧滚动对话记录 (用户/小智气泡), 点击按钮 tap-to-talk (MANUAL 模式)
 *   - 音量修复: DAC 输出 70->100, MIC PGA 24->30dB, TTS 播放软件增益 1.5x
 *
 * 线程模型 (沿用 Phase 3 原则: 音频任务绝不调 LVGL):
 *   - p4_audio_task (core1): 采集+编码+上行, 只写 volatile/调 chat API
 *   - p4_tts_task   (core0): TTS 槽队列 -> 解码+播放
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

static const char *TAG = "PHASE4";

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
} p4_tts_item_t;

static uint8_t s_tts_slots[TTS_SLOTS][TTS_SLOT_BYTES];
static volatile uint32_t s_tts_len[TTS_SLOTS];
static volatile uint8_t s_tts_busy[TTS_SLOTS];
static QueueHandle_t s_tts_q = NULL;
static volatile uint32_t s_tts_dropped = 0;

/* ============ opus 编解码 ============ */
static OpusEncoder *s_opus_enc = NULL;
static OpusDecoder *s_opus_dec = NULL;

/* ============ 音频 codec (与 Phase 3 相同句柄) ============ */
static esp_codec_dev_handle_t s_play_codec = NULL;
static esp_codec_dev_handle_t s_rec_codec = NULL;

/* ============ 网络状态桥 ============ */
static volatile uint8_t s_ip_valid = 0;
static char s_ip_str[20] = {0};
static volatile uint32_t s_ip_seq = 0;
static char s_server_desc[96] = "默认OTA";

/* ============ 上行音频任务: MIC -> opus -> WebSocket ============ */
static void p4_audio_task(void *arg)
{
    (void)arg;
    static int16_t chunk[AUDIO_CHUNK_FRAMES * AUDIO_CHANNELS]; /* 10ms 双声道 */
    static int16_t mono_acc[OPUS_FRAME_SAMPLES];               /* 60ms 单声道累积 */
    static uint8_t opus_buf[4000];
    uint32_t acc_len = 0;
    int send_fails = 0;
    uint32_t last_hb = 0;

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

        if (!s_talk || !s_channel_open || s_chat == 0) {
            acc_len = 0;   /* 非说话态: 采集数据丢弃并复位累积器 */
        } else {
            /* 双声道下混单声道: (L+R)/2 */
            for (int i = 0; i < AUDIO_CHUNK_FRAMES; i++) {
                mono_acc[acc_len + i] = (int16_t)(((int32_t)chunk[i * 2] + chunk[i * 2 + 1]) / 2);
            }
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
        uint8_t slot = item.slot;
        uint32_t len = s_tts_len[slot];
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
        s_tts_busy[slot] = 0;   /* 释放槽 */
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
    for (int i = 0; i < TTS_SLOTS; i++) {
        if (!s_tts_busy[i]) {
            memcpy(s_tts_slots[i], data, (size_t)len);
            s_tts_len[i] = (uint32_t)len;
            s_tts_busy[i] = 1;
            p4_tts_item_t item = { .slot = (uint8_t)i, .len = (uint16_t)len };
            if (xQueueSend(s_tts_q, &item, 0) != pdTRUE) {
                s_tts_busy[i] = 0;
                s_tts_dropped++;
            }
            return;
        }
    }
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
        s_ip_seq++;
        ESP_LOGI(TAG, "IP acquired: %s", s_ip_str);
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
        for (int i = 0; i < TTS_SLOTS; i++) s_tts_busy[i] = 0;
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

    /* 5) TTS 槽队列 + 两个音频任务 */
    s_tts_q = xQueueCreate(TTS_SLOTS, sizeof(p4_tts_item_t));
    if (!s_tts_q) {
        ESP_LOGE(TAG, "tts queue create failed");
        return ESP_ERR_NO_MEM;
    }
    /* 32KB: 这条任务跑 opus_encode -> silk_Encode -> silk_NSQ_del_dec_c ->
     * silk_noise_shape_quantizer_del_dec (SILK 编码器内部有数 KB 的 VLA 局部数组),
     * 再加上 发送 WS 帧 的调用链。实测 16KB 触发 stack overflow 检测复位,
     * 24KB 仍会在 opus 编码峰值处越界写坏堆上相邻的 lvgl display node
     * (表现为 display_manager_flush_cb_v9 读 node->bridge 野值崩溃),
     * 用硬件 watchpoint 定位后提到 32KB (实测峰值 ~27KB, 余量 ~5KB)。
     * p4_tts 解码链峰值 ~7KB, 给 10KB 留余量。 */
    if (xTaskCreatePinnedToCore(p4_audio_task, "p4_audio", 32768, NULL, 6, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "p4_audio_task create failed");
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreatePinnedToCore(p4_tts_task, "p4_tts", 10240, NULL, 5, NULL, 0) != pdPASS) {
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
    return esp_lv_adapter_init(&cfg);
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

void app_main(void)
{
    ESP_LOGI(TAG, "=== JC1060F570C Phase 4: Xiaozhi chat link (volume fix + emoji UI) ===");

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

    /* LVGL */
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
        disp_cfg.profile.buffer_height = 20;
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

    /* netif/lwIP + 事件循环 + 小智事件 + IP 事件 (顺序: netif 必须先于事件循环与 WiFi) */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        ESP_XIAOZHI_CHAT_EVENTS, ESP_EVENT_ANY_ID, &p4_xiaozhi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &p4_ip_event_handler, NULL, NULL));

    /* WiFi: 已配网则直连, 否则进入 SoftAP 配网 (提交后重启, 不返回) */
    ret = wifi_sta_connect_from_nvs(15000);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "WiFi not connected, entering provisioning...");
        provisioning_enter();
    }
    /* 关闭 WiFi 省电: modem sleep 下 TCP 回包偶发收不到, 表现为 WS 升级握手 10s 超时 */
    esp_err_t ps_r = esp_wifi_set_ps(WIFI_PS_NONE);
    ESP_LOGI(TAG, "wifi power-save disabled: %s", esp_err_to_name(ps_r));

    p4_read_server_desc();
    ESP_LOGI(TAG, "server desc: %s", s_server_desc);

    if (xTaskCreatePinnedToCore(p4_chat_connect_task, "chat_conn", 12288, NULL, 5, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "chat_connect_task create failed");
    }
}