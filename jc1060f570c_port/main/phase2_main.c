/*
 * Phase 2 (出声验证): JC1060F570C - ESP32-S31
 *   - 1024x600 RGB 屏 + GT911 全屏触摸 + LEDC 背光 (继承 Phase 1)
 *   - 编号 3 接口 MX 1.25 2P Speaker Connector 喇叭出声:
 *     ES8389 DAC (I2C 0x20) -> I2S TDM 16kHz/16bit/Stereo
 *     (BCLK=54, WS=47, DOUT=56) -> NS4150 D 类功放 (PA_EN=GPIO42) -> 喇叭
 *
 * 噪声诊断 (v6, 16kHz):
 *   - v5 静音对照结果: 阶段 0 纯静音 (PCM 全 0, writes=400 fail=0) 时仍有
 *     "哈哈" 噪声 -> 与数字数据无关, 锁定模拟/时钟/PA/电源链路.
 *   - 依据 ESP32-S31 官方 BSP 建议 (外接 ES8389 无 MCLK, 仅 BCLK 作时钟源):
 *     改用 16kHz 采样率, 降低 no_mclk 模式下 BCLK 频率 (1.536MHz -> 512kHz),
 *     减小内部 PLL/分频抖动.
 *   - 16kHz + TDM frame=32 (2ch x 16bit) => BCLK = 512000Hz, ratio = 32,
 *     命中 ES8389 coeff_div 表 {Ratio=32, MCLK=512000, LRCK=16000}.
 *   - 保留 v5 诊断阶段: [0] 静音 4s -> [1] 1kHz 纯音 4s -> [2] 音阶+触摸插音.
 *
 * 基于 esp_board_manager + guition/guition_boards(jc1060f570c) + esp_lvgl_adapter + esp_codec_dev
 */
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lv_adapter.h"
#include "lvgl.h"
#include "esp_board_manager_includes.h"

static const char *TAG = "PHASE2";

/* ============ 音频参数 (与板级 i2s_audio_out 配置一致) ============ */
#define AUDIO_SAMPLE_RATE       16000              /* v6: 按官方 BSP 建议改 16kHz (no_mclk 模式) */
#define AUDIO_CHANNELS          2
#define AUDIO_BITS              16
#define AUDIO_FRAME_BYTES       (AUDIO_CHANNELS * AUDIO_BITS / 8)
#define AUDIO_CHUNK_FRAMES      (AUDIO_SAMPLE_RATE / 100)   /* 10 ms = 160 帧 @16kHz */
#define AUDIO_VOLUME            55                  /* 0..100 */
#define AUDIO_PEAK              6000.0f             /* 约 -14.7 dBFS */
#define NOTE_HOLD_MS            450
#define BEEP_HOLD_MS            500
#define AUDIO_TASK_CORE         1
#define AUDIO_TASK_PRIO         6
#define LCD_PCLK_HZ             24000000            /* 由 34MHz 降至 24MHz, 减轻 PSRAM 带宽压力 */

#define DIAG_SILENCE_MS         4000
#define DIAG_TONE_MS            4000
#define DIAG_TONE_HZ            1000.0f

static const float s_scale_hz[]   = {261.63f, 293.66f, 329.63f, 349.23f,
                                     392.00f, 440.00f, 493.88f, 523.25f};
#define SCALE_NOTE_COUNT (sizeof(s_scale_hz) / sizeof(s_scale_hz[0]))

static QueueHandle_t s_beep_queue = NULL;
static esp_codec_dev_handle_t s_codec = NULL;

/* 诊断阶段: 0=静音 1=纯音 2=音阶 */
typedef enum {
    DIAG_STAGE_SILENCE = 0,
    DIAG_STAGE_TONE,
    DIAG_STAGE_SCALE,
} diag_stage_t;

/* 音频任务 -> LVGL 任务的无锁状态桥 (audio 任务只写, LVGL timer 只读) */
static volatile uint8_t  s_ui_stage   = DIAG_STAGE_SILENCE;
static volatile float    s_ui_hz      = 0.0f;
static volatile uint8_t  s_ui_is_beep = 0;
static volatile uint32_t s_ui_seq     = 0;

/* ============ LVGL UI 状态 ============ */
static lv_obj_t *s_coord_label = NULL;
static lv_obj_t *s_range_label = NULL;
static lv_obj_t *s_audio_label = NULL;
static lv_obj_t *s_note_label = NULL;
static lv_obj_t *s_touch_dot = NULL;
static uint32_t s_touch_count = 0;
static uint32_t s_ui_last_seq = 0;
static int s_min_x = 1024, s_max_x = 0, s_min_y = 600, s_max_y = 0;

static void ui_lock(void)   { esp_lv_adapter_lock(-1); }
static void ui_unlock(void) { esp_lv_adapter_unlock(); }

/* 在 LVGL 任务上下文中由 timer 周期性调用, 刷新当前诊断阶段 / 音符显示 */
static void ui_status_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    uint32_t seq = s_ui_seq;
    if (seq == s_ui_last_seq || !s_note_label) return;
    s_ui_last_seq = seq;

    char buf[96];
    switch (s_ui_stage) {
    case DIAG_STAGE_SILENCE:
        snprintf(buf, sizeof(buf), "[0] SILENCE (0 Hz) - noise audible?");
        break;
    case DIAG_STAGE_TONE:
        snprintf(buf, sizeof(buf), "[1] PURE TONE %.0f Hz", (double)s_ui_hz);
        break;
    default:
        if (s_ui_is_beep) snprintf(buf, sizeof(buf), "[2] BEEP: %.1f Hz", (double)s_ui_hz);
        else              snprintf(buf, sizeof(buf), "[2] Audio: %.1f Hz", (double)s_ui_hz);
        break;
    }
    lv_label_set_text(s_note_label, buf);
}

/* 生成静音 PCM (全 0) */
static void render_silence_chunk(int16_t *buf, int frames)
{
    memset(buf, 0, frames * AUDIO_FRAME_BYTES);
}

/* 生成一段连续纯正弦 (无包络), 用于判断数据/时钟链路 */
static void render_tone_chunk(int16_t *buf, int frames, float freq_hz, float *phase)
{
    const float two_pi = 6.28318530718f;
    const float inc = two_pi * freq_hz / (float)AUDIO_SAMPLE_RATE;
    for (int i = 0; i < frames; i++) {
        int16_t v = (int16_t)(AUDIO_PEAK * sinf(*phase));
        buf[i * 2 + 0] = v;   /* L */
        buf[i * 2 + 1] = v;   /* R */
        *phase += inc;
        if (*phase >= two_pi) *phase -= two_pi;
    }
}

/* 生成一段正弦波 PCM (16-bit stereo interleaved), 带淡入淡出防爆音 */
static void render_sine_chunk(int16_t *buf, int frames, float freq_hz,
                              float *phase, int frame_in_note, int note_total_frames)
{
    const float two_pi = 6.28318530718f;
    const float inc = two_pi * freq_hz / (float)AUDIO_SAMPLE_RATE;
    const int fade = AUDIO_SAMPLE_RATE / 100;   /* 10 ms 淡入淡出, 消除边界咔哒 (160 帧 @16kHz) */

    for (int i = 0; i < frames; i++) {
        int pos = frame_in_note + i;
        float env = 1.0f;
        if (pos < fade) env = (float)pos / (float)fade;
        else if (pos > note_total_frames - fade) {
            env = (float)(note_total_frames - pos) / (float)fade;
            if (env < 0.0f) env = 0.0f;
        }
        int16_t v = (int16_t)(AUDIO_PEAK * env * sinf(*phase));
        buf[i * 2 + 0] = v;   /* L */
        buf[i * 2 + 1] = v;   /* R */
        *phase += inc;
        if (*phase >= two_pi) *phase -= two_pi;
    }
}

/* 统一写入 + 失败统计 */
static inline int write_pcm(esp_codec_dev_handle_t codec, int16_t *buf, int frames,
                            uint32_t *write_fail, uint32_t *writes)
{
    int ret = esp_codec_dev_write(codec, buf, frames * AUDIO_FRAME_BYTES);
    (*writes)++;
    if (ret != ESP_CODEC_DEV_OK) {
        if (++(*write_fail) % 20 == 1) {
            ESP_LOGW(TAG, "codec write failed: %d (count=%lu)", ret, (unsigned long)*write_fail);
        }
    }
    return ret;
}

/* 音频播放任务: 静音 -> 纯音 -> 音阶, 绝不触碰 LVGL / ui_lock() */
static void audio_play_task(void *arg)
{
    esp_codec_dev_handle_t codec = (esp_codec_dev_handle_t)arg;
    int16_t buf[AUDIO_CHUNK_FRAMES * AUDIO_CHANNELS];
    float phase = 0.0f;
    int note_idx = 0;
    int note_frames = 0;
    const int scale_frames = AUDIO_SAMPLE_RATE * NOTE_HOLD_MS / 1000;
    const int beep_frames = AUDIO_SAMPLE_RATE * BEEP_HOLD_MS / 1000;

    int beep_in_progress = 0;
    int beep_frames_left = 0;
    float beep_hz = 880.0f;
    int beep_total = 0;
    uint32_t write_fail = 0;
    uint32_t writes = 0;

    diag_stage_t stage = DIAG_STAGE_SILENCE;
    TickType_t stage_start = xTaskGetTickCount();
    uint32_t last_hb = 0;

    ESP_LOGI(TAG, "Audio diag task started (core %d, prio %d), %d Hz / %d-bit / %d ch",
             AUDIO_TASK_CORE, AUDIO_TASK_PRIO, AUDIO_SAMPLE_RATE, AUDIO_BITS, AUDIO_CHANNELS);
    ESP_LOGI(TAG, "DIAG: [0] SILENCE for %d ms (DAC+PA+I2S clocks ON, PCM=0)", DIAG_SILENCE_MS);
    s_ui_stage = DIAG_STAGE_SILENCE;
    s_ui_hz = 0.0f;
    s_ui_seq++;

    while (1) {
        uint32_t stage_ms = pdTICKS_TO_MS(xTaskGetTickCount() - stage_start);

        /* 阶段切换 */
        if (stage == DIAG_STAGE_SILENCE && stage_ms >= DIAG_SILENCE_MS) {
            ESP_LOGI(TAG, "DIAG: [0] SILENCE done (writes=%lu fail=%lu)",
                     (unsigned long)writes, (unsigned long)write_fail);
            phase = 0.0f;
            stage = DIAG_STAGE_TONE;
            stage_start = xTaskGetTickCount();
            s_ui_stage = DIAG_STAGE_TONE;
            s_ui_hz = DIAG_TONE_HZ;
            s_ui_seq++;
            ESP_LOGI(TAG, "DIAG: [1] PURE TONE %.0f Hz for %d ms (no fade, no note switch)",
                     (double)DIAG_TONE_HZ, DIAG_TONE_MS);
            continue;
        } else if (stage == DIAG_STAGE_TONE && stage_ms >= DIAG_TONE_MS) {
            ESP_LOGI(TAG, "DIAG: [1] TONE done (writes=%lu fail=%lu)",
                     (unsigned long)writes, (unsigned long)write_fail);
            phase = 0.0f;
            note_frames = 0;
            note_idx = 0;
            stage = DIAG_STAGE_SCALE;
            stage_start = xTaskGetTickCount();
            s_ui_stage = DIAG_STAGE_SCALE;
            s_ui_hz = s_scale_hz[0];
            s_ui_seq++;
            ESP_LOGI(TAG, "DIAG: [2] SCALE loop + touch beep");
            continue;
        }

        /* 阶段 0: 纯静音 */
        if (stage == DIAG_STAGE_SILENCE) {
            render_silence_chunk(buf, AUDIO_CHUNK_FRAMES);
            int ret = write_pcm(codec, buf, AUDIO_CHUNK_FRAMES, &write_fail, &writes);
            if (ret != ESP_CODEC_DEV_OK) vTaskDelay(pdMS_TO_TICKS(2));
            if (stage_ms - last_hb >= 1000) {
                last_hb = stage_ms;
                ESP_LOGI(TAG, "DIAG: [0] SILENCE ~%lu ms (writes=%lu fail=%lu)",
                         (unsigned long)stage_ms, (unsigned long)writes, (unsigned long)write_fail);
            }
            continue;
        }

        /* 阶段 1: 纯 1kHz 正弦 */
        if (stage == DIAG_STAGE_TONE) {
            render_tone_chunk(buf, AUDIO_CHUNK_FRAMES, DIAG_TONE_HZ, &phase);
            int ret = write_pcm(codec, buf, AUDIO_CHUNK_FRAMES, &write_fail, &writes);
            if (ret != ESP_CODEC_DEV_OK) vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        /* 阶段 2: 音阶 + 触摸插音 */
        if (!beep_in_progress) {
            float req_hz;
            if (xQueueReceive(s_beep_queue, &req_hz, 0) == pdTRUE) {
                beep_in_progress = 1;
                beep_hz = req_hz;
                beep_frames_left = beep_frames;
                beep_total = beep_frames;
                note_frames = 0;
                note_idx = 0;
                s_ui_is_beep = 1;
                s_ui_hz = beep_hz;
                s_ui_seq++;
            }
        }

        if (beep_in_progress) {
            int frames = AUDIO_CHUNK_FRAMES;
            if (frames > beep_frames_left) frames = beep_frames_left;
            int done = beep_total - beep_frames_left;
            render_sine_chunk(buf, frames, beep_hz, &phase, done, beep_total);
            int ret = write_pcm(codec, buf, frames, &write_fail, &writes);
            if (ret != ESP_CODEC_DEV_OK) vTaskDelay(pdMS_TO_TICKS(2));
            beep_frames_left -= frames;
            if (beep_frames_left <= 0) {
                beep_in_progress = 0;
                s_ui_is_beep = 0;
                s_ui_hz = s_scale_hz[0];
                s_ui_seq++;
            }
            continue;
        }

        if (note_frames + AUDIO_CHUNK_FRAMES > scale_frames) {
            int frames = scale_frames - note_frames;
            if (frames > 0) {
                render_sine_chunk(buf, frames, s_scale_hz[note_idx], &phase,
                                  note_frames, scale_frames);
                write_pcm(codec, buf, frames, &write_fail, &writes);
            }
            note_frames = 0;
            note_idx = (note_idx + 1) % SCALE_NOTE_COUNT;
            s_ui_is_beep = 0;
            s_ui_hz = s_scale_hz[note_idx];
            s_ui_seq++;
            continue;
        }
        render_sine_chunk(buf, AUDIO_CHUNK_FRAMES, s_scale_hz[note_idx], &phase,
                          note_frames, scale_frames);
        int ret = write_pcm(codec, buf, AUDIO_CHUNK_FRAMES, &write_fail, &writes);
        if (ret != ESP_CODEC_DEV_OK) vTaskDelay(pdMS_TO_TICKS(2));
        note_frames += AUDIO_CHUNK_FRAMES;
    }
}

/* ============ 显示与触摸 ============ */
static esp_err_t dump_gt911_config(esp_lcd_touch_handle_t tp)
{
    uint8_t cfg[32] = {0};
    esp_err_t ret = esp_lcd_panel_io_rx_param(tp->io, 0x8047, cfg, sizeof(cfg));
    if (ret == ESP_OK) {
        uint16_t x_res = (uint16_t)cfg[1] | ((uint16_t)cfg[2] << 8);
        uint16_t y_res = (uint16_t)cfg[3] | ((uint16_t)cfg[4] << 8);
        ESP_LOGI(TAG, "GT911 cfg: ver=0x%02X X_RES=%u Y_RES=%u touch_num=%u",
                 cfg[0], x_res, y_res, cfg[5]);
        char hex[100] = {0};
        int off = 0;
        for (int i = 0; i < (int)sizeof(cfg); i++) {
            off += snprintf(hex + off, sizeof(hex) - off, "%02X ", cfg[i]);
        }
        ESP_LOGI(TAG, "GT911 cfg[0..31]: %s", hex);
    } else {
        ESP_LOGW(TAG, "GT911 cfg read failed: %s", esp_err_to_name(ret));
    }
    return ret;
}

/* 启动诊断: 打印 LVGL / RGB / GT911 真实运行参数, 并强制归零可能的软件偏移 */
static void dump_display_diagnostics(lv_display_t *disp,
                                     dev_display_lcd_handles_t *lcd_handles,
                                     dev_display_lcd_config_t *lcd_cfg)
{
    ESP_LOGI(TAG, "=== Display diagnostics ===");
    ESP_LOGI(TAG, "LVGL disp: hor_res=%ld ver_res=%ld offset=(%ld,%ld)",
             (long)lv_display_get_horizontal_resolution(disp),
             (long)lv_display_get_vertical_resolution(disp),
             (long)lv_display_get_offset_x(disp),
             (long)lv_display_get_offset_y(disp));
    lv_display_set_offset(disp, 0, 0);
    esp_lcd_panel_set_gap(lcd_handles->panel_handle, 0, 0);
    ESP_LOGI(TAG, "After force reset: lvgl offset=(%ld,%ld), panel gap=0",
             (long)lv_display_get_offset_x(disp), (long)lv_display_get_offset_y(disp));

    const esp_lcd_rgb_panel_config_t *pc = &lcd_cfg->sub_cfg.rgb.panel_config;
    ESP_LOGI(TAG, "RGB cfg: pclk=%lu h_res=%u v_res=%u hsync(p=%u,bp=%u,fp=%u) vsync(p=%u,bp=%u,fp=%u)",
             (unsigned long)pc->timings.pclk_hz, pc->timings.h_res, pc->timings.v_res,
             pc->timings.hsync_pulse_width, pc->timings.hsync_back_porch, pc->timings.hsync_front_porch,
             pc->timings.vsync_pulse_width, pc->timings.vsync_back_porch, pc->timings.vsync_front_porch);
    esp_lv_adapter_dump_display_config(disp);
}

static void touch_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_PRESSED && code != LV_EVENT_PRESSING) {
        return;
    }
    lv_indev_t *indev = lv_event_get_indev(e);
    if (!indev) return;
    lv_point_t p;
    lv_indev_get_point(indev, &p);

    if (p.x < s_min_x) s_min_x = p.x;
    if (p.x > s_max_x) s_max_x = p.x;
    if (p.y < s_min_y) s_min_y = p.y;
    if (p.y > s_max_y) s_max_y = p.y;

    if (s_coord_label) {
        char buf[96];
        snprintf(buf, sizeof(buf), "X: %4d   Y: %4d   Count: %lu",
                 (int)p.x, (int)p.y, (unsigned long)++s_touch_count);
        char rbuf[96];
        snprintf(rbuf, sizeof(rbuf), "Range X[%d..%d]  Y[%d..%d]",
                 s_min_x, s_max_x, s_min_y, s_max_y);
        ui_lock();
        lv_label_set_text(s_coord_label, buf);
        lv_label_set_text(s_range_label, rbuf);
        if (s_touch_dot) {
            lv_obj_set_pos(s_touch_dot, p.x - 10, p.y - 10);
        }
        ui_unlock();
    }
    if (code == LV_EVENT_PRESSED && s_beep_queue) {
        int idx = (int)((int64_t)p.x * SCALE_NOTE_COUNT / 1024);
        if (idx < 0) idx = 0;
        if (idx >= (int)SCALE_NOTE_COUNT) idx = (int)SCALE_NOTE_COUNT - 1;
        float hz = s_scale_hz[idx] * 2.0f;
        if (xQueueSend(s_beep_queue, &hz, 0) != pdTRUE) {
            ESP_LOGD(TAG, "beep queue full");
        }
    }
    ESP_LOGI(TAG, "Touch (%d, %d) count=%lu", (int)p.x, (int)p.y, (unsigned long)s_touch_count);
}

static void create_ui(void)
{
    ui_lock();
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101828), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_clickable(scr, true);
    lv_obj_add_event_cb(scr, touch_event_cb, LV_EVENT_ALL, NULL);

    lv_obj_t *top_bar = lv_obj_create(scr);
    lv_obj_set_size(top_bar, 1024, 8);
    lv_obj_set_pos(top_bar, 0, 0);
    lv_obj_set_style_bg_color(top_bar, lv_color_hex(0x4F9CF9), 0);
    lv_obj_set_style_border_width(top_bar, 0, 0);
    lv_obj_set_style_radius(top_bar, 0, 0);
    lv_obj_set_clickable(top_bar, false);

    lv_obj_t *bot_bar = lv_obj_create(scr);
    lv_obj_set_size(bot_bar, 1024, 8);
    lv_obj_set_pos(bot_bar, 0, 592);
    lv_obj_set_style_bg_color(bot_bar, lv_color_hex(0x4F9CF9), 0);
    lv_obj_set_style_border_width(bot_bar, 0, 0);
    lv_obj_set_style_radius(bot_bar, 0, 0);
    lv_obj_set_clickable(bot_bar, false);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "JC1060F570C  Phase 2 - Audio NOISE DIAG");
    lv_obj_set_style_text_color(title, lv_color_hex(0x4F9CF9), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 24);

    lv_obj_t *sub = lv_label_create(scr);
    lv_label_set_text(sub, "[0]Silence 4s -> [1]Tone 1kHz 4s -> [2]Scale | listen for noise");
    lv_obj_set_style_text_color(sub, lv_color_hex(0xA0AEC0), 0);
    lv_obj_set_style_text_font(sub, &lv_font_montserrat_16, 0);
    lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, 64);

    lv_obj_t *panel = lv_obj_create(scr);
    lv_obj_set_size(panel, 660, 220);
    lv_obj_center(panel);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0x1F9D55), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(panel, 4, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0x38B2AC), 0);
    lv_obj_set_style_radius(panel, 20, 0);
    lv_obj_set_clickable(panel, false);

    s_audio_label = lv_label_create(panel);
    lv_label_set_text(s_audio_label, "Speaker: ES8389 16kHz -> NS4150 -> J3");
    lv_obj_set_style_text_color(s_audio_label, lv_color_white(), 0);
    lv_obj_set_style_text_font(s_audio_label, &lv_font_montserrat_20, 0);
    lv_obj_align(s_audio_label, LV_ALIGN_CENTER, 0, -30);

    s_note_label = lv_label_create(panel);
    lv_label_set_text(s_note_label, "[0] SILENCE ...");
    lv_obj_set_style_text_color(s_note_label, lv_color_hex(0xFEFECE), 0);
    lv_obj_set_style_text_font(s_note_label, &lv_font_montserrat_20, 0);
    lv_obj_align(s_note_label, LV_ALIGN_CENTER, 0, 20);

    s_coord_label = lv_label_create(scr);
    lv_label_set_text(s_coord_label, "X: ----   Y: ----   Count: 0");
    lv_obj_set_style_text_color(s_coord_label, lv_color_hex(0xF6AD55), 0);
    lv_obj_set_style_text_font(s_coord_label, &lv_font_montserrat_20, 0);
    lv_obj_align(s_coord_label, LV_ALIGN_BOTTOM_MID, 0, -64);

    s_range_label = lv_label_create(scr);
    lv_label_set_text(s_range_label, "Range X[----..----]  Y[----..----]");
    lv_obj_set_style_text_color(s_range_label, lv_color_hex(0x90CDF4), 0);
    lv_obj_set_style_text_font(s_range_label, &lv_font_montserrat_16, 0);
    lv_obj_align(s_range_label, LV_ALIGN_BOTTOM_MID, 0, -30);

    s_touch_dot = lv_obj_create(scr);
    lv_obj_set_size(s_touch_dot, 20, 20);
    lv_obj_set_style_radius(s_touch_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_touch_dot, lv_color_hex(0xFC8181), 0);
    lv_obj_set_style_border_width(s_touch_dot, 0, 0);
    lv_obj_set_clickable(s_touch_dot, false);
    lv_obj_set_hidden(s_touch_dot, true);

    lv_timer_create(ui_status_timer_cb, 100, NULL);

    ui_unlock();
}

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

static esp_err_t audio_init(void)
{
    esp_err_t ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_AUDIO_DAC);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "audio_dac init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    dev_audio_codec_handles_t *handles = NULL;
    ret = esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_AUDIO_DAC, (void **)&handles);
    if (ret != ESP_OK || !handles || !handles->codec_dev) {
        ESP_LOGE(TAG, "get audio_dac handle failed: %s", esp_err_to_name(ret));
        return ESP_FAIL;
    }
    s_codec = handles->codec_dev;

    esp_codec_dev_sample_info_t fs = {
        .sample_rate = AUDIO_SAMPLE_RATE,
        .bits_per_sample = AUDIO_BITS,
        .channel = AUDIO_CHANNELS,
        .channel_mask = BIT(0) | BIT(1),
        .mclk_multiple = 0,
    };
    ret = esp_codec_dev_open(s_codec, &fs);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "codec open failed: %d", ret);
        return ESP_FAIL;
    }
    ret = esp_codec_dev_set_out_vol(s_codec, AUDIO_VOLUME);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "set_out_vol failed: %d", ret);
    }
    int vol = -1;
    esp_codec_dev_get_out_vol(s_codec, &vol);
    ESP_LOGI(TAG, "ES8389 DAC open OK, sample_rate=%d bits=%d ch=%d vol=%d (PA GPIO42 enabled)",
             fs.sample_rate, fs.bits_per_sample, fs.channel, vol);

    s_beep_queue = xQueueCreate(4, sizeof(float));
    if (!s_beep_queue) {
        ESP_LOGE(TAG, "create beep queue failed");
        return ESP_ERR_NO_MEM;
    }
    BaseType_t ok = xTaskCreatePinnedToCore(audio_play_task, "audio_play", 4096, s_codec,
                                            AUDIO_TASK_PRIO, NULL, AUDIO_TASK_CORE);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "create audio_play task failed");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== JC1060F570C Phase 2 v6: 16kHz audio + NOISE DIAG (silence / tone / scale) ===");

    ESP_ERROR_CHECK(esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_DISPLAY_LCD));
    esp_err_t ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_LCD_TOUCH);
    ESP_LOGI(TAG, "lcd_touch init: %s", esp_err_to_name(ret));
    ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_LCD_BRIGHTNESS);
    ESP_LOGI(TAG, "lcd_brightness init: %s", esp_err_to_name(ret));

    dev_lcd_touch_handles_t *th = NULL;
    if (esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_LCD_TOUCH, (void **)&th) == ESP_OK && th) {
        dump_gt911_config(th->touch_handle);
    }

    ret = audio_init();
    ESP_LOGI(TAG, "audio_init: %s", esp_err_to_name(ret));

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
#else
        ESP_LOGE(TAG, "RGB support not enabled");
        return;
#endif
    } else {
        ESP_LOGE(TAG, "Unexpected LCD sub_type: %s", lcd_cfg->sub_type);
        return;
    }
    ESP_LOGI(TAG, "Register RGB display %dx%d", lcd_cfg->lcd_width, lcd_cfg->lcd_height);
    lv_display_t *disp = esp_lv_adapter_register_display(&disp_cfg);
    if (!disp) {
        ESP_LOGE(TAG, "Failed to register display");
        return;
    }
    esp_err_t pclk_ret = esp_lcd_rgb_panel_set_pclk(lcd_handles->panel_handle, LCD_PCLK_HZ);
    ESP_LOGI(TAG, "Set RGB PCLK to %d Hz: %s", LCD_PCLK_HZ, esp_err_to_name(pclk_ret));

    dump_display_diagnostics(disp, lcd_handles, lcd_cfg);

#ifdef CONFIG_ESP_BOARD_DEV_LCD_TOUCH_SUPPORT
    void *touch_handle = NULL;
    if (esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_LCD_TOUCH, &touch_handle) == ESP_OK && touch_handle) {
        dev_lcd_touch_handles_t *touch_h = (dev_lcd_touch_handles_t *)touch_handle;
        const esp_lv_adapter_touch_config_t tcfg = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, touch_h->touch_handle);
        if (esp_lv_adapter_register_touch(&tcfg)) {
            ESP_LOGI(TAG, "GT911 touch input registered");
        } else {
            ESP_LOGW(TAG, "Failed to register touch input");
        }
    }
#endif

    ESP_ERROR_CHECK(esp_lv_adapter_start());
    create_ui();
    ESP_LOGI(TAG, "Phase 2 diagnostic UI ready.");
}
