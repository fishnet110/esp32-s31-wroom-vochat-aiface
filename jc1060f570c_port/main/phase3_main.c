/*
 * Phase 3 (对话基础): JC1060F570C - ESP32-S31
 *   - 继承 Phase 1/2: 1024x600 RGB + GT911 全屏触摸 + LEDC 背光 + 16kHz 静音播放
 *   - 新增麦克风录音 + 录音回放验证:
 *     MIC1/MIC2 (MSM381A3729H9CP 模拟 MEMS 麦, 差分) -> ES8389 ADC (I2C 0x20)
 *     -> I2S TDM 16kHz/16bit/2ch RX (BCLK=54, WS=47, DIN=16)
 *     -> esp_codec_dev_read() -> 实时 L/R 电平表 -> 录音(动态时长) -> 自动回放 ES8389 DAC
 *     -> NS4150 (PA GPIO42) -> 编号 3 喇叭接口 (J3)
 *   - 实时回环会啸叫 (喇叭声被麦拾取形成正反馈, 无 AEC 必然自激),
 *     故采用 录音->回放 半双工: 点屏幕录音(动态时长), 自动回放; 回放期间采集数据不进缓冲,
 *     物理切断正反馈, 不可能啸叫. 回放前对整段录音做整体增益补偿.
 *
 * 设计要点:
 *   - audio_dac (TX) 与 audio_adc (RX) 同为 I2S_NUM_0, 由 esp_codec_dev 2.0
 *     的双实例端口协商机制统一时钟; 两者都 open 16kHz/16bit/2ch, 与阶段二一致
 *     (16kHz 是消除 no_mclk 噪声的关键, 也是 esp-sr AFE 原生速率).
 *   - 麦克风增益必须在 esp_codec_dev_open() 之后调用 esp_codec_dev_set_in_gain()
 *     才生效 (open 前调用会被 ES8389 驱动静默忽略).
 *   - 录音回放半双工: 点屏幕开始录音(动态时长), 自动回放; 回放期间采集数据不进缓冲,
 *     物理切断正反馈, 不会啸叫; 回放前对整段录音做整体增益补偿.
 *   - 音频任务绝不调用 LVGL API, 只写 volatile 状态, 由 LVGL timer 轮询刷新,
 *     杜绝等 LVGL 锁导致 I2S DMA underflow.
 *
 * 基于 esp_board_manager + guition/guition_boards(jc1060f570c) + esp_lvgl_adapter + esp_codec_dev
 *
 * v7 修复 (2026-12-26 代码审查):
 *   1. [严重] 录音/回放缓冲指针缩放越界: s_rec_buf 为 int16_t*, 却按字节偏移做
 *      指针加法 (s_rec_buf + s_rec_write 实际前进 2x 字节), 录到缓冲一半即开始
 *      越界写, 最多踩坏缓冲后 ~191KB 内存 (堆/TCB/中断状态) —— 即 v6 "录音时
 *      Load access fault / 内存损坏" 崩溃的根因; 回放读取同源越界.
 *      已改为 (uint8_t*) 字节级寻址.
 *   2. [中] 触摸诊断 UI 失效: s_coord_label_pending 条件写反且从未置 1,
 *      坐标/Range 标签与触摸红点从不刷新; 已改为写完置 1 由 timer 渲染.
 *
 * v7.1 文案修正 (2026-12-26):
 *   - 录音时长不再硬编码 "3s": 缓冲自适应降档 (3s->2s->1s), UI 文案与日志
 *     按运行时实际分配到的时长动态显示 (rec_actual_seconds()).
 *   - 修复 "Record buffer" 日志中 "%uz" 笔误 (此前会打印出 "2000z" 之类的串).
 */
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lv_adapter.h"
#include "lvgl.h"
#include "esp_board_manager_includes.h"

static const char *TAG = "PHASE3";

/* ============ 音频参数 (与阶段二 16kHz 静音配置一致) ============ */
#define AUDIO_SAMPLE_RATE       16000
#define AUDIO_CHANNELS          2
#define AUDIO_BITS              16
#define AUDIO_FRAME_BYTES       (AUDIO_CHANNELS * AUDIO_BITS / 8)
#define AUDIO_CHUNK_FRAMES      (AUDIO_SAMPLE_RATE / 100)  /* 10 ms = 160 帧 @16kHz */
#define AUDIO_VOLUME            70                  /* 0..100, 阶段二已验证 16kHz 干净 */
#define AUDIO_REC_GAIN          24.0f               /* dB, ES8389 MIC PGA 增益 */
#define REC_SECONDS             3                   /* 最大录音档位(秒); 实际时长取决于运行时缓冲分配, 见 rec_actual_seconds() */
#define REC_BUF_BYTES           (REC_SECONDS * AUDIO_SAMPLE_RATE * AUDIO_FRAME_BYTES)  /* 192000 B */
#define REC_PLAY_TARGET         8000                /* 回放前整体增益目标 peak */
/* 状态机: 0=IDLE(等触摸) 1=RECORDING 2=PLAYBACK */
/* 实时回环会啸叫(喇叭声被麦拾取形成正反馈, 无 AEC 必然自激),
   故改为 录音->回放 半双工: 播放时采集数据不进缓冲, 物理切断正反馈 */
#define AUDIO_TASK_CORE         1
#define AUDIO_TASK_PRIO         6
#define LCD_PCLK_HZ             24000000            /* 由 34MHz 降至 24MHz, 减轻 PSRAM 带宽压力 */

static esp_codec_dev_handle_t s_play_codec = NULL;
static esp_codec_dev_handle_t s_rec_codec  = NULL;

/* 录音回放状态机 (audio 任务内单线程驱动, volatile 供 LVGL/触摸读取) */
static int16_t *s_rec_buf = NULL;              /* 录音缓冲 (内部 RAM 或 PSRAM) */
static size_t s_rec_bytes = 0;                /* 录音缓冲实际大小 (运行时) */
static volatile uint8_t s_state = 0;          /* 0=IDLE 1=RECORDING 2=PLAYBACK */
static volatile uint32_t s_rec_write = 0;      /* 已写入字节数 */
static volatile uint32_t s_play_read = 0;      /* 已回放字节数 */
static volatile float s_rec_gain = 1.0f;       /* 回放整体增益 */
static volatile uint32_t s_rec_count = 0;      /* 完成的录音次数 */

/* 音频任务 -> LVGL 任务的无锁状态桥 (audio 任务只写, LVGL timer 只读) */
static volatile int32_t  s_peak_l = 0, s_peak_r = 0;
static volatile int32_t  s_rms_l  = 0, s_rms_r  = 0;
static volatile uint32_t s_read_ok = 0, s_read_fail = 0, s_write_fail = 0;
static volatile uint32_t s_ui_seq = 0;

/* 触摸回调 -> LVGL timer 的无锁文本桥 */
static volatile char s_coord_text[96] = {0};
static volatile char s_range_text[96] = {0};
static volatile uint8_t s_coord_label_pending = 0;
static volatile int16_t s_dot_x = 0, s_dot_y = 0;
static volatile uint8_t s_dot_show = 0;

/* ============ LVGL UI 状态 ============ */
static lv_obj_t *s_meter_l = NULL, *s_meter_r = NULL;
static lv_obj_t *s_coord_label = NULL;
static lv_obj_t *s_range_label = NULL;
static lv_obj_t *s_level_label = NULL;
static lv_obj_t *s_loop_label = NULL;
static lv_obj_t *s_touch_dot = NULL;
static uint32_t s_touch_count = 0;
static uint32_t s_ui_last_seq = 0;
static int s_min_x = 1024, s_max_x = 0, s_min_y = 600, s_max_y = 0;

/* v7.1: 实际录音时长(秒) —— 按运行时真正分配到的缓冲动态计算
   (自适应降档时可能低于 REC_SECONDS; 分配失败返回 0) */
static uint32_t rec_actual_seconds(void)
{
    return s_rec_bytes ? (uint32_t)(s_rec_bytes / (AUDIO_SAMPLE_RATE * AUDIO_FRAME_BYTES)) : 0;
}

static void ui_lock(void)   { esp_lv_adapter_lock(-1); }
static void ui_unlock(void) { esp_lv_adapter_unlock(); }

/* 在 LVGL 任务上下文中由 timer 轮询刷新电平表与状态 */
static void ui_status_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    uint32_t seq = s_ui_seq;
    if (seq == s_ui_last_seq) return;
    s_ui_last_seq = seq;

    int32_t pl = s_peak_l, pr = s_peak_r;
    int32_t rl = s_rms_l,  rr = s_rms_r;
    int pct_l = (int)(pl * 100 / 32768);
    int pct_r = (int)(pr * 100 / 32768);
    if (pct_l > 100) pct_l = 100;
    if (pct_r > 100) pct_r = 100;

    if (s_meter_l) lv_bar_set_value(s_meter_l, pct_l, LV_ANIM_OFF);
    if (s_meter_r) lv_bar_set_value(s_meter_r, pct_r, LV_ANIM_OFF);

    if (s_level_label) {
        char buf[96];
        snprintf(buf, sizeof(buf), "L peak %5ld / rms %5ld    R peak %5ld / rms %5ld",
                 (long)pl, (long)rl, (long)pr, (long)rr);
        lv_label_set_text(s_level_label, buf);
    }
    if (s_loop_label) {
        char buf[96];
        const char *stn = s_state == 0 ? "IDLE - tap to record" :
                          s_state == 1 ? "RECORDING..." : "PLAYBACK...";
        snprintf(buf, sizeof(buf), "%s (#%lu)  OK=%lu FAIL=%lu/%lu",
                 stn, (unsigned long)s_rec_count,
                 (unsigned long)s_read_ok, (unsigned long)s_read_fail,
                 (unsigned long)s_write_fail);
        lv_label_set_text(s_loop_label, buf);
    }

    /* 渲染触摸回调写入的文本/红点 (无锁桥) */
    if (s_coord_label_pending) {
        s_coord_label_pending = 0;
        if (s_coord_label) lv_label_set_text(s_coord_label, (const char *)s_coord_text);
        if (s_range_label) lv_label_set_text(s_range_label, (const char *)s_range_text);
    }
    if (s_dot_show && s_touch_dot) {
        s_dot_show = 0;
        lv_obj_set_pos(s_touch_dot, s_dot_x, s_dot_y);
        lv_obj_set_hidden(s_touch_dot, false);
    }
}

/* 诊断: 读回 ES8389 ADC/PGA/模拟寄存器, 便于区分接线/偏置/静音问题 */
static void dump_es8389_adc_regs(esp_codec_dev_handle_t codec)
{
    static const int regs[] = {0x20, 0x21, 0x22, 0x23, 0x24, 0x25,
                               0x61, 0x62, 0x63, 0x64, 0x71, 0x72, 0x73};
    char buf[220];
    int off = 0;
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        int v = -1;
        esp_codec_dev_read_reg(codec, regs[i], &v);
        off += snprintf(buf + off, sizeof(buf) - off, "0x%02x=%02x ",
                        regs[i], v < 0 ? 0xFF : (unsigned)(v & 0xFF));
    }
    ESP_LOGI(TAG, "ES8389 ADC regs: %s", buf);
}

/* 录音 + 回放任务: 绝不触碰 LVGL / ui_lock() */
static void audio_record_task(void *arg)
{
    (void)arg;
    /* 静态缓冲: 不占任务栈, 避免 4096 栈溢出踩坏内存 (v3 崩溃根因) */
    static int16_t buf[AUDIO_CHUNK_FRAMES * AUDIO_CHANNELS];
    static int16_t play_tmp[AUDIO_CHUNK_FRAMES * AUDIO_CHANNELS];
    const size_t bytes = sizeof(buf);
    uint32_t last_hb = 0;

    ESP_LOGI(TAG, "Audio record/playback task started (core %d, prio %d), %d Hz / %d-bit / %d ch",
             AUDIO_TASK_CORE, AUDIO_TASK_PRIO, AUDIO_SAMPLE_RATE, AUDIO_BITS, AUDIO_CHANNELS);
    /* v7.1: 本任务启动早于缓冲分配, 此处不打印时长(避免竞态); 实际时长见分配日志与 UI */
    ESP_LOGI(TAG, "Mic gain=%.1f dB, out vol=%d, record -> auto playback loop (tap to start)",
             AUDIO_REC_GAIN, AUDIO_VOLUME);

    /* 首块丢弃: ADC 刚启动时数据未稳定 */
    esp_codec_dev_read(s_rec_codec, buf, bytes);

    while (1) {
        int ret = esp_codec_dev_read(s_rec_codec, buf, bytes);
        if (ret != ESP_CODEC_DEV_OK) {
            if (++s_read_fail % 20 == 1) {
                ESP_LOGW(TAG, "codec read failed: %d (count=%lu)",
                         ret, (unsigned long)s_read_fail);
            }
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        s_read_ok++;

        /* 电平统计始终执行 (UI 用) */
        int32_t peak_l = 0, peak_r = 0;
        int64_t energy_l = 0, energy_r = 0;
        for (int i = 0; i < AUDIO_CHUNK_FRAMES; i++) {
            int32_t l = buf[i * 2 + 0];
            int32_t r = buf[i * 2 + 1];
            int32_t al = l < 0 ? -l : l;
            int32_t ar = r < 0 ? -r : r;
            if (al > peak_l) peak_l = al;
            if (ar > peak_r) peak_r = ar;
            energy_l += (int64_t)l * l;
            energy_r += (int64_t)r * r;
        }
        s_peak_l = peak_l;
        s_peak_r = peak_r;
        /* 整数近似 RMS: 避免软浮点 sqrt 占栈/耗时 */
        s_rms_l = (int32_t)((energy_l / AUDIO_CHUNK_FRAMES) >> 4);
        s_rms_r = (int32_t)((energy_r / AUDIO_CHUNK_FRAMES) >> 4);
        s_ui_seq++;

        uint8_t st = s_state;
        if (st == 1) {
            if (!s_rec_buf || s_rec_bytes == 0) {
                s_state = 0;
                ESP_LOGE(TAG, "[REC] buffer missing, back to IDLE");
            } else {
            /* ---- RECORDING: 采集数据写入录音缓冲 ---- */
            if (s_rec_write == 0) {
                ESP_LOGI(TAG, "[REC] enter: buffer=%u B, chunk=%u B", (unsigned)s_rec_bytes, (unsigned)bytes);
            }
            size_t to_copy = bytes;
            if (s_rec_write + to_copy > s_rec_bytes) {
                to_copy = s_rec_bytes - s_rec_write;
            }
            /* v7 修复: s_rec_buf 是 int16_t*, 直接 + 字节偏移会按 2 倍步长越界,
               必须转成 uint8_t* 做字节级寻址 (原写法录到一半缓冲即开始踩内存) */
            memcpy((uint8_t *)s_rec_buf + s_rec_write, buf, to_copy);
            s_rec_write += to_copy;
            if (s_rec_write >= s_rec_bytes) {
                /* 录满: 统计整体 peak, 计算回放增益 (太轻则整体放大) */
                int32_t gpeak = 0;
                for (size_t i = 0; i < s_rec_bytes / 2; i++) {
                    int32_t v = s_rec_buf[i] < 0 ? -s_rec_buf[i] : s_rec_buf[i];
                    if (v > gpeak) gpeak = v;
                }
                if (gpeak > 0 && gpeak < REC_PLAY_TARGET) {
                    s_rec_gain = (float)REC_PLAY_TARGET / gpeak;
                } else {
                    s_rec_gain = 1.0f;
                }
                s_play_read = 0;
                s_state = 2;
                ESP_LOGI(TAG, "[REC] full (%lu B), peak=%ld, gain=%.2f -> PLAY",
                         (unsigned long)s_rec_write, (long)gpeak, s_rec_gain);
            }
            }
        } else if (st == 2) {
            /* ---- PLAYBACK: 从缓冲回放, 采集数据丢弃 (切断正反馈) ---- */
            size_t to_read = bytes;
            if (s_play_read + to_read > s_rec_bytes) {
                to_read = s_rec_bytes - s_play_read;
            }
            /* v7 修复: 同上, 字节级寻址 */
            memcpy(play_tmp, (const uint8_t *)s_rec_buf + s_play_read, to_read);
            for (size_t i = 0; i < to_read / 2; i++) {
                int32_t v = (int32_t)(play_tmp[i] * s_rec_gain);
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                play_tmp[i] = (int16_t)v;
            }
            int wret = esp_codec_dev_write(s_play_codec, play_tmp, to_read);
            if (wret != ESP_CODEC_DEV_OK && ++s_write_fail % 20 == 1) {
                ESP_LOGW(TAG, "playback write failed: %d (count=%lu)",
                         wret, (unsigned long)s_write_fail);
            }
            s_play_read += to_read;
            if (s_play_read >= s_rec_bytes) {
                s_rec_count++;
                s_state = 0;
                ESP_LOGI(TAG, "[PLAY] done (#%lu) -> IDLE", (unsigned long)s_rec_count);
            }
        }
        /* st == 0 (IDLE): 采集数据丢弃, 等待触摸开始录音 */

        uint32_t now = pdTICKS_TO_MS(xTaskGetTickCount());
        if (now - last_hb >= 1000) {
            last_hb = now;
            const char *stn = s_state == 0 ? "IDLE" : s_state == 1 ? "REC" : "PLAY";
            ESP_LOGI(TAG, "MIC L peak=%ld rms=%ld  R peak=%ld rms=%ld  read=%lu fail=%lu/%lu state=%s",
                     (long)s_peak_l, (long)s_rms_l, (long)s_peak_r, (long)s_rms_r,
                     (unsigned long)s_read_ok, (unsigned long)s_read_fail,
                     (unsigned long)s_write_fail, stn);
        }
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
    } else {
        ESP_LOGW(TAG, "GT911 cfg read failed: %s", esp_err_to_name(ret));
    }
    return ret;
}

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

    if (code == LV_EVENT_PRESSED && s_state == 0) {
        s_rec_write = 0;
        s_state = 1;
        ESP_LOGI(TAG, "Tap -> start recording %lu s", (unsigned long)rec_actual_seconds());
    }

    /* 无锁: 只写 volatile 状态, 由 LVGL timer 统一渲染 (避免回调路径持锁) */
    /* v7 修复: 原条件写反 (pending 永远为 0, 文本/红点从不更新), 改为写完置 1 通知 timer */
    {
        char buf[96];
        snprintf(buf, sizeof(buf), "X: %4d   Y: %4d   Count: %lu",
                 (int)p.x, (int)p.y, (unsigned long)++s_touch_count);
        char rbuf[96];
        snprintf(rbuf, sizeof(rbuf), "Range X[%d..%d]  Y[%d..%d]",
                 s_min_x, s_max_x, s_min_y, s_max_y);
        memcpy((void *)s_coord_text, buf, sizeof(buf));
        memcpy((void *)s_range_text, rbuf, sizeof(rbuf));
        if (s_touch_dot) {
            s_dot_x = p.x - 10;
            s_dot_y = p.y - 10;
            s_dot_show = 1;
        }
        s_coord_label_pending = 1;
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
    lv_label_set_text(title, "JC1060F570C  Phase 3 - Mic Record/Play");
    lv_obj_set_style_text_color(title, lv_color_hex(0x4F9CF9), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 24);

    lv_obj_t *sub = lv_label_create(scr);
    {   /* v7.1: 动态显示实际录音时长 (record_buffer_alloc 先于 create_ui, 此处 s_rec_bytes 已定) */
        char buf[128];
        snprintf(buf, sizeof(buf), "MSM381 mic -> ES8389 ADC -> I2S TDM 16kHz | tap to record %us",
                 (unsigned)rec_actual_seconds());
        lv_label_set_text(sub, buf);
    }
    lv_obj_set_style_text_color(sub, lv_color_hex(0xA0AEC0), 0);
    lv_obj_set_style_text_font(sub, &lv_font_montserrat_16, 0);
    lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, 64);

    lv_obj_t *panel = lv_obj_create(scr);
    lv_obj_set_size(panel, 760, 280);
    lv_obj_center(panel);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0x1F9D55), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(panel, 4, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0x38B2AC), 0);
    lv_obj_set_style_radius(panel, 20, 0);
    lv_obj_set_clickable(panel, false);

    lv_obj_t *lbl_l = lv_label_create(panel);
    lv_label_set_text(lbl_l, "MIC L");
    lv_obj_set_style_text_color(lbl_l, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_l, &lv_font_montserrat_20, 0);
    lv_obj_align(lbl_l, LV_ALIGN_TOP_LEFT, 20, 20);

    s_meter_l = lv_bar_create(panel);
    lv_obj_set_size(s_meter_l, 640, 26);
    lv_obj_align(s_meter_l, LV_ALIGN_TOP_LEFT, 100, 20);
    lv_obj_set_style_bg_color(s_meter_l, lv_color_hex(0x276749), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_meter_l, lv_color_hex(0xF6E05E), LV_PART_INDICATOR);
    lv_bar_set_range(s_meter_l, 0, 100);
    lv_bar_set_value(s_meter_l, 0, LV_ANIM_OFF);

    lv_obj_t *lbl_r = lv_label_create(panel);
    lv_label_set_text(lbl_r, "MIC R");
    lv_obj_set_style_text_color(lbl_r, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_r, &lv_font_montserrat_20, 0);
    lv_obj_align(lbl_r, LV_ALIGN_TOP_LEFT, 20, 66);

    s_meter_r = lv_bar_create(panel);
    lv_obj_set_size(s_meter_r, 640, 26);
    lv_obj_align(s_meter_r, LV_ALIGN_TOP_LEFT, 100, 66);
    lv_obj_set_style_bg_color(s_meter_r, lv_color_hex(0x276749), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_meter_r, lv_color_hex(0xF6E05E), LV_PART_INDICATOR);
    lv_bar_set_range(s_meter_r, 0, 100);
    lv_bar_set_value(s_meter_r, 0, LV_ANIM_OFF);

    s_level_label = lv_label_create(panel);
    lv_label_set_text(s_level_label, "L peak ---- / rms ----    R peak ---- / rms ----");
    lv_obj_set_style_text_color(s_level_label, lv_color_hex(0xFEFECE), 0);
    lv_obj_set_style_text_font(s_level_label, &lv_font_montserrat_16, 0);
    lv_obj_align(s_level_label, LV_ALIGN_TOP_LEFT, 20, 120);

    s_loop_label = lv_label_create(panel);
    lv_label_set_text(s_loop_label, "IDLE - tap screen to record");
    lv_obj_set_style_text_color(s_loop_label, lv_color_white(), 0);
    lv_obj_set_style_text_font(s_loop_label, &lv_font_montserrat_16, 0);
    lv_obj_align(s_loop_label, LV_ALIGN_TOP_LEFT, 20, 160);

    lv_obj_t *hint = lv_label_create(panel);
    {   /* v7.1: 动态显示实际录音时长 */
        char buf[128];
        snprintf(buf, sizeof(buf), "Tap: record %us -> auto playback to J3 speaker (no howl)",
                 (unsigned)rec_actual_seconds());
        lv_label_set_text(hint, buf);
    }
    lv_obj_set_style_text_color(hint, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_style_text_font(hint, &lv_font_montserrat_16, 0);
    lv_obj_align(hint, LV_ALIGN_TOP_LEFT, 20, 210);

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
    esp_codec_dev_sample_info_t fs = {
        .sample_rate = AUDIO_SAMPLE_RATE,
        .bits_per_sample = AUDIO_BITS,
        .channel = AUDIO_CHANNELS,
        .channel_mask = BIT(0) | BIT(1),
        .mclk_multiple = 0,
    };

    /* 1) 播放设备 (audio_dac: ES8389 DAC -> NS4150 PA GPIO42 -> J3) */
    esp_err_t ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_AUDIO_DAC);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "audio_dac init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    dev_audio_codec_handles_t *dac_h = NULL;
    ret = esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_AUDIO_DAC, (void **)&dac_h);
    if (ret != ESP_OK || !dac_h || !dac_h->codec_dev) {
        ESP_LOGE(TAG, "get audio_dac handle failed: %s", esp_err_to_name(ret));
        return ESP_FAIL;
    }
    s_play_codec = dac_h->codec_dev;
    ret = esp_codec_dev_open(s_play_codec, &fs);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "play codec open failed: %d", ret);
        return ESP_FAIL;
    }
    esp_codec_dev_set_out_vol(s_play_codec, AUDIO_VOLUME);
    int vol = -1;
    esp_codec_dev_get_out_vol(s_play_codec, &vol);
    ESP_LOGI(TAG, "ES8389 DAC open OK, %d Hz vol=%d (PA GPIO42 enabled)",
             fs.sample_rate, vol);

    /* 2) 录音设备 (audio_adc: MSM381 mic -> ES8389 ADC -> I2S TDM RX) */
    ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_AUDIO_ADC);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "audio_adc init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    dev_audio_codec_handles_t *adc_h = NULL;
    ret = esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_AUDIO_ADC, (void **)&adc_h);
    if (ret != ESP_OK || !adc_h || !adc_h->codec_dev) {
        ESP_LOGE(TAG, "get audio_adc handle failed: %s", esp_err_to_name(ret));
        return ESP_FAIL;
    }
    s_rec_codec = adc_h->codec_dev;
    ret = esp_codec_dev_open(s_rec_codec, &fs);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "record codec open failed: %d", ret);
        return ESP_FAIL;
    }
    /* 增益必须在 open 之后设置, 否则 ES8389 驱动静默忽略 */
    ret = esp_codec_dev_set_in_gain(s_rec_codec, AUDIO_REC_GAIN);
    float gain = -1.0f;
    esp_codec_dev_get_in_gain(s_rec_codec, &gain);
    ESP_LOGI(TAG, "ES8389 ADC open OK, %d Hz in_gain=%.1f dB (set_in_gain=%s)",
             fs.sample_rate, gain, esp_err_to_name(ret));
    dump_es8389_adc_regs(s_rec_codec);

    BaseType_t ok = xTaskCreatePinnedToCore(audio_record_task, "audio_rp", 12288, NULL,
                                            AUDIO_TASK_PRIO, NULL, AUDIO_TASK_CORE);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "create audio_lb task failed");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* v6: 录音缓冲自适应分配 — 必须在 LVGL 显示注册之后调用,
   优先内部 RAM (3s→2s→1s 逐级降档), PSRAM 最后手段.
   内部 RAM 优先是为了避免 PSRAM 写入与 RGB DMA 争抢 MSPI 总线
   (v3/v4 崩溃的疑似根因), 同时保证 LVGL 的 100KB 绘制缓冲优先拿到内存 */
static void record_buffer_alloc(void)
{
    const size_t sizes[] = {
        REC_SECONDS * AUDIO_SAMPLE_RATE * AUDIO_FRAME_BYTES,          /* 3s = 192KB */
        2 * AUDIO_SAMPLE_RATE * AUDIO_FRAME_BYTES,                    /* 2s = 128KB */
        1 * AUDIO_SAMPLE_RATE * AUDIO_FRAME_BYTES,                    /* 1s = 64KB  */
    };
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        s_rec_buf = heap_caps_malloc(sizes[i], MALLOC_CAP_INTERNAL);
        if (s_rec_buf) {
            s_rec_bytes = sizes[i];
            ESP_LOGI(TAG, "Record buffer: %u B in INTERNAL RAM (%u s)",
                     (unsigned)s_rec_bytes, (unsigned)rec_actual_seconds());
            return;
        }
    }
    /* 内部 RAM 全部不够才用 PSRAM */
    s_rec_buf = heap_caps_malloc(REC_BUF_BYTES, MALLOC_CAP_SPIRAM);
    if (s_rec_buf) {
        s_rec_bytes = REC_BUF_BYTES;
        ESP_LOGW(TAG, "Record buffer: %u B in PSRAM (%u s, internal RAM exhausted)",
                 (unsigned)s_rec_bytes, (unsigned)rec_actual_seconds());
    } else {
        ESP_LOGE(TAG, "Record buffer alloc failed entirely");
        s_rec_bytes = 0;
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== JC1060F570C Phase 3 v7.1: dynamic rec-duration text + log format fix (16kHz) ===");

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

    /* v6: LVGL 已拿到内部 RAM, 现在再分配录音缓冲 (自适应降级) */
    record_buffer_alloc();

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
    ESP_LOGI(TAG, "Phase 3 UI ready. Tap screen to record %us, auto playback to J3.",
             (unsigned)rec_actual_seconds());
}
