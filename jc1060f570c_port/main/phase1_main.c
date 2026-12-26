/*
 * Phase 1 (亮屏 + 全屏触摸验证): JC1060F570C - ESP32-S31, 1024x600 RGB, GT911, LEDC backlight
 *
 * 验证目标:
 *   1. 1024x600 RGB 屏 (JD9165 / generic_rgb) 正常显示 LVGL 界面
 *   2. GT911 电容触摸 (I2C 0x5D) 全屏范围响应, 实时显示触摸坐标与边界统计
 *   3. LCD 背光 (LEDC GPIO52) 通过板级管理器点亮并可调
 *
 * 基于 esp_board_manager + guition/guition_boards(jc1060f570c) + esp_lvgl_adapter
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lv_adapter.h"
#include "lvgl.h"
#include "esp_board_manager_includes.h"

static const char *TAG = "PHASE1";

static lv_obj_t *s_coord_label = NULL;
static lv_obj_t *s_range_label = NULL;
static lv_obj_t *s_touch_dot = NULL;
static uint32_t s_touch_count = 0;
static int s_min_x = 1024, s_max_x = 0, s_min_y = 600, s_max_y = 0;

static void ui_lock(void)   { esp_lv_adapter_lock(-1); }
static void ui_unlock(void) { esp_lv_adapter_unlock(); }

/* 打印 GT911 配置寄存器, 核对芯片上报坐标范围是否与 1024x600 一致 */
static void dump_gt911_config(esp_lcd_touch_handle_t tp)
{
    uint8_t cfg[8] = {0};
    /* GT911 配置寄存器基址 0x8047:
     *   +0 version, +1/+2 X_OUTPUT_RES_MAX(LE), +3/+4 Y_OUTPUT_RES_MAX(LE),
     *   +5 touch_number, +6 module_switch1 */
    esp_err_t ret = esp_lcd_panel_io_rx_param(tp->io, 0x8047, cfg, sizeof(cfg));
    if (ret == ESP_OK) {
        uint16_t x_res = (uint16_t)cfg[1] | ((uint16_t)cfg[2] << 8);
        uint16_t y_res = (uint16_t)cfg[3] | ((uint16_t)cfg[4] << 8);
        ESP_LOGI(TAG, "GT911 cfg: ver=0x%02X X_RES=%u Y_RES=%u touch_num=%u switch1=0x%02X",
                 cfg[0], x_res, y_res, cfg[5], cfg[6]);
    } else {
        ESP_LOGW(TAG, "GT911 cfg read failed: %s", esp_err_to_name(ret));
    }
}

/* 全屏触摸事件回调: 任意坐标均打印并显示 */
static void touch_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_PRESSED && code != LV_EVENT_PRESSING) {
        return;
    }
    lv_indev_t *indev = lv_event_get_indev(e);
    if (!indev) {
        return;
    }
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
    ESP_LOGI(TAG, "Touch (%d, %d) count=%lu", (int)p.x, (int)p.y, (unsigned long)s_touch_count);
}

static void create_ui(void)
{
    ui_lock();
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101828), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    /* 让整个屏幕可点击并接收触摸事件, 覆盖上下左右全部边缘 */
    lv_obj_set_clickable(scr, true);
    lv_obj_add_event_cb(scr, touch_event_cb, LV_EVENT_ALL, NULL);

    /* 顶部 / 底部边缘标记条, 便于验证极边缘触摸 */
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

    /* 顶部标题 */
    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "JC1060F570C  Phase 1");
    lv_obj_set_style_text_color(title, lv_color_hex(0x4F9CF9), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 30);

    lv_obj_t *sub = lv_label_create(scr);
    lv_label_set_text(sub, "ESP32-S31 | 1024x600 RGB | GT911 Full-Screen Touch");
    lv_obj_set_style_text_color(sub, lv_color_hex(0xA0AEC0), 0);
    lv_obj_set_style_text_font(sub, &lv_font_montserrat_16, 0);
    lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, 76);

    /* 中间色块，用于目视确认 RGB 无色偏/花屏 (不拦截触摸) */
    lv_obj_t *panel = lv_obj_create(scr);
    lv_obj_set_size(panel, 600, 240);
    lv_obj_center(panel);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0x1F9D55), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(panel, 4, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0x38B2AC), 0);
    lv_obj_set_style_radius(panel, 20, 0);
    lv_obj_set_clickable(panel, false);

    lv_obj_t *pt = lv_label_create(panel);
    lv_label_set_text(pt, "Touch ANYWHERE on screen");
    lv_obj_set_style_text_color(pt, lv_color_white(), 0);
    lv_obj_set_style_text_font(pt, &lv_font_montserrat_20, 0);
    lv_obj_center(pt);

    /* 触摸坐标状态栏 */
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

    /* 跟随触点的小圆点 */
    s_touch_dot = lv_obj_create(scr);
    lv_obj_set_size(s_touch_dot, 20, 20);
    lv_obj_set_style_radius(s_touch_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_touch_dot, lv_color_hex(0xFC8181), 0);
    lv_obj_set_style_border_width(s_touch_dot, 0, 0);
    lv_obj_set_clickable(s_touch_dot, false);
    lv_obj_set_hidden(s_touch_dot, true);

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

void app_main(void)
{
    ESP_LOGI(TAG, "=== JC1060F570C Phase 1: RGB + GT911 Full-Screen + Backlight ===");

    /* 1. 通过板级管理器初始化显示、触摸、背光 */
    ESP_ERROR_CHECK(esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_DISPLAY_LCD));
    esp_err_t ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_LCD_TOUCH);
    ESP_LOGI(TAG, "lcd_touch init: %s", esp_err_to_name(ret));
    ret = esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_LCD_BRIGHTNESS);
    ESP_LOGI(TAG, "lcd_brightness init: %s", esp_err_to_name(ret));

    dev_lcd_touch_handles_t *th = NULL;
    if (esp_board_manager_get_device_handle(ESP_BOARD_DEVICE_NAME_LCD_TOUCH, (void **)&th) == ESP_OK && th) {
        dump_gt911_config(th->touch_handle);
    }

    /* 2. 初始化 LVGL adapter */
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

    /* 3. 注册 GT911 触摸输入 */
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

    /* 4. 启动 LVGL 并绘制界面 */
    ESP_ERROR_CHECK(esp_lv_adapter_start());
    create_ui();
    ESP_LOGI(TAG, "Phase 1 UI ready. Touch the screen to test GT911.");
}
