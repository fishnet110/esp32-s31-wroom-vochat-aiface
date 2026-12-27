/*
 * WiFi provisioning (SoftAP + captive portal) for Phase 4 chat UI.
 *
 * Boot flow (called from phase4_main after the display is up):
 *   1. wifi_sta_connect_from_nvs() joins the home AP using credentials stored
 *      in NVS ("wifi_creds": ssid/pass).
 *   2. If no creds / cannot connect -> provisioning_enter() starts an OPEN
 *      SoftAP "Xiaozhi-XXXX", an HTTP config page at http://192.168.4.1 and a
 *      DNS redirect so phones auto-open the page. The page collects WiFi
 *      credentials PLUS the xiaozhi server address (ws://... direct or
 *      http(s)://... OTA endpoint) and an optional access token. On submit,
 *      everything is saved to NVS and the chip reboots into station mode.
 *
 * NVS layout:
 *   "wifi_creds": ssid, pass
 *   "app_cfg":    server_url, token   (server_url -> see phase4_main boot logic;
 *                                      ota_url is derived from it at boot)
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Join the stored AP. Returns ESP_OK on GOT_IP within timeout_ms, else ESP_FAIL. */
esp_err_t wifi_sta_connect_from_nvs(int timeout_ms);

/** Start SoftAP + captive portal; blocks until credentials are submitted,
 *  shows a confirmation screen and reboots. Never returns. */
void provisioning_enter(void);

/** Hide the provisioning overlay (top layer) so the chat UI underneath shows. */
void provisioning_hide_screen(void);

#ifdef __cplusplus
}
#endif