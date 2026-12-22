#pragma once

#include "esp_err.h"
#include "esp_gap_ble_api.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Called from a worker task with one readable drone report (ASCII, newline terminated).
 * The pointer is valid only for the duration of the call.
 */
typedef void (*bsp_drone_text_cb_t)(const char *text);

void bsp_drone_scan_set_text_cb(bsp_drone_text_cb_t cb);

/**
 * Ask for the scan to run. Starts and stops on a background task so the key
 * handler is not blocked, and retries if the controller rejects the first attempt.
 */
void bsp_drone_scan_set_enabled(bool enabled);

/**
 * Passive Bluetooth 5 extended scan (1M and coded PHY), same shape as the
 * bleprph drone scanner. Safe to call when BLE HID already owns the stack.
 */
esp_err_t bsp_drone_scan_start(void);

/** Stop the scan. Releases the controller only if this module started it. */
void bsp_drone_scan_stop(void);

bool bsp_drone_scan_is_active(void);

/**
 * Stop the radio while a HID report is typed, then let the control task
 * start it again. A no-op when called from the control task itself.
 */
void bsp_drone_scan_pause_for_typing(void);
void bsp_drone_scan_resume_after_typing(void);

/** Forward GAP events here from the shared Bluedroid callback. */
void bsp_drone_scan_handle_gap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);

#ifdef __cplusplus
}
#endif
