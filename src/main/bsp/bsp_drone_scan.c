/**
 * Bluetooth 5 extended-scan listener for OpenDroneID / DJI Remote ID.
 * Scan timing matches bleprph: passive, 50 ms interval, 30 ms window, 1M and coded PHY.
 * Decode is the same AD walk (legacy ODID, embedded location, DJI long service data).
 */

#include "sdkconfig.h"

#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif
#ifndef BLE_50_FEATURE_SUPPORT
#define BLE_50_FEATURE_SUPPORT 1
#endif

#include "bsp_drone_scan.h"

#include "bsp_blehid.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static const char *TAG = "drone_scan";

/* ESP32-C61 builds components/bt/controller/esp32c6/bt.c. That file enables
 * address duplicate filtering at controller init and never honors the HCI
 * Filter_Duplicates bit. Refresh period 0 keeps each address until scan stops,
 * so a Ruko (stable address) is delivered once and then disappears. */
extern int ble_vhci_disc_duplicate_mode_disable(int mode);
extern int ble_vhci_disc_duplicate_set_period_refresh_time(int refresh_period_time);

#define SCAN_ITVL_50MS 80 /* N * 0.625 ms */
#define SCAN_WIN_30MS  48

#define MAX_TRACK          8
#define TEXT_MAX           320
#define ADV_QUEUE_LEN      6
#define SAME_TEXT_HOLD_US  3000000LL
#define UPDATE_HOLD_US     800000LL
#define DJI_UNIX_EPOCH     1546300800
#define UNIX_MIN_OK        1577836800 /* 2020-01-01 */
#define UNIX_MAX_OK        2000000000
#define LOC_TTL_US         120000000LL
#define DJI_LONG_MIN       47
#define ODID_UUID_LSB      0xFA
#define ODID_UUID_MSB      0xFF
#define EXT_UUID_LSB       0xF3
#define EXT_UUID_MSB       0xFE
#define ODID_MSG_SYSTEM    4
#define ODID_INV_SPEED     255.0f

typedef struct {
    uint8_t mac[6];
    int8_t rssi;
    uint8_t len;
    uint8_t data_status;
    uint8_t data[251];
} adv_item_t;

typedef struct {
    uint8_t mac[6];
    uint8_t uas_id[20];
    int valid;
} uas_cache_t;

typedef struct {
    uint8_t mac[6];
    float lat;
    float lon;
    float alt;
    time_t unix_t;
    int have_loc;
    int64_t updated_us;
} loc_cache_t;

typedef struct {
    float lat;
    float lon;
    float alt;
    float baro;
    float plat;
    float plon;
    float palt;
    float speed_mps;
    float track_deg;
    time_t unix_t;
    uint8_t uas_id[20];
    int have_uas_id;
    int have_operator;
    int have_baro;
    int have_speed;
    int have_track;
} drone_info_t;

typedef struct {
    uint8_t mac[6];
    int64_t last_us;
    char text[TEXT_MAX];
    int used;
} track_t;

static bsp_drone_text_cb_t s_text_cb = NULL;
static QueueHandle_t s_adv_q = NULL;
static SemaphoreHandle_t s_lock = NULL;
static SemaphoreHandle_t s_done = NULL;
static TaskHandle_t s_worker = NULL;
static volatile bool s_listen = false;
static volatile bool s_user_wants_scan = false;
static volatile bool s_tx_hold = false;
static bool s_announced = false;
static bool s_scanning = false;
static bool s_own_stack = false;
static bool s_paused_adv = false;
static esp_bt_status_t s_last_status = ESP_BT_STATUS_SUCCESS;
static TaskHandle_t s_ctrl_task = NULL;

static uas_cache_t s_uas[MAX_TRACK];
static int s_uas_count = 0;
static loc_cache_t s_loc[MAX_TRACK];
static int s_loc_count = 0;
static track_t s_track[MAX_TRACK];

static volatile uint32_t s_rx;
static volatile uint32_t s_like;
static volatile uint32_t s_noloc;
static volatile uint32_t s_held;
static volatile uint32_t s_emit;
static volatile uint32_t s_qdrop;
static volatile uint32_t s_idle_drop;
static volatile int8_t s_last_rssi;
static volatile uint8_t s_last_len;
static volatile uint8_t s_last_data_status;
static volatile uint8_t s_last_mac[6];
static int s_dup_opened = 0;

static esp_ble_ext_scan_cfg_t s_phy_cfg = {
    .scan_type = BLE_SCAN_TYPE_PASSIVE,
    .scan_interval = SCAN_ITVL_50MS,
    .scan_window = SCAN_WIN_30MS,
};

static void cache_reset(void)
{
    memset(s_uas, 0, sizeof(s_uas));
    memset(s_loc, 0, sizeof(s_loc));
    memset(s_track, 0, sizeof(s_track));
    s_uas_count = 0;
    s_loc_count = 0;
}

static int ensure_sync(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            return -1;
        }
    }
    if (s_done == NULL) {
        s_done = xSemaphoreCreateBinary();
        if (s_done == NULL) {
            return -1;
        }
    }
    if (s_adv_q == NULL) {
        s_adv_q = xQueueCreate(ADV_QUEUE_LEN, sizeof(adv_item_t));
        if (s_adv_q == NULL) {
            return -1;
        }
    }
    return 0;
}

static void drain_done(void)
{
    while (xSemaphoreTake(s_done, 0) == pdTRUE) {
    }
}

static int wait_done(void)
{
    if (xSemaphoreTake(s_done, pdMS_TO_TICKS(1500)) != pdTRUE) {
        ESP_LOGW(TAG, "BLE scan command timed out");
        return -1;
    }
    return (s_last_status == ESP_BT_STATUS_SUCCESS) ? 0 : -1;
}

static void stack_down(void)
{
    if (!s_own_stack) {
        return;
    }
    esp_bluedroid_disable();
    esp_bluedroid_deinit();
    esp_bt_controller_disable();
    esp_bt_controller_deinit();
    s_own_stack = false;
}

static int stack_up(void)
{
    esp_err_t ret;
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();

    if (bsp_blehid_is_initialized()) {
        return 0;
    }
    if (s_own_stack) {
        return 0;
    }

    ret = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "controller mem release failed: %s", esp_err_to_name(ret));
        return -1;
    }
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "controller init failed: %s", esp_err_to_name(ret));
        return -1;
    }
    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "controller enable failed: %s", esp_err_to_name(ret));
        esp_bt_controller_deinit();
        return -1;
    }

    esp_bluedroid_config_t cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ret = esp_bluedroid_init_with_cfg(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bluedroid init failed: %s", esp_err_to_name(ret));
        esp_bt_controller_disable();
        esp_bt_controller_deinit();
        return -1;
    }
    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bluedroid enable failed: %s", esp_err_to_name(ret));
        esp_bluedroid_deinit();
        esp_bt_controller_disable();
        esp_bt_controller_deinit();
        return -1;
    }
    s_own_stack = true;
    ret = esp_ble_gap_register_callback(bsp_drone_scan_handle_gap);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "gap callback failed: %s", esp_err_to_name(ret));
        stack_down();
        return -1;
    }
    return 0;
}

/* --- OpenDroneID / DJI decode (same field layout as bleprph) --- */

static uint32_t get_u32_le(const uint8_t *p, int off)
{
    return (uint32_t)p[off] | ((uint32_t)p[off + 1] << 8) | ((uint32_t)p[off + 2] << 16) |
           ((uint32_t)p[off + 3] << 24);
}

static float get_coord(const uint8_t *p, int off)
{
    return (float)(int32_t)get_u32_le(p, off) / 10000000.0f;
}

static float get_alt(const uint8_t *p, int off)
{
    uint16_t v = (uint16_t)p[off] | ((uint16_t)p[off + 1] << 8);
    return ((float)v / 2.0f) - 1000.0f;
}

static int dji_alt_raw_ok(uint16_t raw)
{
    return raw >= 1000 && raw <= 12000;
}

static int time_ok(time_t t)
{
    return t >= (time_t)UNIX_MIN_OK && t <= (time_t)UNIX_MAX_OK;
}

static time_t unix_from_dji(uint32_t stored)
{
    int64_t unix_s;
    if (stored == 0) {
        return 0;
    }
    unix_s = (int64_t)stored + (int64_t)DJI_UNIX_EPOCH;
    if (unix_s < (int64_t)UNIX_MIN_OK || unix_s > (int64_t)UNIX_MAX_OK) {
        return 0;
    }
    return (time_t)unix_s;
}

static int coords_ok(float lat, float lon)
{
    if (lat > 90.0f || lat < -90.0f || lon > 180.0f || lon < -180.0f) {
        return 0;
    }
    if (lat > 160.0f || lat < -160.0f) {
        return 0;
    }
    if (fabsf(lat) < 0.00001f && fabsf(lon) < 0.00001f) {
        return 0;
    }
    return 1;
}

static int alt_ok(float alt)
{
    return alt > -500.0f && alt <= 6000.0f;
}

static int loc_score(float lat, float lon, float alt, time_t unix_t)
{
    int score = 0;
    if (!coords_ok(lat, lon) || !alt_ok(alt)) {
        return -1;
    }
    score += 10;
    if (time_ok(unix_t)) {
        score += 20;
    }
    if (alt >= -200.0f && alt <= 6000.0f) {
        score += 5;
    }
    return score;
}

static float decode_speed(uint8_t enc, uint8_t mult)
{
    if (mult) {
        return ((float)enc * 0.75f) + (255.0f * 0.25f);
    }
    return (float)enc * 0.25f;
}

static float decode_track(uint8_t enc, uint8_t ew)
{
    if (ew) {
        return (float)enc + 180.0f;
    }
    return (float)enc;
}

static int speed_ok(float v)
{
    return v >= 0.0f && v < ODID_INV_SPEED;
}

static int track_ok(float v)
{
    return v >= 0.0f && v < 360.0f;
}

static int extract_basic_id(const uint8_t *data, int length, uint8_t *out)
{
    if (length < 25) {
        return 0;
    }
    if (data[0] != 0x00 && data[0] != 0x02) {
        return 0;
    }
    memcpy(out, &data[2], 20);
    return 1;
}

static int extract_dji_uas(const uint8_t *svc, int len, uint8_t *out)
{
    if (len < 27 || svc[0] != 0x0D || svc[2] != 0xF2 || svc[3] != 0x19) {
        return 0;
    }
    memcpy(out, &svc[7], 20);
    return 1;
}

static void cache_uas(const uint8_t *mac, const uint8_t *uas)
{
    int i;
    for (i = 0; i < s_uas_count; i++) {
        if (memcmp(s_uas[i].mac, mac, 6) == 0) {
            memcpy(s_uas[i].uas_id, uas, 20);
            s_uas[i].valid = 1;
            return;
        }
    }
    if (s_uas_count < MAX_TRACK) {
        memcpy(s_uas[s_uas_count].mac, mac, 6);
        memcpy(s_uas[s_uas_count].uas_id, uas, 20);
        s_uas[s_uas_count].valid = 1;
        s_uas_count++;
    }
}

static const uint8_t *find_uas(const uint8_t *mac)
{
    int i;
    for (i = 0; i < s_uas_count; i++) {
        if (memcmp(s_uas[i].mac, mac, 6) == 0 && s_uas[i].valid) {
            return s_uas[i].uas_id;
        }
    }
    return NULL;
}

static void cache_basic_scan(const uint8_t *buf, int len, const uint8_t *mac)
{
    int i;
    uint8_t uas[20];
    if (extract_dji_uas(buf, len, uas)) {
        cache_uas(mac, uas);
        return;
    }
    for (i = 0; i <= len - 25; i++) {
        if (extract_basic_id(buf + i, len - i, uas)) {
            cache_uas(mac, uas);
            return;
        }
    }
}

static time_t find_trailer_time(const uint8_t *buf, int len)
{
    int i;
    for (i = 2; i < len - 1; i++) {
        if ((buf[i] == 0xCE && buf[i + 1] == 0x0D) || (buf[i] == 0xEF && buf[i + 1] == 0x0D)) {
            time_t t = unix_from_dji(get_u32_le(buf, i - 2));
            if (time_ok(t)) {
                return t;
            }
        }
    }
    return 0;
}

static time_t unix_from_odid_seconds(uint16_t ts_enc)
{
    struct tm tm_utc;
    time_t now;
    int sec;
    if (ts_enc == 0 || ts_enc == 0xFFFF) {
        return 0;
    }
    sec = (int)lroundf((float)ts_enc / 10.0f);
    if (sec < 0 || sec >= 3600) {
        return 0;
    }
    now = time(NULL);
    if (gmtime_r(&now, &tm_utc) == NULL) {
        return 0;
    }
    tm_utc.tm_sec = sec % 60;
    tm_utc.tm_min = (sec / 60) % 60;
    tm_utc.tm_isdst = 0;
    return mktime(&tm_utc);
}

static int decode_legacy_loc(const uint8_t *msg, float *lat, float *lon, float *alt, time_t *unix_t)
{
    uint16_t ts_enc;
    if (msg[0] != 0x10 && msg[0] != 0x12) {
        return 0;
    }
    *lat = get_coord(msg, 5);
    *lon = get_coord(msg, 9);
    *alt = get_alt(msg, 15);
    if (!coords_ok(*lat, *lon) || !alt_ok(*alt)) {
        return 0;
    }
    ts_enc = (uint16_t)msg[21] | ((uint16_t)msg[22] << 8);
    *unix_t = unix_from_odid_seconds(ts_enc);
    return 1;
}

static int decode_embedded_loc(const uint8_t *msg, float *lat, float *lon, float *alt)
{
    if (msg[0] != 0x10 && msg[0] != 0x12) {
        return 0;
    }
    *lat = get_coord(msg, 8);
    *lon = get_coord(msg, 12);
    *alt = get_alt(msg, 16);
    return coords_ok(*lat, *lon) && alt_ok(*alt);
}

static int decode_system(const uint8_t *msg, float *plat, float *plon, float *palt)
{
    if ((msg[0] >> 4) != ODID_MSG_SYSTEM) {
        return 0;
    }
    if ((msg[1] & 0xE0U) != 0U) {
        return 0;
    }
    if ((msg[1] & 0x03U) > 2U) {
        return 0;
    }
    *plat = get_coord(msg, 2);
    *plon = get_coord(msg, 6);
    *palt = get_alt(msg, 18);
    return coords_ok(*plat, *plon) && alt_ok(*palt);
}

static int try_operator(const uint8_t *buf, int len, float *plat, float *plon, float *palt)
{
    int i;
    int best = -1;
    float blat = 0, blon = 0, balt = 0;
    for (i = 0; i <= len - 25; i++) {
        float tlat, tlon, talt;
        int score;
        if (!decode_system(buf + i, &tlat, &tlon, &talt)) {
            continue;
        }
        score = loc_score(tlat, tlon, talt, 0);
        if (score > best) {
            best = score;
            blat = tlat;
            blon = tlon;
            balt = talt;
        }
    }
    if (best < 0) {
        return 0;
    }
    *plat = blat;
    *plon = blon;
    *palt = balt;
    return 1;
}

static int try_legacy_ble_loc(const uint8_t *svc, int svc_len, float *lat, float *lon, float *alt, time_t *unix_t)
{
    if (svc_len < 27 || svc[0] != 0x0D) {
        return 0;
    }
    return decode_legacy_loc(svc + 2, lat, lon, alt, unix_t);
}

static int try_embedded(const uint8_t *svc, int svc_len, float *lat, float *lon, float *alt)
{
    int i;
    int best = -1;
    float blat = 0, blon = 0, balt = 0;
    for (i = 0; i <= svc_len - 25; i++) {
        float tlat, tlon, talt;
        int score;
        if (!decode_embedded_loc(svc + i, &tlat, &tlon, &talt)) {
            continue;
        }
        score = loc_score(tlat, tlon, talt, 0);
        if (score > best) {
            best = score;
            blat = tlat;
            blon = tlon;
            balt = talt;
        }
    }
    if (best < 0) {
        return 0;
    }
    *lat = blat;
    *lon = blon;
    *alt = balt;
    return 1;
}

static int try_dji_long(const uint8_t *svc, int svc_len, float *lat, float *lon, float *alt, time_t *unix_t)
{
    static const struct {
        int lat_off;
        int lon_off;
        int time_off;
    } layouts[] = {{35, 39, 75}, {60, 64, 84}};
    int li;
    int best = -1;
    float blat = 0, blon = 0, balt = 0;
    time_t btime = 0;
    time_t trailer;

    if (svc_len < DJI_LONG_MIN) {
        return 0;
    }
    trailer = find_trailer_time(svc, svc_len);
    for (li = 0; li < (int)(sizeof(layouts) / sizeof(layouts[0])); li++) {
        float tlat, tlon, talt;
        time_t ttime;
        int score;
        int alt_off;
        uint16_t alt_raw;
        if (layouts[li].lat_off + 4 > svc_len || layouts[li].lon_off + 4 > svc_len) {
            continue;
        }
        tlat = get_coord(svc, layouts[li].lat_off);
        tlon = get_coord(svc, layouts[li].lon_off);
        if (!coords_ok(tlat, tlon)) {
            continue;
        }
        alt_off = layouts[li].lon_off + 6;
        if (alt_off + 2 > svc_len) {
            continue;
        }
        alt_raw = (uint16_t)svc[alt_off] | ((uint16_t)svc[alt_off + 1] << 8);
        if (!dji_alt_raw_ok(alt_raw)) {
            continue;
        }
        talt = get_alt(svc, alt_off);
        ttime = trailer;
        if (!time_ok(ttime) && layouts[li].time_off + 4 <= svc_len) {
            ttime = unix_from_dji(get_u32_le(svc, layouts[li].time_off));
        }
        if (!time_ok(ttime) && layouts[li].time_off != 84 && layouts[li].time_off + 5 <= svc_len) {
            ttime = unix_from_dji(get_u32_le(svc, layouts[li].time_off + 1));
        }
        score = loc_score(tlat, tlon, talt, ttime);
        if (score > best) {
            best = score;
            blat = tlat;
            blon = tlon;
            balt = talt;
            btime = ttime;
        }
    }
    if (best < 0) {
        return 0;
    }
    *lat = blat;
    *lon = blon;
    *alt = balt;
    *unix_t = btime;
    return 1;
}

static void cache_legacy_service(const uint8_t *mac, const uint8_t *svc, int svc_len)
{
    const uint8_t *msg;
    uint8_t uas[20];
    if (svc_len < 27 || svc[0] != 0x0D) {
        return;
    }
    msg = svc + 2;
    if ((msg[0] == 0x00 || msg[0] == 0x02) && extract_basic_id(msg, 25, uas)) {
        cache_uas(mac, uas);
    }
}

static int parse_service(const uint8_t *mac, uint8_t uuid_lsb, uint8_t uuid_msb, const uint8_t *svc, int svc_len,
                         float *lat, float *lon, float *alt, time_t *unix_t)
{
    *unix_t = 0;
    if (uuid_lsb == ODID_UUID_LSB && uuid_msb == ODID_UUID_MSB) {
        cache_legacy_service(mac, svc, svc_len);
        cache_basic_scan(svc, svc_len, mac);
        if (svc_len >= DJI_LONG_MIN && try_dji_long(svc, svc_len, lat, lon, alt, unix_t)) {
            return 1;
        }
        if (try_legacy_ble_loc(svc, svc_len, lat, lon, alt, unix_t)) {
            return 1;
        }
        if (try_embedded(svc, svc_len, lat, lon, alt)) {
            return 1;
        }
        return 0;
    }
    if (uuid_lsb == EXT_UUID_LSB && uuid_msb == EXT_UUID_MSB) {
        cache_basic_scan(svc, svc_len, mac);
        return try_embedded(svc, svc_len, lat, lon, alt);
    }
    cache_basic_scan(svc, svc_len, mac);
    if (svc_len >= DJI_LONG_MIN && try_dji_long(svc, svc_len, lat, lon, alt, unix_t)) {
        return 1;
    }
    if (try_embedded(svc, svc_len, lat, lon, alt)) {
        return 1;
    }
    return 0;
}

static int loc_load(const uint8_t *mac, float *lat, float *lon, float *alt, time_t *unix_t)
{
    int i;
    int64_t now = esp_timer_get_time();
    for (i = 0; i < s_loc_count; i++) {
        if (memcmp(s_loc[i].mac, mac, 6) == 0 && s_loc[i].have_loc) {
            if (s_loc[i].updated_us != 0 && (now - s_loc[i].updated_us) > LOC_TTL_US) {
                s_loc[i].have_loc = 0;
                return 0;
            }
            *lat = s_loc[i].lat;
            *lon = s_loc[i].lon;
            *alt = s_loc[i].alt;
            *unix_t = s_loc[i].unix_t;
            return 1;
        }
    }
    return 0;
}

static void loc_store(const uint8_t *mac, float lat, float lon, float alt, time_t unix_t)
{
    int i;
    int64_t now = esp_timer_get_time();
    for (i = 0; i < s_loc_count; i++) {
        if (memcmp(s_loc[i].mac, mac, 6) == 0) {
            s_loc[i].lat = lat;
            s_loc[i].lon = lon;
            s_loc[i].alt = alt;
            if (time_ok(unix_t)) {
                s_loc[i].unix_t = unix_t;
            }
            s_loc[i].have_loc = 1;
            s_loc[i].updated_us = now;
            return;
        }
    }
    if (s_loc_count < MAX_TRACK) {
        memcpy(s_loc[s_loc_count].mac, mac, 6);
        s_loc[s_loc_count].lat = lat;
        s_loc[s_loc_count].lon = lon;
        s_loc[s_loc_count].alt = alt;
        s_loc[s_loc_count].unix_t = unix_t;
        s_loc[s_loc_count].have_loc = 1;
        s_loc[s_loc_count].updated_us = now;
        s_loc_count++;
    }
}

static int decode_motion(const uint8_t *msg, float *speed, float *track)
{
    uint8_t b1;
    if (msg[0] != 0x10 && msg[0] != 0x12) {
        return 0;
    }
    b1 = msg[1];
    *speed = decode_speed(msg[3], (uint8_t)(b1 & 0x01U));
    *track = decode_track(msg[2], (uint8_t)((b1 >> 1) & 0x01U));
    if (!speed_ok(*speed) && !track_ok(*track)) {
        return 0;
    }
    return 1;
}

static void fill_motion(const uint8_t *buf, int len, float lat, float lon, drone_info_t *out)
{
    int i;
    out->have_speed = 0;
    out->have_track = 0;
    out->have_baro = 0;
    for (i = 0; i <= len - 25; i++) {
        const uint8_t *msg = buf + i;
        float mlat, mlon, malt, speed, track;
        int matched = 0;
        if (msg[0] != 0x10 && msg[0] != 0x12) {
            continue;
        }
        mlat = get_coord(msg, 5);
        mlon = get_coord(msg, 9);
        malt = get_alt(msg, 15);
        if (coords_ok(mlat, mlon) && alt_ok(malt) && fabsf(mlat - lat) <= 0.0001f && fabsf(mlon - lon) <= 0.0001f) {
            matched = 1;
            if (!out->have_baro) {
                float b = get_alt(msg, 13);
                if (b > -1000.0f && b <= 31767.5f) {
                    out->baro = b;
                    out->have_baro = 1;
                }
            }
        } else {
            mlat = get_coord(msg, 8);
            mlon = get_coord(msg, 12);
            malt = get_alt(msg, 16);
            if (coords_ok(mlat, mlon) && alt_ok(malt) && fabsf(mlat - lat) <= 0.0001f && fabsf(mlon - lon) <= 0.0001f) {
                matched = 1;
            }
        }
        if (!matched) {
            continue;
        }
        if (decode_motion(msg, &speed, &track)) {
            if (speed_ok(speed)) {
                out->speed_mps = speed;
                out->have_speed = 1;
            }
            if (track_ok(track)) {
                out->track_deg = track;
                out->have_track = 1;
            }
        }
        if (out->have_speed || out->have_track) {
            return;
        }
    }
}

static int parse_drone(const uint8_t *data, uint8_t length, const uint8_t *mac, drone_info_t *out)
{
    int pos = 0;
    float lat = 0, lon = 0, alt = 0, plat = 0, plon = 0, palt = 0;
    time_t unix_t = 0;
    int fresh = 0;
    int have_op = 0;
    const uint8_t *uas;

    memset(out, 0, sizeof(*out));
    while (pos < (int)length - 1) {
        uint8_t ad_length = data[pos];
        uint8_t ad_type;
        const uint8_t *ad_data;
        int ad_data_len;
        if (ad_length == 0 || pos + ad_length >= (int)length) {
            break;
        }
        ad_type = data[pos + 1];
        ad_data = &data[pos + 2];
        ad_data_len = (int)ad_length - 1;
        if (ad_data_len >= 25) {
            uint8_t id[20];
            if (extract_basic_id(ad_data, ad_data_len, id)) {
                cache_uas(mac, id);
            }
        }
        if (ad_type == 0x16 && ad_data_len >= 4) {
            float tlat, tlon, talt;
            time_t ttime = 0;
            const uint8_t *svc = ad_data + 2;
            int svc_len = ad_data_len - 2;
            if (parse_service(mac, ad_data[0], ad_data[1], svc, svc_len, &tlat, &tlon, &talt, &ttime)) {
                lat = tlat;
                lon = tlon;
                alt = talt;
                if (time_ok(ttime)) {
                    unix_t = ttime;
                }
                fresh = 1;
            }
            if (!have_op && try_operator(svc, svc_len, &plat, &plon, &palt)) {
                have_op = 1;
            }
        }
        pos += ad_length + 1;
    }
    if (!have_op) {
        have_op = try_operator(data, length, &plat, &plon, &palt);
    }
    if (!fresh) {
        uint8_t id[20];
        if (length >= 25 && extract_basic_id(data, length, id)) {
            cache_uas(mac, id);
        } else {
            cache_basic_scan(data, length, mac);
        }
    }
    if (fresh) {
        if (!time_ok(unix_t)) {
            time_t t = find_trailer_time(data, length);
            if (time_ok(t)) {
                unix_t = t;
            }
        }
        loc_store(mac, lat, lon, alt, unix_t);
    } else if (!loc_load(mac, &lat, &lon, &alt, &unix_t)) {
        return 0;
    }
    out->lat = lat;
    out->lon = lon;
    out->alt = alt;
    out->plat = plat;
    out->plon = plon;
    out->palt = palt;
    out->have_operator = have_op;
    out->unix_t = unix_t;
    fill_motion(data, length, lat, lon, out);
    uas = find_uas(mac);
    if (uas != NULL) {
        memcpy(out->uas_id, uas, 20);
        out->have_uas_id = 1;
    }
    return 1;
}

static void format_id(const uint8_t id[20], char *out, size_t cap)
{
    size_t i;
    size_t o = 0;
    int ascii = 1;
    size_t n = 0;
    for (i = 0; i < 20 && id[i] != 0; i++) {
        if (id[i] < 32 || id[i] > 126) {
            ascii = 0;
            break;
        }
        n++;
    }
    if (ascii && n > 0) {
        for (i = 0; i < n && o + 1 < cap; i++) {
            unsigned char c = id[i];
            if (isalnum(c) || c == '-' || c == '_' || c == ' ') {
                out[o++] = (char)c;
            }
        }
        while (o > 0 && out[o - 1] == ' ') {
            o--;
        }
        out[o] = '\0';
        if (o > 0) {
            return;
        }
    }
    o = 0;
    for (i = 0; i < 20 && o + 2 < cap; i++) {
        snprintf(out + o, cap - o, "%02X", id[i]);
        o += 2;
        if (id[i] == 0) {
            break;
        }
    }
    out[o] = '\0';
}

static int buf_add(char *buf, size_t cap, int used, const char *fmt, ...)
{
    va_list ap;
    int n;
    if (used < 0 || (size_t)used >= cap) {
        return used;
    }
    va_start(ap, fmt);
    n = vsnprintf(buf + used, cap - (size_t)used, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return used;
    }
    if ((size_t)n >= cap - (size_t)used) {
        return (int)cap - 1;
    }
    return used + n;
}

static void format_report(const drone_info_t *info, const uint8_t *mac, int rssi, char *buf, size_t cap)
{
    char id[48];
    int used = 0;
    if (info->have_uas_id) {
        format_id(info->uas_id, id, sizeof(id));
    } else {
        snprintf(id, sizeof(id), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
    /* One line so a HID typing pass finishes as a single sentence. */
    used = buf_add(buf, cap, used, "Drone %s  %.6f, %.6f  alt %.1f m", id, (double)info->lat, (double)info->lon,
                   (double)info->alt);
    if (info->have_baro) {
        used = buf_add(buf, cap, used, "  baro %.1f m", (double)info->baro);
    }
    buf_add(buf, cap, used, "  rssi %d\n", rssi);
}

static int should_emit(const uint8_t *mac, const char *text)
{
    int i;
    int free_slot = -1;
    int64_t now = esp_timer_get_time();
    for (i = 0; i < MAX_TRACK; i++) {
        if (!s_track[i].used) {
            if (free_slot < 0) {
                free_slot = i;
            }
            continue;
        }
        if (memcmp(s_track[i].mac, mac, 6) != 0) {
            continue;
        }
        if (strcmp(s_track[i].text, text) == 0 && (now - s_track[i].last_us) < SAME_TEXT_HOLD_US) {
            return 0;
        }
        if ((now - s_track[i].last_us) < UPDATE_HOLD_US) {
            return 0;
        }
        snprintf(s_track[i].text, sizeof(s_track[i].text), "%s", text);
        s_track[i].last_us = now;
        return 1;
    }
    if (free_slot < 0) {
        free_slot = 0;
    }
    memcpy(s_track[free_slot].mac, mac, 6);
    s_track[free_slot].used = 1;
    s_track[free_slot].last_us = now;
    snprintf(s_track[free_slot].text, sizeof(s_track[free_slot].text), "%s", text);
    return 1;
}

static bool looks_like_drone_ad(const uint8_t *data, uint8_t len)
{
    int pos = 0;
    if (len >= DJI_LONG_MIN) {
        return true;
    }
    while (pos < (int)len - 1) {
        uint8_t ad_len = data[pos];
        if (ad_len == 0 || pos + ad_len >= (int)len) {
            break;
        }
        /* Service data (16-bit or 32-bit UUID). Remote ID rides here, not in short beacons. */
        if ((data[pos + 1] == 0x16 || data[pos + 1] == 0x21) && ad_len >= 8) {
            return true;
        }
        pos += ad_len + 1;
    }
    return false;
}

static int mac_was_seen(const uint8_t *mac)
{
    int i;
    for (i = 0; i < s_loc_count; i++) {
        if (memcmp(s_loc[i].mac, mac, 6) == 0) {
            return 1;
        }
    }
    for (i = 0; i < s_uas_count; i++) {
        if (memcmp(s_uas[i].mac, mac, 6) == 0) {
            return 1;
        }
    }
    return 0;
}

static void note_parse_miss(const adv_item_t *item)
{
    static uint8_t dumped[6];
    static int have_dump = 0;
    char hex[80];
    int n;
    int i;
    int o = 0;

    s_noloc++;
    if (!mac_was_seen(item->mac)) {
        return;
    }
    if (have_dump && memcmp(dumped, item->mac, 6) == 0) {
        return;
    }
    memcpy(dumped, item->mac, 6);
    have_dump = 1;
    n = item->len < 24 ? item->len : 24;
    for (i = 0; i < n && o + 3 < (int)sizeof(hex); i++) {
        o += snprintf(hex + o, sizeof(hex) - (size_t)o, "%02X", item->data[i]);
    }
    hex[o] = '\0';
    ESP_LOGW(TAG, "known drone %02X:%02X:%02X:%02X:%02X:%02X len %u st %u rssi %d has no location: %s",
             item->mac[0], item->mac[1], item->mac[2], item->mac[3], item->mac[4], item->mac[5], item->len,
             item->data_status, item->rssi, hex);
}

static void worker_task(void *arg)
{
    (void)arg;
    while (1) {
        adv_item_t item;
        drone_info_t info;
        char text[TEXT_MAX];
        if (xQueueReceive(s_adv_q, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (!s_listen) {
            s_idle_drop++;
            continue;
        }
        if (!parse_drone(item.data, item.len, item.mac, &info)) {
            note_parse_miss(&item);
            continue;
        }
        format_report(&info, item.mac, item.rssi, text, sizeof(text));
        if (!should_emit(item.mac, text)) {
            s_held++;
            continue;
        }
        s_emit++;
        ESP_LOGI(TAG, "drone report:\n%s", text);
        if (s_text_cb != NULL && s_listen) {
            s_text_cb(text);
        }
    }
}

static int ensure_worker(void)
{
    if (s_worker != NULL) {
        return 0;
    }
    if (xTaskCreate(worker_task, "drone_scan", 8192, NULL, 4, &s_worker) != pdPASS) {
        s_worker = NULL;
        return -1;
    }
    return 0;
}

void bsp_drone_scan_set_text_cb(bsp_drone_text_cb_t cb)
{
    s_text_cb = cb;
}

bool bsp_drone_scan_is_active(void)
{
    return s_scanning;
}

void bsp_drone_scan_handle_gap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    if (param == NULL) {
        return;
    }
    switch (event) {
        case ESP_GAP_BLE_SET_EXT_SCAN_PARAMS_COMPLETE_EVT:
            s_last_status = param->set_ext_scan_params.status;
            if (s_done != NULL) {
                xSemaphoreGive(s_done);
            }
            break;
        case ESP_GAP_BLE_EXT_SCAN_START_COMPLETE_EVT:
            s_last_status = param->ext_scan_start.status;
            if (s_done != NULL) {
                xSemaphoreGive(s_done);
            }
            break;
        case ESP_GAP_BLE_EXT_SCAN_STOP_COMPLETE_EVT:
            s_last_status = param->ext_scan_stop.status;
            if (s_done != NULL) {
                xSemaphoreGive(s_done);
            }
            break;
        case ESP_GAP_BLE_EXT_ADV_REPORT_EVT: {
            const esp_ble_gap_ext_adv_report_t *rpt;
            adv_item_t item;
            s_rx++;
            if (s_tx_hold || !s_listen || s_adv_q == NULL) {
                break;
            }
            rpt = &param->ext_adv_report.params;
            if (rpt->adv_data_len == 0 || !looks_like_drone_ad(rpt->adv_data, rpt->adv_data_len)) {
                break;
            }
            s_like++;
            memcpy((void *)s_last_mac, rpt->addr, 6);
            s_last_rssi = rpt->rssi;
            s_last_len = rpt->adv_data_len;
            s_last_data_status = rpt->data_status;
            memset(&item, 0, sizeof(item));
            memcpy(item.mac, rpt->addr, 6);
            item.rssi = rpt->rssi;
            item.len = rpt->adv_data_len;
            item.data_status = rpt->data_status;
            memcpy(item.data, rpt->adv_data, rpt->adv_data_len);
            if (xQueueSend(s_adv_q, &item, 0) != pdTRUE) {
                /* Drop the oldest so a fresh broadcast still gets through. */
                adv_item_t junk;
                s_qdrop++;
                xQueueReceive(s_adv_q, &junk, 0);
                xQueueSend(s_adv_q, &item, 0);
            }
            break;
        }
        default:
            break;
    }
}

static void controller_allow_repeat_advs(void)
{
    if (s_dup_opened) {
        return;
    }
    /* 1 second: if the mode bit stays on, a stable address is reported again. */
    ble_vhci_disc_duplicate_set_period_refresh_time(1);
    ble_vhci_disc_duplicate_mode_disable(0xFFFFFFFF);
    s_dup_opened = 1;
    ESP_LOGI(TAG, "controller duplicate filter off (it was keeping one adv per address)");
}

static int try_scan_with_mask(uint8_t cfg_mask)
{
    esp_ble_ext_scan_cfg_t phy = s_phy_cfg;
    esp_ble_ext_scan_params_t params;
    /* A live HID link needs airtime, and a wide scan fills the heap with reports. */
    if (bsp_blehid_is_connected()) {
        phy.scan_interval = 160; /* 100 ms */
        phy.scan_window = 32;    /* 20 ms */
    }
    params = (esp_ble_ext_scan_params_t){
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
        .cfg_mask = cfg_mask,
        .uncoded_cfg = phy,
        .coded_cfg = phy,
    };
    esp_err_t ret;

    drain_done();
    ret = esp_ble_gap_set_ext_scan_params(&params);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "set ext scan params failed: %s", esp_err_to_name(ret));
        return -1;
    }
    if (wait_done() != 0) {
        ESP_LOGW(TAG, "ext scan params rejected, mask 0x%02x status %d", cfg_mask, (int)s_last_status);
        return -1;
    }

    drain_done();
    ret = esp_ble_gap_start_ext_scan(0, 0);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "start ext scan failed: %s", esp_err_to_name(ret));
        return -1;
    }
    if (wait_done() != 0) {
        ESP_LOGW(TAG, "ext scan start rejected, mask 0x%02x status %d", cfg_mask, (int)s_last_status);
        esp_ble_gap_stop_ext_scan();
        return -1;
    }
    return 0;
}

static void pause_hid_advertising(void)
{
    /* An enabled advertising set makes extended scan params return 0x0C. */
    if (!s_paused_adv && bsp_blehid_is_initialized()) {
        bsp_blehid_stop_advertising();
        s_paused_adv = true;
    }
}

static void resume_hid_advertising(void)
{
    if (!s_paused_adv) {
        return;
    }
    s_paused_adv = false;
    if (bsp_blehid_is_initialized() && !bsp_blehid_is_connected()) {
        bsp_blehid_start_advertising();
    }
}

esp_err_t bsp_drone_scan_start(void)
{
    static const uint8_t masks[] = {
        ESP_BLE_GAP_EXT_SCAN_CFG_UNCODE_MASK | ESP_BLE_GAP_EXT_SCAN_CFG_CODE_MASK,
        ESP_BLE_GAP_EXT_SCAN_CFG_UNCODE_MASK,
        ESP_BLE_GAP_EXT_SCAN_CFG_CODE_MASK,
    };
    int i;
    if (ensure_sync() != 0 || ensure_worker() != 0) {
        return ESP_ERR_NO_MEM;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(3000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    if (s_scanning) {
        s_listen = true;
        xSemaphoreGive(s_lock);
        return ESP_OK;
    }
    cache_reset();
    s_listen = true;
    if (stack_up() != 0) {
        s_listen = false;
        xSemaphoreGive(s_lock);
        return ESP_FAIL;
    }
    /* Host is not always ready on the same tick enable returns. */
    vTaskDelay(pdMS_TO_TICKS(100));
    controller_allow_repeat_advs();
    pause_hid_advertising();

    for (i = 0; i < (int)(sizeof(masks) / sizeof(masks[0])); i++) {
        if (s_tx_hold || (!s_user_wants_scan && !s_scanning)) {
            break;
        }
        if (try_scan_with_mask(masks[i]) == 0) {
            s_scanning = true;
            ESP_LOGI(TAG, "listening for BT5 drone broadcasts (mask 0x%02x)", masks[i]);
            xSemaphoreGive(s_lock);
            if (!s_announced && s_user_wants_scan && s_text_cb != NULL) {
                s_announced = true;
                //s_text_cb("Listening for drones\n\n");
            }
            return ESP_OK;
        }
    }

    ESP_LOGW(TAG, "could not start BT5 drone scan");
    s_listen = false;
    resume_hid_advertising();
    xSemaphoreGive(s_lock);
    return ESP_FAIL;
}

void bsp_drone_scan_stop(void)
{
    if (s_lock == NULL) {
        s_listen = false;
        return;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2000)) != pdTRUE) {
        s_listen = false;
        return;
    }
    s_listen = false;
    if (s_scanning) {
        esp_err_t ret;
        drain_done();
        ret = esp_ble_gap_stop_ext_scan();
        if (ret == ESP_OK) {
            wait_done();
        }
        s_scanning = false;
    }
    resume_hid_advertising();
    stack_down();
    xSemaphoreGive(s_lock);
}

static void stop_scan_radio(void)
{
    if (s_lock == NULL) {
        s_scanning = false;
        return;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(2000)) != pdTRUE) {
        return;
    }
    s_listen = false;
    if (s_scanning) {
        esp_err_t ret;
        drain_done();
        ret = esp_ble_gap_stop_ext_scan();
        if (ret == ESP_OK) {
            wait_done();
        }
        s_scanning = false;
    }
    xSemaphoreGive(s_lock);
}

static void log_scan_stats(void)
{
    static int64_t last_us;
    static uint32_t prev_rx;
    static int stuck;
    int64_t now = esp_timer_get_time();
    uint32_t rx;
    uint8_t mac[6];
    int i;

    if (!s_user_wants_scan) {
        return;
    }
    if (now - last_us < 2000000) {
        return;
    }
    last_us = now;
    rx = s_rx;
    for (i = 0; i < 6; i++) {
        mac[i] = s_last_mac[i];
    }
    ESP_LOGI(TAG,
             "rx %lu like %lu emit %lu held %lu no-loc %lu qdrop %lu idle %lu scanning %d last "
             "%02X:%02X:%02X:%02X:%02X:%02X rssi %d len %u st %u",
             (unsigned long)rx, (unsigned long)s_like, (unsigned long)s_emit, (unsigned long)s_held,
             (unsigned long)s_noloc, (unsigned long)s_qdrop, (unsigned long)s_idle_drop, s_scanning ? 1 : 0, mac[0],
             mac[1], mac[2], mac[3], mac[4], mac[5], (int)s_last_rssi, (unsigned)s_last_len,
             (unsigned)s_last_data_status);
    if (s_scanning && rx == prev_rx && prev_rx > 0) {
        stuck++;
        if (stuck == 2) {
            ESP_LOGW(TAG, "rx flat while scanning; broadcasts from this address are not reaching the host");
        }
    } else {
        stuck = 0;
    }
    prev_rx = rx;
}

static void drone_ctrl_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(400));
        log_scan_stats();
        if (!s_user_wants_scan) {
            if (s_scanning || s_own_stack || s_paused_adv) {
                bsp_drone_scan_stop();
            }
        } else if (s_tx_hold) {
            if (s_scanning) {
                stop_scan_radio();
            }
        } else if (!s_scanning) {
            bsp_drone_scan_start();
        }
    }
}

void bsp_drone_scan_pause_for_typing(void)
{
    ESP_LOGI(TAG, "scan paused for typing");
    s_tx_hold = true;
    stop_scan_radio();
    /* Let the host finish report buffers it already queued. */
    vTaskDelay(pdMS_TO_TICKS(40));
}

void bsp_drone_scan_resume_after_typing(void)
{
    if (!s_tx_hold) {
        return;
    }
    s_tx_hold = false;
    ESP_LOGI(TAG, "scan resume requested");
    if (s_ctrl_task != NULL && xTaskGetCurrentTaskHandle() != s_ctrl_task) {
        xTaskNotifyGive(s_ctrl_task);
    }
}

void bsp_drone_scan_set_enabled(bool enabled)
{
    s_user_wants_scan = enabled;
    if (!enabled) {
        s_announced = false;
    }
    if (s_ctrl_task == NULL) {
        if (xTaskCreate(drone_ctrl_task, "drone_ctrl", 8192, NULL, 4, &s_ctrl_task) != pdPASS) {
            s_ctrl_task = NULL;
            ESP_LOGE(TAG, "drone control task create failed");
            return;
        }
    }
    xTaskNotifyGive(s_ctrl_task);
}
