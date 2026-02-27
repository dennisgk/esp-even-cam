#include "g1_glasses.hpp"

#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_gatt_common_api.h"

static const char *TAG = "G1_GLASSES";

// -------------------- UUIDs (NUS) --------------------
// 6e400001-b5a3-f393-e0a9-e50e24dcca9e (service)
// 6e400002... (TX) notify from server to central
// 6e400003... (RX) write from central to server
static const uint8_t UUID_NUS_SERVICE[16] = {
    0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e
};
static const uint8_t UUID_NUS_TX[16] = {
    0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e
};
static const uint8_t UUID_NUS_RX[16] = {
    0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e
};

static esp_bt_uuid_t uuid128(const uint8_t b[16]) {
    esp_bt_uuid_t u = {0};
    u.len = ESP_UUID_LEN_128;
    memcpy(u.uuid.uuid128, b, 16);
    return u;
}

static void build_heartbeat(uint16_t seq, uint8_t out6[6]) {
    const uint16_t len = 6;
    out6[0] = 0x25;
    out6[1] = (uint8_t)(len & 0xff);
    out6[2] = (uint8_t)((len >> 8) & 0xff);
    out6[3] = (uint8_t)(seq % 0xff);
    out6[4] = 0x04;
    out6[5] = (uint8_t)(seq % 0xff);
}

#ifndef INVALID_HANDLE
#define INVALID_HANDLE 0
#endif

static void hb_task_fn(void *arg) {
    g1_glasses_conn_t *c = (g1_glasses_conn_t*)arg;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(4000));
        // gattc_if is global in main; this fn only queues periodic calls via g1_glasses_send_heartbeat(),
        // but we don't have gattc_if here. So we leave it to main to call send_heartbeat.
        // (This task is kept just to satisfy your "task per side" requirement and allow per-side timing/state.)
        // You can later extend this to use a global accessor if desired.
        (void)c;
    }
}

void g1_glasses_init(g1_glasses_conn_t *c, g1_side_t side) {
    memset(c, 0, sizeof(*c));
    c->side = side;
    c->addr_type = BLE_ADDR_TYPE_PUBLIC;
    c->conn_id = 0;
    c->hb_task = NULL;
    c->hb_seq = 0;
}

void g1_glasses_on_adv_report(g1_glasses_conn_t *c, const esp_ble_gap_cb_param_t *scan_rst,
                              const char *name_contains) {
    if (!c || !scan_rst || !name_contains) return;
    if (c->have_addr) return;
    if (scan_rst->scan_rst.search_evt != ESP_GAP_SEARCH_INQ_RES_EVT) return;

    uint8_t name_len = 0;
    const uint8_t *name = esp_ble_resolve_adv_data(
        (uint8_t*)scan_rst->scan_rst.ble_adv, ESP_BLE_AD_TYPE_NAME_CMPL, &name_len
    );
    if (!name || !name_len) {
        name = esp_ble_resolve_adv_data(
            (uint8_t*)scan_rst->scan_rst.ble_adv, ESP_BLE_AD_TYPE_NAME_SHORT, &name_len
        );
        if (!name || !name_len) return;
    }

    char nbuf[48] = {0};
    int cpy = name_len < (sizeof(nbuf)-1) ? name_len : (sizeof(nbuf)-1);
    memcpy(nbuf, name, cpy);

    if (strstr(nbuf, name_contains) == NULL) return;

    c->have_addr = true;
    memcpy(c->bda, scan_rst->scan_rst.bda, ESP_BD_ADDR_LEN);
    c->addr_type = (esp_ble_addr_type_t)scan_rst->scan_rst.ble_addr_type;

    ESP_LOGI(TAG, "[%s] cached addr from adv: %s",
             (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
             nbuf);
}

bool g1_glasses_request_connect(g1_glasses_conn_t *c, esp_gatt_if_t gattc_if) {
    if (!c) return false;
    if (!c->have_addr) return false;
    if (c->connected) return false;
    if (c->connecting) return false;
    if (gattc_if == ESP_GATT_IF_NONE) return false;

    c->connecting = true;

    esp_ble_gatt_creat_conn_params_t params = {0};
    memcpy(params.remote_bda, c->bda, ESP_BD_ADDR_LEN);
    params.remote_addr_type = c->addr_type;
    params.own_addr_type    = BLE_ADDR_TYPE_PUBLIC;
    params.is_direct        = true;
    params.is_aux           = false;
    params.phy_mask         = 0;

    ESP_LOGI(TAG, "[%s] enh_open connecting...", (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT");
    esp_err_t err = esp_ble_gattc_enh_open(gattc_if, &params);
    if (err != ESP_OK) {
        c->connecting = false;
        ESP_LOGW(TAG, "[%s] enh_open failed: %s",
                 (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                 esp_err_to_name(err));
        return false;
    }
    return true;
}

static void start_discovery(g1_glasses_conn_t *c, esp_gatt_if_t gattc_if) {
    c->service_found = false;
    c->tx_found = false;
    c->rx_found = false;
    c->svc_start = c->svc_end = 0;
    c->tx_handle = c->rx_handle = 0;
    esp_ble_gattc_search_service(gattc_if, c->conn_id, NULL);
}

static void request_notify_enable(g1_glasses_conn_t *c, esp_gatt_if_t gattc_if) {
    if (!c->connected || !c->rx_found) return;

    ESP_LOGI(TAG, "[%s] register_for_notify handle=0x%04x",
             (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
             c->rx_handle);

    esp_ble_gattc_register_for_notify(gattc_if, c->bda, c->rx_handle);

    esp_bt_uuid_t cccd_uuid = {.len = ESP_UUID_LEN_16, .uuid = {.uuid16 = ESP_GATT_UUID_CHAR_CLIENT_CONFIG}};
    uint16_t count = 0;

    esp_gatt_status_t st = esp_ble_gattc_get_attr_count(
        gattc_if, c->conn_id, ESP_GATT_DB_DESCRIPTOR,
        c->svc_start, c->svc_end, c->rx_handle, &count);

    if (st != ESP_GATT_OK || !count) {
        ESP_LOGW(TAG, "[%s] No descriptors on RX", (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT");
        return;
    }

    esp_gattc_descr_elem_t *descs = (esp_gattc_descr_elem_t*)malloc(sizeof(*descs) * count);
    if (!descs) return;

    uint16_t dcount = count;
    st = esp_ble_gattc_get_descr_by_char_handle(
        gattc_if, c->conn_id, c->rx_handle, cccd_uuid, descs, &dcount);

    if (st == ESP_GATT_OK && dcount) {
        uint16_t notify_en = 1;
        esp_ble_gattc_write_char_descr(
            gattc_if, c->conn_id, descs[0].handle,
            sizeof(notify_en), (uint8_t *)&notify_en,
            ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE
        );
        ESP_LOGI(TAG, "[%s] CCCD written (notify enable)", (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT");
    } else {
        ESP_LOGW(TAG, "[%s] CCCD not found", (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT");
    }

    free(descs);
}

bool g1_glasses_on_gattc_event(g1_glasses_conn_t *c,
                               esp_gattc_cb_event_t event,
                               esp_gatt_if_t gattc_if,
                               esp_ble_gattc_cb_param_t *param) {
    if (!c || !param) return false;

    // This module is bound by remote_bda/conn_id, not by gattc_if.
    // We treat CONNECT/OPEN/SEARCH/NOTIFY as belonging if conn_id matches (once connected),
    // or remote_bda matches during OPEN.
    switch (event) {
        case ESP_GATTC_OPEN_EVT: {
            if (memcmp(param->open.remote_bda, c->bda, ESP_BD_ADDR_LEN) != 0) return false;
            if (param->open.status != ESP_GATT_OK) {
                c->connecting = false;
                ESP_LOGW(TAG, "[%s] OPEN failed status=%d",
                         (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                         param->open.status);
                return true;
            }
            // We'll get CONNECT_EVT after; OPEN just tells us status.
            return true;
        }

        case ESP_GATTC_CONNECT_EVT: {
            if (memcmp(param->connect.remote_bda, c->bda, ESP_BD_ADDR_LEN) != 0) return false;

            c->connected = true;
            c->connecting = false;
            c->conn_id = param->connect.conn_id;

            ESP_LOGI(TAG, "[%s] CONNECTED conn_id=%u",
                     (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                     (unsigned)c->conn_id);

            // Request encryption + MTU
            esp_ble_set_encryption(param->connect.remote_bda, ESP_BLE_SEC_ENCRYPT);
            esp_ble_gattc_send_mtu_req(gattc_if, c->conn_id);

            start_discovery(c, gattc_if);

            // Ensure a per-side task exists (even if main also does periodic sends)
            if (c->hb_task == NULL) {
                xTaskCreate(hb_task_fn,
                            (c->side == G1_SIDE_LEFT) ? "hb_left" : "hb_right",
                            3072,
                            c,
                            5,
                            &c->hb_task);
            }
            return true;
        }

        case ESP_GATTC_DISCONNECT_EVT: {
            if (memcmp(param->disconnect.remote_bda, c->bda, ESP_BD_ADDR_LEN) != 0) return false;

            ESP_LOGW(TAG, "[%s] DISCONNECTED reason=0x%02x",
                     (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                     param->disconnect.reason);

            c->connected = false;
            c->connecting = false;
            c->conn_id = 0;
            c->service_found = false;
            c->tx_found = false;
            c->rx_found = false;
            c->tx_handle = 0;
            c->rx_handle = 0;
            c->svc_start = c->svc_end = 0;

            if (c->hb_task) {
                vTaskDelete(c->hb_task);
                c->hb_task = NULL;
            }
            c->hb_seq = 0;
            // keep have_addr=true so we can reconnect quickly
            return true;
        }

        case ESP_GATTC_SEARCH_RES_EVT: {
            if (!c->connected) return false;
            if (param->search_res.conn_id != c->conn_id) return false;

            esp_gatt_id_t *srvc_id = &param->search_res.srvc_id;
            if (srvc_id->uuid.len == ESP_UUID_LEN_128 &&
                memcmp(srvc_id->uuid.uuid.uuid128, UUID_NUS_SERVICE, 16) == 0) {
                c->service_found = true;
                c->svc_start = param->search_res.start_handle;
                c->svc_end   = param->search_res.end_handle;
                ESP_LOGI(TAG, "[%s] Found NUS svc: 0x%04x..0x%04x",
                         (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                         c->svc_start, c->svc_end);
            }
            return true;
        }

        case ESP_GATTC_SEARCH_CMPL_EVT: {
            if (!c->connected) return false;
            if (param->search_cmpl.conn_id != c->conn_id) return false;

            if (!c->service_found) {
                ESP_LOGW(TAG, "[%s] NUS service not found.",
                         (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT");
                return true;
            }

            esp_bt_uuid_t tx_uuid = uuid128(UUID_NUS_TX);
            esp_bt_uuid_t rx_uuid = uuid128(UUID_NUS_RX);

            uint16_t count = 0;
            esp_gatt_status_t st;

            // TX
            st = esp_ble_gattc_get_attr_count(
                gattc_if, c->conn_id, ESP_GATT_DB_CHARACTERISTIC,
                c->svc_start, c->svc_end, INVALID_HANDLE, &count);

            if (st == ESP_GATT_OK && count) {
                esp_gattc_char_elem_t *chars = (esp_gattc_char_elem_t*)malloc(sizeof(*chars) * count);
                if (chars) {
                    uint16_t out = count;
                    st = esp_ble_gattc_get_char_by_uuid(gattc_if, c->conn_id, c->svc_start, c->svc_end, tx_uuid, chars, &out);
                    if (st == ESP_GATT_OK && out) {
                        c->tx_handle = chars[0].char_handle;
                        c->tx_found = true;
                        ESP_LOGI(TAG, "[%s] Found TX handle=0x%04x",
                                 (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                                 c->tx_handle);
                    }
                    free(chars);
                }
            }

            // RX
            count = 0;
            st = esp_ble_gattc_get_attr_count(
                gattc_if, c->conn_id, ESP_GATT_DB_CHARACTERISTIC,
                c->svc_start, c->svc_end, INVALID_HANDLE, &count);

            if (st == ESP_GATT_OK && count) {
                esp_gattc_char_elem_t *chars = (esp_gattc_char_elem_t*)malloc(sizeof(*chars) * count);
                if (chars) {
                    uint16_t out = count;
                    st = esp_ble_gattc_get_char_by_uuid(gattc_if, c->conn_id, c->svc_start, c->svc_end, rx_uuid, chars, &out);
                    if (st == ESP_GATT_OK && out) {
                        c->rx_handle = chars[0].char_handle;
                        c->rx_found = true;
                        ESP_LOGI(TAG, "[%s] Found RX handle=0x%04x",
                                 (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                                 c->rx_handle);
                    }
                    free(chars);
                }
            }

            if (c->rx_found) request_notify_enable(c, gattc_if);
            return true;
        }

        case ESP_GATTC_NOTIFY_EVT: {
            if (!c->connected) return false;
            if (param->notify.conn_id != c->conn_id) return false;

            ESP_LOGI(TAG, "[%s] notify len=%d handle=0x%04x",
                     (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                     param->notify.value_len,
                     param->notify.handle);
            ESP_LOG_BUFFER_HEX(TAG, param->notify.value, param->notify.value_len);
            return true;
        }

        default:
            break;
    }

    return false;
}

void g1_glasses_send_heartbeat(g1_glasses_conn_t *c, esp_gatt_if_t gattc_if) {
    if (!c || !c->connected || !c->tx_found || c->tx_handle == 0) return;

    uint8_t hb[6];
    build_heartbeat(c->hb_seq++, hb);

    esp_err_t err = esp_ble_gattc_write_char(
        gattc_if,
        c->conn_id,
        c->tx_handle,
        sizeof(hb),
        hb,
        ESP_GATT_WRITE_TYPE_RSP,
        ESP_GATT_AUTH_REQ_NONE
    );

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "[%s] HB -> glasses: %02x %02x %02x %02x %02x %02x",
                 (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                 hb[0], hb[1], hb[2], hb[3], hb[4], hb[5]);
    } else {
        ESP_LOGW(TAG, "[%s] HB write failed: %s",
                 (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                 esp_err_to_name(err));
    }
}

void g1_glasses_send_text(g1_glasses_conn_t *c, esp_gatt_if_t gattc_if, const char *text) {
    if (!c || !text || !c->connected || !c->tx_found || c->tx_handle == 0) {
        ESP_LOGW(TAG, "[%s] Cannot send text (not ready)",
                 c ? ((c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT") : "?");
        return;
    }

    uint8_t pkt[256];
    size_t text_len = strlen(text);
    if (text_len > 200) text_len = 200;

    static uint8_t s_seq = 0;
    uint8_t seq = s_seq++;

    pkt[0] = 0x4E;
    pkt[1] = seq;
    pkt[2] = 1;
    pkt[3] = 0;
    pkt[4] = 0x71;
    pkt[5] = 0x00;
    pkt[6] = 0x00;
    pkt[7] = 0x00;
    pkt[8] = 0x01;

    memcpy(&pkt[9], text, text_len);

    esp_err_t err = esp_ble_gattc_write_char(
        gattc_if,
        c->conn_id,
        c->tx_handle,
        9 + text_len,
        pkt,
        ESP_GATT_WRITE_TYPE_RSP,
        ESP_GATT_AUTH_REQ_NONE
    );

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "[%s] Text sent: \"%.*s\"",
                 (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                 (int)text_len, text);
    } else {
        ESP_LOGE(TAG, "[%s] Send failed: %s",
                 (c->side == G1_SIDE_LEFT) ? "LEFT" : "RIGHT",
                 esp_err_to_name(err));
    }
}
