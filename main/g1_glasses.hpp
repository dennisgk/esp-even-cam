#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "esp_gap_ble_api.h"
#include "esp_gattc_api.h"
#include "esp_bt_defs.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    G1_SIDE_LEFT = 0,
    G1_SIDE_RIGHT = 1,
} g1_side_t;

typedef struct {
    g1_side_t side;

    bool have_addr;
    esp_bd_addr_t bda;
    esp_ble_addr_type_t addr_type;

    bool connecting;
    bool connected;
    uint16_t conn_id;

    bool service_found;
    uint16_t svc_start;
    uint16_t svc_end;

    bool tx_found;
    bool rx_found;
    uint16_t tx_handle; // write to this for HB/text (per your protocol)
    uint16_t rx_handle; // subscribe for notify on this (per your protocol)

    // heartbeat
    TaskHandle_t hb_task;
    uint16_t hb_seq;
} g1_glasses_conn_t;

void g1_glasses_init(g1_glasses_conn_t *c, g1_side_t side);

// adv helpers (cache bda when name matches)
void g1_glasses_on_adv_report(g1_glasses_conn_t *c, const esp_ble_gap_cb_param_t *scan_rst,
                              const char *name_contains);

// attempt connect (returns true if started)
bool g1_glasses_request_connect(g1_glasses_conn_t *c, esp_gatt_if_t gattc_if);

// feed gattc events (handles CONNECT/SEARCH/NOTIFY/MTU etc)
// returns true if this event belonged to this connection and was handled
bool g1_glasses_on_gattc_event(g1_glasses_conn_t *c,
                               esp_gattc_cb_event_t event,
                               esp_gatt_if_t gattc_if,
                               esp_ble_gattc_cb_param_t *param);

// send heartbeat/text (safe no-op if not ready)
void g1_glasses_send_heartbeat(g1_glasses_conn_t *c, esp_gatt_if_t gattc_if);
void g1_glasses_send_text(g1_glasses_conn_t *c, esp_gatt_if_t gattc_if, const char *text);

#ifdef __cplusplus
}
#endif
