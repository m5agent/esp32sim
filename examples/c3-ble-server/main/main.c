// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdio.h>
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#ifdef CONFIG_IDF_TARGET_ESP32C6
#include <string.h>
#include "host/ble_store.h"

// Pre-provisioned bond for the isolated virtual LE central fixture.
static int read_test_bond(int kind, const union ble_store_key *key, union ble_store_value *value)
{
    static const uint8_t peer[] = {1, 0, 0, 0, 0, 2};
    static const uint8_t ltk[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    if (kind != BLE_STORE_OBJ_TYPE_OUR_SEC || key->sec.idx ||
        key->sec.peer_addr.type != BLE_ADDR_PUBLIC ||
        memcmp(key->sec.peer_addr.val, peer, sizeof(peer)) != 0) {
        return BLE_HS_ENOENT;
    }
    value->sec = (struct ble_store_value_sec){
        .peer_addr = key->sec.peer_addr, .key_size = sizeof(ltk), .ltk_present = 1, .sc = 1,
    };
    memcpy(value->sec.ltk, ltk, sizeof(ltk));
    puts("server: test bond matched");
    return 0;
}
#endif

static const ble_uuid128_t service = BLE_UUID128_INIT(
    0x4b,0x91,0x31,0xc3,0xc9,0xc5,0xcc,0x8f,0x9e,0x45,0xb5,0x1f,0x01,0xc2,0xaf,0x4f);
static const ble_uuid128_t characteristic = BLE_UUID128_INIT(
    0xa8,0x26,0x1b,0x36,0x07,0xea,0xf5,0xb7,0x88,0x46,0xe1,0x36,0x3e,0x48,0xb5,0xbe);
static int read_value(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctx, void *arg)
{
    (void)conn; (void)attr; (void)arg;
#ifdef CONFIG_IDF_TARGET_ESP32C6
    puts("server: characteristic read");
#endif
    const char value[] = "Hello World says Neil";
    return os_mbuf_append(ctx->om, value, sizeof(value)-1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}
static const struct ble_gatt_svc_def services[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &service.u,
     .characteristics = (const struct ble_gatt_chr_def[]) {
         {.uuid = &characteristic.u, .access_cb = read_value, .flags = BLE_GATT_CHR_F_READ}, {0}}},
    {0}
};
static void advertise(void);
static int gap(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    if (event->type == BLE_GAP_EVENT_DISCONNECT) {
        printf("server: disconnected reason=%d\n", event->disconnect.reason);
        advertise();
    } else if (event->type == BLE_GAP_EVENT_CONNECT) {
        printf("server: connect status=%d\n", event->connect.status);
        if (event->connect.status) advertise();
    }
#ifdef CONFIG_IDF_TARGET_ESP32C6
    else if (event->type == BLE_GAP_EVENT_ENC_CHANGE) {
        printf("server: encryption status=%d\n", event->enc_change.status);
    }
#endif
    return 0;
}
static void advertise(void)
{
    uint8_t address_type;
    assert(ble_hs_id_infer_auto(0, &address_type) == 0);
    const struct ble_hs_adv_fields fields = {.flags = 6, .uuids128 = (ble_uuid128_t *)&service,
        .num_uuids128 = 1, .uuids128_is_complete = 1};
    const char name[] = "BLE Server Example";
    const struct ble_hs_adv_fields response = {.name = (uint8_t *)name,
        .name_len = sizeof(name)-1, .name_is_complete = 1};
    assert(ble_gap_adv_set_fields(&fields) == 0);
    assert(ble_gap_adv_rsp_set_fields(&response) == 0);
    const struct ble_gap_adv_params params = {.conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN, .itvl_min = 0xa0, .itvl_max = 0xa0, .channel_map = 7};
    assert(ble_gap_adv_start(address_type, NULL, BLE_HS_FOREVER, &params, gap, NULL) == 0);
    puts("server: advertising");
}
static void synced(void)
{
#ifdef CONFIG_IDF_TARGET_ESP32C6
    // IDF v5.5.5 NimBLE initializes the default store during host startup
    // (ble_hs_pvcy_ensure_started). Install the fixture after that setup.
    ble_hs_cfg.store_read_cb = read_test_bond;
#endif
    advertise();
}

static void host(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}
void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nimble_port_init());
    ble_svc_gap_init();
    ble_svc_gatt_init();
    assert(ble_gatts_count_cfg(services) == 0);
    assert(ble_gatts_add_svcs(services) == 0);
#ifdef CONFIG_IDF_TARGET_ESP32C6
    // The isolated virtual central starts encryption with the pre-provisioned
    // bond: enable LE security so the host answers LL_ENC_REQ from that LTK.
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
#endif
    ble_hs_cfg.sync_cb = synced;
    nimble_port_freertos_init(host);
}
