#include <Zigbee.h>
#include "esp_ieee802154.h"
#include "esp_mac.h"
#include "zdo/esp_zigbee_zdo_command.h"

static ZigbeeSwitch light(1);
static uint8_t phase;
static unsigned long next_action;

static void print_ieee(const char *name, const uint8_t *wire_address) {
    Serial.printf("%s=", name);
    for (int i = 7; i >= 0; --i) Serial.printf("%02x", wire_address[i]);
    Serial.println();
}

static void leave_response(esp_zb_zdp_status_t status, void *) {
    Serial.printf("LEAVE_RESPONSE status=%d\n", int(status));
}

static void ieee_response(esp_zb_zdp_status_t status, esp_zb_zdo_ieee_addr_rsp_t *reply, void *context) {
    const char *stage = static_cast<const char *>(context);
    Serial.printf("IEEE_RESPONSE stage=%s status=%d\n", stage, int(status));
    if (status == ESP_ZB_ZDP_STATUS_SUCCESS && reply) print_ieee("LIGHT_IEEE", reply->ieee_addr);
}

static void query_light_ieee(uint16_t short_address, char *stage) {
    esp_zb_zdo_ieee_addr_req_param_t request = {};
    request.dst_nwk_addr = short_address;
    request.addr_of_interest = short_address;
    esp_zb_zdo_ieee_addr_req(&request, ieee_response, stage);
}

void setup() {
    Serial.begin(115200);
    light.setManufacturerAndModel("M5Stack", "LeaveProbe");
    Zigbee.addEndpoint(&light);
    Zigbee.setPrimaryChannelMask(1u << 15);
    Zigbee.setRebootOpenNetwork(180);
    if (!Zigbee.begin(ZIGBEE_COORDINATOR)) Serial.println("COORD_START_FAILED");
}

void loop() {
    delay(50);
    if (millis() < next_action || !light.bound()) return;
    if (phase == 0) {
        static char before[] = "before";
        uint8_t fuse[8] = {}, registers[8] = {}, stack[8] = {};
        esp_zb_lock_acquire(portMAX_DELAY);
        auto devices = light.getBoundDevices();
        if (devices.empty()) {
            esp_zb_lock_release();
            return;
        }
        const auto fuse_status = esp_read_mac(fuse, ESP_MAC_IEEE802154);
        const auto register_status = esp_ieee802154_get_extended_address(registers);
        esp_zb_get_long_address(stack);
        bool same = fuse_status == ESP_OK && register_status == ESP_OK;
        for (size_t i = 0; i < 8; ++i) same &= fuse[i] == registers[7 - i] && stack[i] == registers[i];
        Serial.printf("COORD_IEEE_MATCH=%d\n", same);
        query_light_ieee(devices.front()->short_addr, before);
        esp_zb_lock_release();
        next_action = millis() + 1500;
    } else if (phase == 1) {
        light.lightOn();
        next_action = millis() + 900;
    } else if (phase == 2) {
        light.lightOff();
        next_action = millis() + 900;
    } else if (phase == 3) {
        light.lightOn();
        next_action = millis() + 900;
    } else if (phase == 4) {
        esp_zb_zdo_mgmt_leave_req_param_t request = {};
        esp_zb_lock_acquire(portMAX_DELAY);
        auto devices = light.getBoundDevices();
        if (devices.empty()) {
            esp_zb_lock_release();
            return;
        }
        auto *device = devices.front();
        memcpy(request.device_address, device->ieee_addr, sizeof(request.device_address));
        request.dst_nwk_addr = device->short_addr;
        request.rejoin = 1;
        esp_zb_zdo_device_leave_req(&request, leave_response, nullptr);
        esp_zb_lock_release();
        Serial.println("LEAVE_REQUEST rejoin=1");
        next_action = millis() + 10000;
    } else if (phase == 5) {
        static char after[] = "after";
        esp_zb_lock_acquire(portMAX_DELAY);
        auto devices = light.getBoundDevices();
        if (devices.empty()) {
            esp_zb_lock_release();
            return;
        }
        query_light_ieee(devices.front()->short_addr, after);
        esp_zb_lock_release();
        next_action = millis() + 1500;
    } else if (phase == 6) {
        light.lightOff();
    } else {
        return;
    }
    ++phase;
}
