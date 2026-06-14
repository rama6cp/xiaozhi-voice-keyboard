#include "ble_hid_keyboard.h"

#include <cstring>

#include <esp_log.h>
#include <freertos/task.h>

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/ble_hs_mbuf.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "host/ble_store.h"
#include "os/os_mbuf.h"

// Provided by the NimBLE config store module (no public header in IDF).
extern "C" void ble_store_config_init(void);

#define TAG "BleHidKeyboard"

namespace {

// ---- HID keyboard report descriptor (report-protocol, 1 report id) ----
// 8-byte input report: [modifier][reserved][keycode x6]
// 1-byte output report: LED state
const uint8_t kReportMap[] = {
    0x05, 0x01,  // Usage Page (Generic Desktop)
    0x09, 0x06,  // Usage (Keyboard)
    0xA1, 0x01,  // Collection (Application)
    0x85, 0x01,  //   Report ID (1)
    0x05, 0x07,  //   Usage Page (Keyboard/Keypad)
    0x19, 0xE0,  //   Usage Minimum (Left Control)
    0x29, 0xE7,  //   Usage Maximum (Right GUI)
    0x15, 0x00,  //   Logical Minimum (0)
    0x25, 0x01,  //   Logical Maximum (1)
    0x75, 0x01,  //   Report Size (1)
    0x95, 0x08,  //   Report Count (8)
    0x81, 0x02,  //   Input (Data, Variable, Absolute) ; modifier byte
    0x95, 0x01,  //   Report Count (1)
    0x75, 0x08,  //   Report Size (8)
    0x81, 0x01,  //   Input (Constant) ; reserved byte
    0x95, 0x05,  //   Report Count (5)
    0x75, 0x01,  //   Report Size (1)
    0x05, 0x08,  //   Usage Page (LEDs)
    0x19, 0x01,  //   Usage Minimum (Num Lock)
    0x29, 0x05,  //   Usage Maximum (Kana)
    0x91, 0x02,  //   Output (Data, Variable, Absolute) ; LED report
    0x95, 0x01,  //   Report Count (1)
    0x75, 0x03,  //   Report Size (3)
    0x91, 0x01,  //   Output (Constant) ; LED padding
    0x95, 0x06,  //   Report Count (6)
    0x75, 0x08,  //   Report Size (8)
    0x15, 0x00,  //   Logical Minimum (0)
    0x25, 0x65,  //   Logical Maximum (101)
    0x05, 0x07,  //   Usage Page (Keyboard/Keypad)
    0x19, 0x00,  //   Usage Minimum (0)
    0x29, 0x65,  //   Usage Maximum (101)
    0x81, 0x00,  //   Input (Data, Array) ; keycodes
    0xC0         // End Collection
};

// HID Information: bcdHID=0x0111, country=0, flags=RemoteWake|NormallyConnectable
const uint8_t kHidInfo[] = {0x11, 0x01, 0x00, 0x03};
// PnP ID: vendor source = USB(0x02), VID=0x303A (Espressif), PID=0x0001, ver=0x0100
const uint8_t kPnpId[] = {0x02, 0x3A, 0x30, 0x01, 0x00, 0x00, 0x01};
const char kManufacturer[] = "Xiaozhi";
// Report Reference descriptors: {report id, report type}  (1=input, 2=output)
const uint8_t kInputRef[] = {0x01, 0x01};
const uint8_t kOutputRef[] = {0x01, 0x02};

uint8_t g_protocol_mode = 0x01;      // 1 = report protocol
uint8_t g_battery_level = 100;       // percent
uint8_t g_input_report[8] = {0};     // current input report (returned on read)
// Filled in by NimBLE when the GATT services are started (handle of the input
// report characteristic value, used as the notification source).
uint16_t g_input_report_handle = 0;

// Wrapper so a single access callback can return any static buffer via arg.
struct StaticVal {
    const uint8_t* data;
    uint16_t len;
};
const StaticVal kVReportMap = {kReportMap, sizeof(kReportMap)};
const StaticVal kVHidInfo   = {kHidInfo, sizeof(kHidInfo)};
const StaticVal kVPnpId     = {kPnpId, sizeof(kPnpId)};
const StaticVal kVManuf     = {reinterpret_cast<const uint8_t*>(kManufacturer), sizeof(kManufacturer) - 1};
const StaticVal kVInputRef  = {kInputRef, sizeof(kInputRef)};
const StaticVal kVOutputRef = {kOutputRef, sizeof(kOutputRef)};
const StaticVal kVInputRpt  = {g_input_report, sizeof(g_input_report)};
const StaticVal kVProtoMode = {&g_protocol_mode, 1};
const StaticVal kVBattery   = {&g_battery_level, 1};

// 16-bit UUID constants. BLE_UUID16_DECLARE() can't be used inline in C++
// (it takes the address of a temporary), so we declare named lvalues here.
const ble_uuid16_t kUuidDis     = BLE_UUID16_INIT(0x180A);
const ble_uuid16_t kUuidPnp     = BLE_UUID16_INIT(0x2A50);
const ble_uuid16_t kUuidManuf   = BLE_UUID16_INIT(0x2A29);
const ble_uuid16_t kUuidBas     = BLE_UUID16_INIT(0x180F);
const ble_uuid16_t kUuidBatLvl  = BLE_UUID16_INIT(0x2A19);
const ble_uuid16_t kUuidHid     = BLE_UUID16_INIT(0x1812);
const ble_uuid16_t kUuidProto   = BLE_UUID16_INIT(0x2A4E);
const ble_uuid16_t kUuidRptMap  = BLE_UUID16_INIT(0x2A4B);
const ble_uuid16_t kUuidHidInfo = BLE_UUID16_INIT(0x2A4A);
const ble_uuid16_t kUuidHidCp   = BLE_UUID16_INIT(0x2A4C);
const ble_uuid16_t kUuidReport  = BLE_UUID16_INIT(0x2A4D);
const ble_uuid16_t kUuidRptRef  = BLE_UUID16_INIT(0x2908);

int GattAccess(uint16_t conn_handle, uint16_t attr_handle,
               struct ble_gatt_access_ctxt* ctxt, void* arg) {
    switch (ctxt->op) {
        case BLE_GATT_ACCESS_OP_READ_CHR:
        case BLE_GATT_ACCESS_OP_READ_DSC: {
            const StaticVal* v = static_cast<const StaticVal*>(arg);
            if (v == nullptr) return 0;
            int rc = os_mbuf_append(ctxt->om, v->data, v->len);
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        case BLE_GATT_ACCESS_OP_WRITE_CHR:
        case BLE_GATT_ACCESS_OP_WRITE_DSC:
            // Accept (and ignore) writes: protocol mode, control point, LED output.
            return 0;
        default:
            return BLE_ATT_ERR_UNLIKELY;
    }
}

const struct ble_gatt_svc_def kGattSvcs[] = {
    // ---- Device Information Service ----
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &kUuidDis.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &kUuidPnp.u,  // PnP ID
                .access_cb = GattAccess,
                .arg = const_cast<StaticVal*>(&kVPnpId),
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                .uuid = &kUuidManuf.u,  // Manufacturer Name
                .access_cb = GattAccess,
                .arg = const_cast<StaticVal*>(&kVManuf),
                .flags = BLE_GATT_CHR_F_READ,
            },
            {0},
        },
    },
    // ---- Battery Service ----
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &kUuidBas.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &kUuidBatLvl.u,  // Battery Level
                .access_cb = GattAccess,
                .arg = const_cast<StaticVal*>(&kVBattery),
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {0},
        },
    },
    // ---- HID Service ----
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &kUuidHid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &kUuidProto.u,  // Protocol Mode
                .access_cb = GattAccess,
                .arg = const_cast<StaticVal*>(&kVProtoMode),
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &kUuidRptMap.u,  // Report Map
                .access_cb = GattAccess,
                .arg = const_cast<StaticVal*>(&kVReportMap),
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
            },
            {
                .uuid = &kUuidHidInfo.u,  // HID Information
                .access_cb = GattAccess,
                .arg = const_cast<StaticVal*>(&kVHidInfo),
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                .uuid = &kUuidHidCp.u,  // HID Control Point
                .access_cb = GattAccess,
                .arg = nullptr,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &kUuidReport.u,  // Report (Input)
                .access_cb = GattAccess,
                .arg = const_cast<StaticVal*>(&kVInputRpt),
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid = &kUuidRptRef.u,  // Report Reference
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = GattAccess,
                        .arg = const_cast<StaticVal*>(&kVInputRef),
                    },
                    {0},
                },
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC |
                         BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &g_input_report_handle,
            },
            {
                .uuid = &kUuidReport.u,  // Report (Output)
                .access_cb = GattAccess,
                .arg = nullptr,
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid = &kUuidRptRef.u,  // Report Reference
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = GattAccess,
                        .arg = const_cast<StaticVal*>(&kVOutputRef),
                    },
                    {0},
                },
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE |
                         BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {0},
        },
    },
    {0},
};

// ---- ASCII -> HID usage id (US layout) ----
// Returns false if the character cannot be typed (non-ASCII / unsupported).
bool AsciiToHid(char c, uint8_t* modifier, uint8_t* keycode) {
    *modifier = 0;
    *keycode = 0;
    if (c >= 'a' && c <= 'z') { *keycode = 0x04 + (c - 'a'); return true; }
    if (c >= 'A' && c <= 'Z') { *modifier = 0x02; *keycode = 0x04 + (c - 'A'); return true; }
    if (c >= '1' && c <= '9') { *keycode = 0x1E + (c - '1'); return true; }
    if (c == '0') { *keycode = 0x27; return true; }
    switch (c) {
        case ' ':  *keycode = 0x2C; return true;
        case '\n': *keycode = 0x28; return true;  // Enter
        case '\r': *keycode = 0x28; return true;
        case '\t': *keycode = 0x2B; return true;
        case '-':  *keycode = 0x2D; return true;
        case '=':  *keycode = 0x2E; return true;
        case '[':  *keycode = 0x2F; return true;
        case ']':  *keycode = 0x30; return true;
        case '\\': *keycode = 0x31; return true;
        case ';':  *keycode = 0x33; return true;
        case '\'': *keycode = 0x34; return true;
        case '`':  *keycode = 0x35; return true;
        case ',':  *keycode = 0x36; return true;
        case '.':  *keycode = 0x37; return true;
        case '/':  *keycode = 0x38; return true;
        // Shifted symbols
        case '!':  *modifier = 0x02; *keycode = 0x1E; return true;
        case '@':  *modifier = 0x02; *keycode = 0x1F; return true;
        case '#':  *modifier = 0x02; *keycode = 0x20; return true;
        case '$':  *modifier = 0x02; *keycode = 0x21; return true;
        case '%':  *modifier = 0x02; *keycode = 0x22; return true;
        case '^':  *modifier = 0x02; *keycode = 0x23; return true;
        case '&':  *modifier = 0x02; *keycode = 0x24; return true;
        case '*':  *modifier = 0x02; *keycode = 0x25; return true;
        case '(':  *modifier = 0x02; *keycode = 0x26; return true;
        case ')':  *modifier = 0x02; *keycode = 0x27; return true;
        case '_':  *modifier = 0x02; *keycode = 0x2D; return true;
        case '+':  *modifier = 0x02; *keycode = 0x2E; return true;
        case '{':  *modifier = 0x02; *keycode = 0x2F; return true;
        case '}':  *modifier = 0x02; *keycode = 0x30; return true;
        case '|':  *modifier = 0x02; *keycode = 0x31; return true;
        case ':':  *modifier = 0x02; *keycode = 0x33; return true;
        case '"':  *modifier = 0x02; *keycode = 0x34; return true;
        case '~':  *modifier = 0x02; *keycode = 0x35; return true;
        case '<':  *modifier = 0x02; *keycode = 0x36; return true;
        case '>':  *modifier = 0x02; *keycode = 0x37; return true;
        case '?':  *modifier = 0x02; *keycode = 0x38; return true;
        default:   return false;
    }
}

}  // namespace

// ---- GAP event handling ----
static int GapEvent(struct ble_gap_event* event, void* arg);

BleHidKeyboard& BleHidKeyboard::GetInstance() {
    static BleHidKeyboard instance;
    return instance;
}

void BleHidKeyboard::OnHostSync() {
    // Determine the best address type and start advertising.
    int rc = ble_hs_id_infer_auto(0, &own_addr_type_);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto failed rc=%d", rc);
        return;
    }
    StartAdvertising();
}

void BleHidKeyboard::StartAdvertising() {
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.appearance = 0x03C1;  // HID Keyboard
    fields.appearance_is_present = 1;
    fields.name = reinterpret_cast<const uint8_t*>(device_name_);
    fields.name_len = strlen(device_name_);
    fields.name_is_complete = 1;
    static ble_uuid16_t hid_uuid = BLE_UUID16_INIT(0x1812);
    fields.uuids16 = &hid_uuid;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_set_fields rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params adv_params;
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(own_addr_type_, nullptr, BLE_HS_FOREVER,
                           &adv_params, GapEvent, this);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_start rc=%d", rc);
        return;
    }
    ESP_LOGI(TAG, "Advertising as BLE keyboard '%s'", device_name_);
}

void BleHidKeyboard::OnConnect(uint16_t conn_handle) {
    conn_handle_ = conn_handle;
    ESP_LOGI(TAG, "Host connected (conn=%u)", conn_handle);
}

void BleHidKeyboard::OnDisconnect() {
    conn_handle_ = 0xFFFF;
    encrypted_ = false;
    ESP_LOGI(TAG, "Host disconnected, re-advertising");
    StartAdvertising();
}

void BleHidKeyboard::OnEncryptionChanged(bool encrypted) {
    encrypted_ = encrypted;
    ESP_LOGI(TAG, "Link encryption: %s", encrypted ? "on" : "off");
}

static int GapEvent(struct ble_gap_event* event, void* arg) {
    auto* self = static_cast<BleHidKeyboard*>(arg);
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                self->OnConnect(event->connect.conn_handle);
            } else {
                self->OnDisconnect();  // failed -> restart advertising
            }
            return 0;
        case BLE_GAP_EVENT_DISCONNECT:
            self->OnDisconnect();
            return 0;
        case BLE_GAP_EVENT_ENC_CHANGE: {
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(event->enc_change.conn_handle, &desc) == 0) {
                self->OnEncryptionChanged(desc.sec_state.encrypted);
            }
            return 0;
        }
        case BLE_GAP_EVENT_SUBSCRIBE:
            ESP_LOGI(TAG, "SUBSCRIBE: attr=%d reason=%d cur_notify=%d (input handle=%d)",
                     event->subscribe.attr_handle, event->subscribe.reason,
                     event->subscribe.cur_notify, g_input_report_handle);
            return 0;
        case BLE_GAP_EVENT_MTU:
            return 0;
        case BLE_GAP_EVENT_REPEAT_PAIRING: {
            // Host lost its bond; delete ours and let it re-pair.
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
                ble_store_util_delete_peer(&desc.peer_id_addr);
            }
            return BLE_GAP_REPEAT_PAIRING_RETRY;
        }
        default:
            return 0;
    }
}

void BleHidKeyboard::SendReport(uint8_t modifier, uint8_t keycode) {
    if (conn_handle_ == 0xFFFF || g_input_report_handle == 0) {
        ESP_LOGW(TAG, "SendReport skipped: conn=%d handle=%d",
                 (int)conn_handle_, g_input_report_handle);
        return;
    }
    uint8_t report[8] = {modifier, 0, keycode, 0, 0, 0, 0, 0};
    memcpy(g_input_report, report, sizeof(report));
    struct os_mbuf* om = ble_hs_mbuf_from_flat(report, sizeof(report));
    if (om == nullptr) { ESP_LOGW(TAG, "mbuf alloc failed"); return; }
    int rc = ble_gatts_notify_custom(conn_handle_, g_input_report_handle, om);
    if (rc != 0) ESP_LOGW(TAG, "notify rc=%d", rc);
}

void BleHidKeyboard::TypingTask(void* param) {
    auto* self = static_cast<BleHidKeyboard*>(param);
    std::string* text = nullptr;
    while (true) {
        if (xQueueReceive(self->typing_queue_, &text, portMAX_DELAY) == pdTRUE && text != nullptr) {
            for (char c : *text) {
                uint8_t mod = 0, key = 0;
                if (!AsciiToHid(c, &mod, &key)) {
                    continue;  // skip non-ASCII / unsupported
                }
                self->SendReport(mod, key);          // key down
                vTaskDelay(pdMS_TO_TICKS(12));
                self->SendReport(0, 0);              // key up
                vTaskDelay(pdMS_TO_TICKS(12));
            }
            delete text;
            text = nullptr;
        }
    }
}

void BleHidKeyboard::TypeText(const std::string& utf8) {
    ESP_LOGI(TAG, "TypeText('%s') len=%d connected=%d", utf8.c_str(),
             (int)utf8.size(), IsConnected());
    if (typing_queue_ == nullptr) return;
    auto* copy = new std::string(utf8);
    if (xQueueSend(typing_queue_, &copy, 0) != pdTRUE) {
        delete copy;  // queue full, drop
    }
}

void BleHidKeyboard::SendEnter() { TypeText("\n"); }
void BleHidKeyboard::SendBackspace() {
    // 0x2A is Backspace; route through a tiny direct send.
    SendReport(0, 0x2A);
    vTaskDelay(pdMS_TO_TICKS(12));
    SendReport(0, 0);
}

void BleHidKeyboard::HostTask(void* param) {
    nimble_port_run();  // returns only on nimble_port_stop()
    nimble_port_freertos_deinit();
}

void BleHidKeyboard::Start(const char* device_name) {
    strncpy(device_name_, device_name, sizeof(device_name_) - 1);

    typing_queue_ = xQueueCreate(8, sizeof(std::string*));

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %d", err);
        return;
    }

    // Security: Just Works bonding so HID hosts (Windows/Android) will pair.
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sync_cb = []() { BleHidKeyboard::GetInstance().OnHostSync(); };
    ble_hs_cfg.reset_cb = [](int reason) {
        ESP_LOGW(TAG, "NimBLE host reset, reason=%d", reason);
    };

    ble_svc_gap_init();
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(kGattSvcs);
    if (rc != 0) { ESP_LOGE(TAG, "gatts_count_cfg rc=%d", rc); return; }
    rc = ble_gatts_add_svcs(kGattSvcs);
    if (rc != 0) { ESP_LOGE(TAG, "gatts_add_svcs rc=%d", rc); return; }
    // The input report value handle (g_input_report_handle) is filled in by
    // NimBLE when the GATT server starts, via the characteristic's val_handle.

    ble_svc_gap_device_name_set(device_name_);
    ble_svc_gap_device_appearance_set(0x03C1);

    ble_store_config_init();

    xTaskCreate(&BleHidKeyboard::TypingTask, "kb_type", 4096, this, 4, nullptr);
    nimble_port_freertos_init(&BleHidKeyboard::HostTask);
}
