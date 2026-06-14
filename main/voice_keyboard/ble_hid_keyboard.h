#ifndef VOICE_KEYBOARD_BLE_HID_KEYBOARD_H_
#define VOICE_KEYBOARD_BLE_HID_KEYBOARD_H_

#include <string>
#include <atomic>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// A minimal BLE HID keyboard built on NimBLE (HID-over-GATT).
//
// It advertises as a Bluetooth Low Energy keyboard so a laptop/phone can pair
// with it like any wireless keyboard. Text queued via TypeText() is converted
// to US-layout HID keystrokes and sent to the connected host.
//
// Only ASCII is supported (the inherent limit of HID keystroke injection noted
// in voice keyboard.md). Non-ASCII characters are skipped.
class BleHidKeyboard {
public:
    static BleHidKeyboard& GetInstance();

    // Initialise the BLE controller + NimBLE host and start advertising.
    // Safe to call once during boot. device_name is what the host shows.
    void Start(const char* device_name);

    // True once a host has connected (and, for typing, paired/encrypted).
    bool IsConnected() const { return conn_handle_ != 0xFFFF; }

    // Queue a UTF-8 string to be typed. ASCII is sent as keystrokes; other
    // code points are skipped. Returns immediately; typing happens on a task.
    void TypeText(const std::string& utf8);

    // Convenience single keys.
    void SendEnter();
    void SendBackspace();

    // ---- internal, used by C-style NimBLE callbacks ----
    void OnHostSync();
    void OnConnect(uint16_t conn_handle);
    void OnDisconnect();
    void OnEncryptionChanged(bool encrypted);

private:
    BleHidKeyboard() = default;
    void StartAdvertising();
    static void HostTask(void* param);
    static void TypingTask(void* param);
    void SendReport(uint8_t modifier, uint8_t keycode);

    std::atomic<uint16_t> conn_handle_{0xFFFF};
    std::atomic<bool> encrypted_{false};
    uint8_t own_addr_type_ = 0;
    QueueHandle_t typing_queue_ = nullptr;
    char device_name_[32] = {0};
};

#endif  // VOICE_KEYBOARD_BLE_HID_KEYBOARD_H_
