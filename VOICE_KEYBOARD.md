# XiaoZhi Voice Keyboard

This is a fork of [78/xiaozhi-esp32](https://github.com/78/xiaozhi-esp32) (MIT)
that turns the device into a **Bluetooth voice keyboard** for a PC/laptop:
speak to XiaoZhi, then press a button to type the recognized text into whatever
window is focused on the computer — like a wireless keyboard whose input method
is your voice.

```
Speak to XiaoZhi  →  cloud ASR → text on screen  →  press button  →  typed into the PC over BLE
```

## What was added on top of upstream

- **`main/voice_keyboard/ble_hid_keyboard.{h,cc}`** — a self-contained NimBLE
  **HID-over-GATT keyboard** (advertises as `Xiaozhi Voice KB`, Just-Works
  bonding, US-layout ASCII → HID keystroke mapping, dedicated typing task).
- **`main/application.{h,cc}`** — captures the latest STT result into
  `last_stt_text_`, exposed via `GetLastSttText()`.
- **`main/main.cc`** — starts the BLE keyboard at boot.
- **Board hooks** (`main/boards/xingzhi-cube-1.54tft-wifi/…cc`) — button actions.
- **`sdkconfig.defaults.esp32s3`** — enables NimBLE, selects English UI, disables
  the offline wake word, and tunes memory so Bluetooth and the cloud TLS
  connection coexist (see *Memory notes* below).

## Button mapping (boot/main button)

| Action | Function |
|---|---|
| Single click | Start/stop talking (dictate) |
| Double click | Type the last recognized sentence into the PC (+ space) |
| Long press | Send Enter |
| Triple click | Send Backspace |

## Building & flashing

Target board: **`xingzhi-cube-1.54tft-wifi`** (ESP32-S3). Requires **ESP-IDF ≥ 5.5.2**.

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash
```

Then pair "Xiaozhi Voice KB" from your computer's Bluetooth settings.

## Memory notes

Adding the BLE stack to this already memory-heavy firmware exhausts internal
SRAM, which breaks the TLS connection used for cloud speech recognition. The
fixes that make both coexist (all in `sdkconfig.defaults.esp32s3`):

- `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=256` — push small allocations to PSRAM.
- `CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP=y` — move Wi-Fi/LWIP buffers to PSRAM.
- NimBLE trimmed to peripheral-only, 1 connection, small buffers.
- Offline wake word disabled (`CONFIG_WAKE_WORD_DISABLED=y`) — not needed for
  button-triggered use.

## Limitations

- HID keystroke injection is **US-ASCII only**. Non-ASCII (Chinese, Arabic,
  emoji) is skipped — that would need a clipboard/paste-based PC helper app.
- Requires a working connection to XiaoZhi's speech cloud for recognition.

## License

MIT, inherited from the upstream project. See [LICENSE](LICENSE). Original
copyright © Shenzhen Xinzhi Future Technology Co., Ltd.
