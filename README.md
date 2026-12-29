# tfl-lamp-c3

ESP32-C3 + GC9A01 圆屏 TflLamp 协议红绿灯固件，带语音唤醒、蜂鸣器、温湿度、电子相册和 BLE OTA。

## 编译

推送到 `main` 后 GitHub Actions 自动编译，产物：

- `TflLamp_APP.bin`：蓝牙 OTA / 仅应用，地址 `0x10000`
- `TflLamp_USB.bin`：USB 完整烧录，地址 `0x0`

## 协议

- BLE OTA 升级协议：[docs/BLE_OTA_PROTOCOL.md](docs/BLE_OTA_PROTOCOL.md)
- 数据通道：NUS `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`，广播名 `TflLamp`
