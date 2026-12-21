# tfl-lamp-c3

ESP32-C3 + GC9A01 圆屏 TflLamp 协议红绿灯固件，带语音唤醒、蜂鸣器、温湿度、电子相册和 BLE OTA。

## 编译

推送到 `main` 后 GitHub Actions 自动编译，产物：

- `TflLamp_APP.bin`：蓝牙 OTA / 仅应用，地址 `0x10000`
- `TflLamp_USB.bin`：USB 完整烧录，地址 `0x0`
