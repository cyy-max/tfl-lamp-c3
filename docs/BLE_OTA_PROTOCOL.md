# BLE OTA 协议（v1）

ESP32-C3 圆屏固件（TflLamp / 高德桥接）手机蓝牙升级通道的协议说明。
按本文实现，任何手机端工具都能直接对接这两个固件；同理，其他 ESP32 固件也可照此实现接收端。

---

## 1. 角色与通道

| 项目 | 值 |
|---|---|
| OTA 服务 | `6E4F0001-7A2B-4C3D-9E8F-1A2B3C4D5E6F` |
| 控制特征 | `6E4F0002-7A2B-4C3D-9E8F-1A2B3C4D5E6F`（WRITE + NOTIFY） |
| 数据特征 | `6E4F0003-7A2B-4C3D-9E8F-1A2B3C4D5E6F`（WRITE / WRITE_NR） |
| CCCD | `00002902-0000-1000-8000-00805F9B34FB`（订阅控制特征通知） |

OTA 服务与红绿灯数据通道（NUS `6E400001…` / 兼容 `0000FFE0…`）完全分开，升级期间数据通道仍可写入，但固件会暂停刷屏。

固件广播名：TflLamp 固件为 `TflLamp`，高德桥接固件为 `Traffic Light`。扫描时以「带 6E4F0001 服务」作为 OTA 能力判定，不要只看名字。

---

## 2. 链路参数（提速的关键）

固件侧：

- `BLEDevice::setMTU(517)`
- `onConnect` 后请求连接参数：最短 7.5 ms、最长 15 ms、latency 0、超时 4 s（`updateConnParams(6, 12, 0, 400)`，单位为 1.25 ms 与 10 ms）

手机侧：

- 连接后 `requestConnectionPriority(CONNECTION_PRIORITY_HIGH)`
- `requestMtu(517)`，**必须等 onMtuChanged 回调再开始传输**
- 数据包用 `WRITE_TYPE_NO_RESPONSE`，按 `onCharacteristicWrite` 回调逐包推进，不 sleep、不等 notify
- 控制命令用 `WRITE_TYPE_DEFAULT`，写完等控制特征的通知

单包上限：Android `writeCharacteristic` 单次 512 字节（`MAX_ATTRIBUTE_LEN`，与 MTU 无关）。
数据帧头 4 字节，因此 **payload ≤ min(500, mtu - 3 - 4)**；取 500 留余量。

---

## 3. 帧格式

所有多字节整数均为小端（LE）。

### 3.1 控制帧（写 6E4F0002）

| 命令 | 帧 | 说明 |
|---|---|---|
| START | `0x01` + total(4) + crc32(4) | total 为 app-only 镜像字节数，允许范围 1024 ~ 0x180000；crc32 为整包 CRC-32（多项式 0xEDB88320，初值/终值取反，即标准 zlib CRC32） |
| END | `0x02` | 校验字节数与 CRC 后落盘、切换启动分区 |
| ABORT | `0x03` | 中止升级并回滚 |
| STATUS | `0x04` | 查询当前状态 |

### 3.2 数据帧（写 6E4F0003）

```
offset(4) + payload(N)
```

- `offset` 必须严格等于固件已接收的字节数，乱序或跳包会直接报错 `0x83/10`
- 单帧 payload ≤ 500 字节；固件内部攒满 4 KB 才写一次 Flash

### 3.3 通知帧（控制特征 notify，固定 10 字节）

```
type(1) + status(1) + a(4) + b(4)
```

| type | 含义 | a | b |
|---|---|---|---|
| `0x81` | START 成功 | total | 单槽上限 0x180000 |
| `0x82` | 升级成功，1.2 s 后重启 | 已收字节 | 实际 CRC32 |
| `0x83` | 失败 | 已收字节 / 相关值 | 错误码见下表 |
| `0x84` | ABORT 或 STATUS 应答 | status=1 表示升级中 | — |

错误码（`0x83` 的 status 字段）：

| 码 | 含义 |
|---|---|
| 1 | START 帧长度不足（< 9 字节） |
| 2 | 已有升级在进行中 |
| 3 | total 越界（< 1024 或 > 0x180000） |
| 4 | `Update.begin` 失败，a 返回底层错误码 |
| 5 | 未 START 就收到 END |
| 6 | 结束时应收字节数与 total 不符 |
| 7 | CRC32 校验不符 |
| 8 | `Update.end` 失败 |
| 9 | 未 START 就收到数据帧 |
| 10 | offset 不连续，a=已收字节，b=收到的 offset |
| 11 | 累计长度超过 total |
| 12 | 写 Flash 失败 |

---

## 4. 一次完整升级的时序

```
手机                          固件
 |-- 连接 + requestMtu(517) --->|
 |<--------- onMtuChanged -----|
 |-- START(01,total,crc) ------>|  Update.begin(total)
 |<--------- 0x81 -------------|
 |-- DATA(offset,payload) x N ->|  累加到 4KB 就 Update.write
 |   （WRITE_NR，逐包按回调发）    |  同步算 CRC32
 |-- END(02) ------------------>|  校验长度/CRC → 补写尾包 → Update.end(true)
 |<--------- 0x82 -------------|  1.2 s 后 ESP.restart()
```

失败任一步骤都会收到 `0x83`，手机端应停止发送并提示具体错误码。

---

## 5. 接收端实现要点（移植到别的固件）

1. **分区表必须双 app 槽 + otadata**（参考本仓库 `partitions.csv`：app0 0x10000 / app1 0x190000，各 1.5 MB），否则 `Update` 无法做 OTA 切换。
2. **4 KB 缓冲再写**：Flash 擦除粒度为 4 KB 扇区，逐包 `Update.write` 会反复搬运扇区，是旧版慢的主因。
3. **CRC32 用查表法**：256 项表在首次使用时初始化，避免在 BLE 回调里做逐位运算。
4. **升级中让出 CPU**：`loop()` 里提前 return，停止 SPI 刷屏、蜂鸣器和 DHT20 读取。
5. **只发三次通知**：START、成功、失败。频繁发进度通知会挤占数据通道，进度在手机端按 offset 本地计算。
6. **断连即中止**：`onDisconnect` 里 `Update.abort()`，避免半包镜像留在分区里。

---

## 6. 发送端实现要点（移植到别的 App/脚本）

```java
g.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH);
g.requestMtu(517);                       // 等 onMtuChanged
int chunk = Math.min(500, mtu - 3 - 4);
// 每帧：offset(4 LE) + payload；WRITE_TYPE_NO_RESPONSE
// 写完一帧在 onCharacteristicWrite 回调里发下一帧
```

- 用 app-only 镜像（从 `0x10000` 起的 `firmware.bin`），不要用 USB 合并整包
- CRC32 必须真的对镜像算一遍再写进 START
- 传输中断后重新 START 即可，固件会重新 `Update.begin`

---

## 7. 速度参考

BLE 1M PHY、上述参数下实测约 30–60 KB/s：

| 镜像大小 | 预计耗时 |
|---|---|
| 150–300 KB | 5–10 s |
| 1.2 MB（本项目 app-only） | 20–40 s |

如果 1.2 MB 的包几秒钟就提示成功，通常是长度或 CRC 未校验通过就回了成功通知；用串口日志核对 `[OTA] START total=...` 与 `[OTA] SUCCESS` 的字节数即可确认。
