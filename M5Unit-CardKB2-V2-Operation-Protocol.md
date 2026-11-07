# M5Unit CardKB2 V2 操作说明与通信协议

本文档按当前固件实现整理，适用于 `FIRMWARE_VERSION = 0x02` 的 Unit CardKB2 Factory 固件。

## 1. 固件版本

当前程序定义的固件版本为：

```c
#define FIRMWARE_VERSION 0x02
```

版本可通过两种方式读取：

| 接口 | 方法 | 返回 |
| --- | --- | --- |
| I2C | 先写寄存器 `0xF1`，再读 1 字节 | `0x02` |
| 产测 UART | 发送 `AT+VERSION?` | `+VERSION:0x02\r\n` |

## 2. 工作模式

固件支持 5 种内部模式：

| 模式值 | 模式 | 说明 | 是否保存到 NVS |
| --- | --- | --- | --- |
| `1` | I2C | 默认模式，通过 I2C 输出 ASCII 按键 | 是 |
| `2` | UART | 通过 UART 输出按键索引和按下/释放帧 | 是 |
| `3` | ESP-NOW | 通过 ESP-NOW 广播按键索引和按下/释放帧 | 是 |
| `4` | BLE HID | 作为 BLE HID 键盘输出 | 是 |
| `5` | PRODTEST | 产测模式，通过 UART 执行 AT 命令和上报按键 | 否 |

上电后从 NVS 读取保存的模式；如果无有效值，默认进入 I2C 模式。

### 2.1 按键切换模式

按住 `Fn + Sym`，再按顶部数字键：

| 组合键 | 切换到 |
| --- | --- |
| `Fn + Sym + 1` | I2C |
| `Fn + Sym + 2` | UART |
| `Fn + Sym + 3` | ESP-NOW |
| `Fn + Sym + 4` | BLE HID |

切换模式后，固件会清除 `Fn`、`Sym`、`Aa` 相关状态，并刷新 RGB LED。随后白灯闪烁提示当前模式：

| 模式 | 白灯闪烁次数 |
| --- | --- |
| I2C | 1 |
| UART | 2 |
| ESP-NOW | 3 |
| BLE HID | 4 |
| PRODTEST | 5 |

## 3. RGB 状态指示

当前实现中的 RGB 状态如下：

| 状态 | LED |
| --- | --- |
| `Fn` 按住 | 红色 |
| `Aa` 一次性大写 / 大写锁定 / 按住 | 绿色 |
| `Sym` 符号模式开启 | 蓝色 |

多个状态同时存在时颜色叠加，例如 `Fn + Aa` 为黄色，`Aa + Sym` 为青色。

## 4. 按键索引与键盘布局

键盘矩阵为 4 行 x 11 列，按键索引计算方式：

```text
key_id = row * 11 + col
```

| 行/列 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| row 0 | `0` 1 | `1` 2 | `2` 3 | `3` 4 | `4` 5 | `5` 6 | `6` 7 | `7` 8 | `8` 9 | `9` 0 | `10` NC |
| row 1 | `11` q | `12` w | `13` e | `14` r | `15` t | `16` y | `17` u | `18` i | `19` o | `20` p | `21` Del |
| row 2 | `22` Aa | `23` a | `24` s | `25` d | `26` f | `27` g | `28` h | `29` j | `30` k | `31` l | `32` Enter |
| row 3 | `33` Fn | `34` Sym | `35` z | `36` x | `37` c | `38` v | `39` b | `40` n | `41` m | `42` Space | `43` NC |

特殊键：

| key_id | 名称 |
| --- | --- |
| `22` | Aa |
| `33` | Fn |
| `34` | Sym |
| `0` | `Fn + 1` 时作为 ESC |
| `25` | `Fn + D` 时作为 Up |
| `35` | `Fn + Z` 时作为 Left |
| `36` | `Fn + X` 时作为 Down |
| `37` | `Fn + C` 时作为 Right |

## 5. 字符输入规则

### 5.1 普通字符表

I2C 和 BLE HID 模式会按当前字符表输出 ASCII/HID。UART 和 ESP-NOW 模式只输出 `key_id`，不直接输出 ASCII。

| 行/列 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| row 0 | `1` | `2` | `3` | `4` | `5` | `6` | `7` | `8` | `9` | `0` | - |
| row 1 | `q` | `w` | `e` | `r` | `t` | `y` | `u` | `i` | `o` | `p` | BS |
| row 2 | Aa | `a` | `s` | `d` | `f` | `g` | `h` | `j` | `k` | `l` | LF |
| row 3 | Fn | Sym | `z` | `x` | `c` | `v` | `b` | `n` | `m` | Space | - |

### 5.2 Sym 字符表

单击 `Sym` 可切换符号模式；再次单击关闭。

| 行/列 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| row 0 | `!` | `@` | `#` | `$` | `%` | `^` | `&` | `*` | `(` | `)` | - |
| row 1 | `~` | `` ` `` | `?` | `\` | `/` | `|` | `_` | `-` | `+` | `=` | BS |
| row 2 | Aa | `{` | `}` | `^` | `[` | `]` | `"` | `'` | `;` | `:` | LF |
| row 3 | Fn | Sym | `Z` | `X` | `C` | `<` | `>` | `,` | `.` | Space | - |

### 5.3 Aa 大小写

| 操作 | 行为 |
| --- | --- |
| 按住 `Aa` | 临时大写，松开后恢复 |
| 单击 `Aa` | 一次性大写，下一次非重复字母按键后清除 |
| 双击 `Aa` | 大写锁定；再次单击或双击可改变状态 |

在 UART / ESP-NOW 模式中，`Aa` 状态只影响设备端 LED 和内部状态，不改变输出帧中的 `key_id`。

### 5.4 按键重复

除 `Aa`、`Fn`、`Sym` 外，其他按键支持长按重复：

| 项目 | 时间 |
| --- | --- |
| 首次重复延迟 | 300 ms |
| 重复间隔 | 50 ms |

重复事件表现为额外的 press 事件，不会额外生成 release 事件。

## 6. I2C 协议

I2C 从机配置：

| 项目 | 值 |
| --- | --- |
| 地址 | `0x5F` |
| SCL | GPIO 25 |
| SDA | GPIO 26 |
| TX/RX buffer | 32 bytes |
| 按键队列 | 32 bytes ring buffer |

### 6.1 读取按键

直接读取 I2C 1 字节：

| 返回值 | 含义 |
| --- | --- |
| `0x00` | 无按键 |
| 其他 | ASCII 按键值 |

I2C 模式只在按键 press 时入队 ASCII。release 事件不会入队。

### 6.2 读取固件版本

流程：

```text
I2C write: 0xF1
I2C read : 1 byte
```

返回：

```text
0x02
```

### 6.3 进入产测模式

流程：

```text
I2C write: 0xF0 0x01
```

设备会切换到 PRODTEST 模式。退出产测模式需要切换到 I2C / UART / ESP-NOW / BLE HID 中任一普通模式。

## 7. UART 按键协议

UART 配置：

| 项目 | 值 |
| --- | --- |
| UART | `UART_NUM_1` |
| TX | GPIO 25 |
| RX | GPIO 26 |
| 波特率 | 115200 |
| 数据格式 | 8N1，无硬件流控 |

UART 模式下，所有 press / release 事件通过 5 字节帧输出：

```text
[0] HEAD     = 0xAA
[1] LEN      = 0x03
[2] KEY_ID   = 0x00..0x2B
[3] STATE    = 0x01 press, 0x02 release
[4] CHECKSUM = (LEN + KEY_ID + STATE) & 0xFF
```

示例：

| 事件 | 帧 |
| --- | --- |
| key `0` press | `AA 03 00 01 04` |
| key `0` release | `AA 03 00 02 05` |
| key `23` press | `AA 03 17 01 1B` |
| key `23` release | `AA 03 17 02 1C` |

### 7.1 多键输出协议

UART 模式的多键输出是事件流协议，不是全量状态协议。固件不会一次性发送“当前所有按下键”的 bitmap 或 key list，而是在每个按键状态变化时发送一帧：

```text
按下某键   -> 发送该 key_id 的 press 帧
松开某键   -> 发送该 key_id 的 release 帧
多个键同时按住 -> 主机根据多帧事件维护 pressed key set
```

主机侧应维护一个按键集合：

```text
收到 STATE = 0x01: pressed_set.add(KEY_ID)
收到 STATE = 0x02: pressed_set.remove(KEY_ID)
```

示例：同时按住 `a` 和 `s`，再依次松开：

| 动作 | key_id | UART 帧 | 主机当前 pressed set |
| --- | --- | --- | --- |
| 按下 `a` | `23` | `AA 03 17 01 1B` | `{23}` |
| 按下 `s` | `24` | `AA 03 18 01 1C` | `{23, 24}` |
| 松开 `a` | `23` | `AA 03 17 02 1C` | `{24}` |
| 松开 `s` | `24` | `AA 03 18 02 1D` | `{}` |

长按重复时，固件会周期性发送同一个 `KEY_ID` 的额外 press 帧，不发送额外 release。主机如果只维护多键状态集合，重复 press 应视为该键仍处于按下状态；如果需要字符连发，可把重复 press 作为 repeat 输入事件处理。

`Aa`、`Fn`、`Sym` 本身也会先按普通 key event 输出 press/release 帧，然后固件再更新内部修饰状态；主机若需要识别组合键语义，也应基于事件流自行维护 `Fn`、`Sym` 等按下状态。

### 7.2 UART 下的 Fn + 1 / ESC

当前 v2 实现中，UART 模式下 `Fn + 1` 的 ESC 使用标准 5 字节帧输出，不再发送裸 `0x1B`：

```text
AA 03 00 01 04
```

松开 `1` 时会按普通 release 路径输出：

```text
AA 03 00 02 05
```

主机侧需要结合 `Fn` 的状态判断该 `key_id = 0` 是普通 `1` 还是 `Fn + 1` 的 ESC 语义。

## 8. ESP-NOW 协议

ESP-NOW 配置：

| 项目 | 值 |
| --- | --- |
| Wi-Fi 模式 | STA |
| Channel | `0` |
| 目标 MAC | `FF:FF:FF:FF:FF:FF` 广播 |
| 加密 | false |

ESP-NOW 按键帧格式与 UART 按键帧一致：

```text
[0] HEAD     = 0xAA
[1] LEN      = 0x03
[2] KEY_ID   = 0x00..0x2B
[3] STATE    = 0x01 press, 0x02 release
[4] CHECKSUM = (LEN + KEY_ID + STATE) & 0xFF
```

### 8.1 ESP-NOW 多键输出协议

ESP-NOW 的多键输出方式与 UART 相同，也是按键事件流：

```text
press  -> 广播该 key_id 的 press 帧
release -> 广播该 key_id 的 release 帧
```

接收端需要按 `STATE` 维护当前按下集合。ESP-NOW 不保证应用层一定收到每个广播包，因此如果接收端需要强一致的多键状态，应考虑超时清理或上层重同步策略。

### 8.2 当前实现注意事项

当前代码中，`Fn + 1` 的特殊 ESC 分支只处理 I2C、BLE HID、UART，没有处理 ESP-NOW。实际行为为：

| 操作 | ESP-NOW 输出 |
| --- | --- |
| 按下 `Fn` | 发送 `key_id = 33` press |
| 按下 `1` | 不发送 `key_id = 0` press |
| 松开 `1` | 发送 `key_id = 0` release |
| 松开 `Fn` | 发送 `key_id = 33` release |

因此 ESP-NOW 接收端不要把 `Fn + 1` 视为完整的 ESC press/release 事件，除非固件后续补齐该分支。

## 9. BLE HID 模式

BLE HID 模式下设备作为 BLE 键盘工作。

| 项目 | 值 |
| --- | --- |
| 设备名 | `CardKB2-XXXX`，后缀为 BT MAC 最后 2 字节 |
| Manufacturer | `M5Stack` |
| Vendor ID | `0x16C0` |
| Product ID | `0x05DF` |
| HID Report ID | `1` |

字符按键通过 HID keyboard report 发送，发送后立即发送空 report 释放。

特殊组合键：

| 组合键 | BLE HID 输出 |
| --- | --- |
| `Fn + 1` | ESC (`0x29`) |
| `Fn + D` | Up (`0x52`) |
| `Fn + Z` | Left (`0x50`) |
| `Fn + X` | Down (`0x51`) |
| `Fn + C` | Right (`0x4F`) |

断开 BLE 连接时，固件会清除所有按键保持状态并暂停按键重复任务，避免断开后继续自动输入。

## 10. 产测模式 UART AT 协议

产测模式使用 UART1，参数同 UART 模式：GPIO25 TX、GPIO26 RX、115200、8N1。

进入产测模式后，设备初始化 UART 接收任务并输出：

```text
+READY\r\n
```

### 10.1 AT 命令

| 命令 | 响应 | 说明 |
| --- | --- | --- |
| `AT+VERSION?` | `+VERSION:0x02\r\n` | 查询固件版本 |
| `AT+WIFI=SSID,PASSWORD` | `+WIFI:CONNECTING\r\n`，后续成功 `+WIFI:CONNECTED,<rssi>\r\n`，失败 `+WIFI:FAILED,max_retry\r\n` | 连接 Wi-Fi |
| `AT+WIFI=DISCONNECT` | `+WIFI:DISCONNECTED\r\n` | 断开 Wi-Fi |
| `AT+WIFI?` | `+WIFI:CONNECTED,<rssi>\r\n` / `+WIFI:CONNECTING\r\n` / `+WIFI:DISCONNECTED\r\n` | 查询 Wi-Fi 状态 |
| `AT+RGB=R,G,B` | `+RGB:OK\r\n` / `+RGB:ERROR\r\n` | 设置 RGB，`R/G/B` 为 `0..255` |
| `AT+FACTORY=0/1` | `+FACTORY:0\r\n` / `+FACTORY:1\r\n` | 设置产测 enable 标志 |
| `AT+FACTORY?` | `+FACTORY:0\r\n` / `+FACTORY:1\r\n` | 查询产测 enable 标志 |
| `AT+RGB_TEST=1` | `+RGB_TEST:STARTED\r\n` / `+RGB_TEST:ALREADY_RUNNING\r\n` | 启动红、绿、蓝、白、黑循环测试 |
| `AT+RGB_TEST=0` | `+RGB_TEST:STOPPED\r\n` / `+RGB_TEST:NOT_RUNNING\r\n` | 停止 RGB 测试 |
| 其他 | `+ERROR:UNKNOWN_CMD\r\n` | 未识别命令 |

Wi-Fi 连接成功返回的是 RSSI，不是 IP 地址。

### 10.2 按键上报

产测模式下，按键 press / release 会通过 UART 自动上报：

```text
+KEY:<index>,<event>\r\n
```

| 字段 | 说明 |
| --- | --- |
| `index` | 按键索引，范围 `0..43` |
| `event` | 按键事件值；当前注释约定 `0 = press`，`1 = release` |

示例：

```text
+KEY:22,0\r\n
+KEY:22,1\r\n
```

## 11. 构建、合并固件与烧录

构建：

```bash
cd src
idf.py set-target esp32c61
idf.py build
```

生成单文件固件：

```bash
esptool --chip esp32c61 merge-bin \
  -o UnitCardKB2-ESP32C61-Factory-V2_0x00.bin \
  --flash-mode dio \
  --flash-freq 80m \
  --flash-size 2MB \
  0x0 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0x10000 build/main.bin
```

烧录单文件固件：

```bash
esptool --chip esp32c61 -p /dev/ttyACM0 -b 1500000 write-flash 0x0 UnitCardKB2-ESP32C61-Factory-V2_0x00.bin
```
