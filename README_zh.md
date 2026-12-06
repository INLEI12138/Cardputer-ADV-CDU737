# CDU737 — M5Stack Cardputer ADV 上的波音 737 CDU 模拟器

[English](README.md) | **中文**

![封面](docs/cover.png)

CDU737 把 M5Stack Cardputer ADV 变成一台口袋里的波音 737-800 FMC 控制显示组件（CDU）。它能走完整套起飞前准备（IDENT → POS INIT → RTE → PERF INIT → N1 LIMIT → TAKEOFF REF），可以编辑 LEGS 航段、做直飞，有真机的 MOD / EXEC / ERASE 流程和草稿行提示。接上 GPS 后会显示实时位置和 UTC 时间，飞行中自动切换航点。也可以从 SD 卡导入你自己的飞行计划。

> 内置导航数据库、N1、V 速度、配平和油耗都是近似的演示值，仅供娱乐和学习，**绝对不能用于真实飞行导航**。

## 功能

- 在 240×135 屏幕上按 CDU 的 24×14 格式排版，使用航电字体 B612 Mono：小字标签、大字数据、青色预测值、品红色当前航点。
- 页面：IDENT、INIT/REF INDEX、POS INIT / POS REF / GPS STATUS、RTE、DEP/ARR、LEGS、PERF INIT、N1 LIMIT、TAKEOFF REF、APPROACH REF、CLB / CRZ / DES、PROG、HOLD、FIX INFO、REF NAV DATA、FPL IMPORT、KEY MAP。
- 航路编辑：公司航路、VIA/TO 输入、插入/删除航点、直飞，速度/高度限制（`250/10000`、`/FL240`、`/5000A`）。
- 航路修改后显示 MOD，EXEC 灯亮，按 EXEC 生效，按 ERASE 撤销。
- 每段航路按大圆航线计算航向和距离，并预测爬升、巡航、下降各段的速度和高度。
- **GPS**（Cap LoRa-1262 或任何 NMEA 接收机）：实时位置、UTC 日期时间、地速、航迹、高度。距离和 ETA 从当前位置算起，航点自动切换。
- **从 SD 卡导入飞行计划**：X-Plane `.fms`（SimBrief 可导出）、Garmin `.fpl`、纯文本航路。带坐标的航点和机场会自动加入数据库。
- 自定义导航数据文件（`/cdu/navdata.txt`），可以加入自己的航点和机场。
- 屏幕左右两侧的 (1)–(6) 标出每一行对应的行选键。

## 截图

| | | |
|---|---|---|
| ![](docs/screens/02_pos_init.png) POS INIT（GPS 已定位） | ![](docs/screens/06_legs.png) RTE LEGS | ![](docs/screens/08_takeoff_ref.png) TAKEOFF REF |
| ![](docs/screens/04_fpl_import.png) FPL IMPORT | ![](docs/screens/10_prog.png) PROGRESS（飞行中） | ![](docs/screens/03_gps_status.png) GPS STATUS |
| ![](docs/screens/07_perf_init.png) PERF INIT | ![](docs/screens/11_direct_to.png) 直飞（MOD） | ![](docs/screens/12_key_map.png) KEY MAP |

## 安装

- **Launcher（SD 卡）**：把 `firmware/CDU737-Cardputer.bin` 复制到 SD 卡，在 Launcher 里安装。
- **M5Burner**：搜索 **CDU737**。
- **整片烧录（esptool）**：把 `firmware/CDU737-Cardputer-full.bin` 烧到偏移 `0x0`。

## 按键

CDU 屏幕两侧各有 6 个行选键（LSK），在 Cardputer 上是按住 **opt** 再按数字行。在机器上按 **fn + k** 随时可以查看这张表。

| CDU 按键 | Cardputer ADV |
|---|---|
| 左行选键 1–6 | `opt` + `1` … `6` |
| 右行选键 1–6 | `opt` + `7` `8` `9` `0` `-` `=` |
| 回主页面（INIT/REF INDEX） | `fn` + `esc` |
| INIT REF / RTE / LEGS / DEP ARR | `fn` + `i` / `r` / `l` / `d` |
| CLB / CRZ / DES | `fn` + `c` / `z` / `e` |
| PROG / N1 LIMIT / HOLD / FIX | `fn` + `p` / `n` / `h` / `f` |
| MENU | `tab` 或 `fn` + `m` |
| 上一页 / 下一页 | `fn` + `,` / `fn` + `/`（左右方向键） |
| GPS STATUS / FPL IMPORT / KEY MAP | `fn` + `g` / `o` / `k` |
| 屏幕亮度 + / − | `fn` + `;` / `fn` + `.`（上下方向键） |
| EXEC | `enter` |
| CLR（长按全清） | `del` |
| DEL | `fn` + `del` |
| +/− | `-` |
| 字母、数字、`.` `/` 空格 | 直接输入 |

**输入方法**：先在草稿行（最底下一行）打字，再按要填写的那一栏旁边的行选键。草稿行为空时按行选键，会把那一栏的内容复制到草稿行。要清空某一栏，先按 `fn` + `del`（草稿行出现 `DELETE`），再按那一栏的行选键。修改航路后，草稿行右端会亮起 `EXEC` 标签：按 `enter` 生效，按 `<ERASE` 撤销。

## 快速上手：起飞前准备

1. **IDENT** → `POS INIT>`（右 6）。
2. 输入 `KJFK`，按左 2（REF AIRPORT）。按右 1 复制 GPS/LAST 位置，再按右 4 设 IRS 位置。
3. `ROUTE>`：输入 `JFKBOS1` → 左 2（CO ROUTE），或者自己填 ORIGIN / DEST。输入 `31L` → 左 3（RUNWAY）。
4. `ACTIVATE>`（右 6），再按 `enter`（EXEC）。
5. **PERF INIT**（`fn` + `i`）：ZFW `58.5`（左 3）、RESERVES `2.4`（左 4）、COST INDEX `30`（左 5）、巡航高度 `FL240`（右 1）。
6. **N1 LIMIT**：可选输入假设温度，例如 `40` → 左 1。
7. **TAKEOFF REF**：FLAPS `5`（左 1）、CG `22`（左 3），然后在草稿行为空时依次按右 1/2/3 确认 V1/VR/V2。页面出现 `PRE-FLT COMPLETE` 就完成了。

内置演示机场：KJFK、KBOS、KORD、KSFO、KLAX、EGLL、ZBAA、ZSPD。演示公司航路：`JFKBOS1`、`SFOLAX1`。

## GPS

插上 **Cap LoRa-1262**（GNSS + LoRa），或者把任何 NMEA GPS 接到 G15（RX）/ G13（TX）。波特率（115200 / 9600 / 38400 / 57600）自动识别，收不到数据会自动对调 RX/TX。

- **GPS STATUS**（`fn` + `g`）可以确认 GPS 是否正常：`NO DATA` 表示没收到数据；`NO FIX` 表示有数据但还没定位（去窗边或室外，第一次定位要 1–3 分钟）；`3D FIX` 表示一切正常。
- **POS INIT 1/3**：LAST POS 变成绿色的实时 **GPS POS**，GMT 和日期来自 GPS。
- **POS REF 2/3**：FMC、IRS、GPS 三个位置，以及地速、航迹、GPS 高度、HDOP。
- **LEGS / PROG**（航路激活后）：第一段从当前位置算起，ETA 按 GPS 地速计算。
- **航点自动切换**：地速超过 40 kt 时跑道段完成；距航点 1 NM 以内或飞过正切点后，切到下一个航点。
- **FIX INFO**：径向和距离以当前位置为参考。

## 导入飞行计划

把文件放到 SD 卡的 `/cdu/` 文件夹。`.fms` 和 `.fpl` 放在根目录也可以。

| 格式 | 说明 |
|---|---|
| `.fms` | X-Plane 11/12 FMS，SimBrief 可以导出。每个航点都带坐标，DEPRWY 会设为起飞跑道。 |
| `.fpl` | Garmin FPL（XML），带坐标。 |
| `.txt` | 航路文本，例如 `KJFK/31L DCT HTO BDR HFD V3 PUT DCT KBOS`，或者每行写一个 `名称 纬度 经度`。 |

然后：

1. 在 **RTE** 页按 `FPL IMPORT>`（右 3），或者按 `fn` + `o`，或者从 INDEX → `FPL IMPORT>` 进入。
2. 按文件旁边的左行选键载入。
3. 回到 RTE 页按 `ACTIVATE>` → `enter`（EXEC）。

也可以在 RTE 页的 **CO ROUTE** 一栏直接输入文件名（不带扩展名）。

带坐标的航点和机场会加入数据库，所以不在内置数据库里的机场之间也能导入航线。没有坐标、数据库里又查不到的名字（比如航路代号）会被跳过，草稿行会提示跳过了几个。

### 自定义导航数据 `/cdu/navdata.txt`

```
# 航路点：名称 纬度 经度（十进制度，南纬/西经为负）
TSTWP 35.000 -120.000
# 机场：APT 名称 纬度 经度 标高(英尺) 跑道,跑道...
APT KSAN 32.733 -117.190 17 09,27
```

每种格式的示例文件都在 [`examples/cdu/`](examples/cdu)，把 `cdu` 文件夹复制到 SD 卡根目录就能用。

## 编译

```
pio run                                        # PlatformIO，espressif32@6.9.0 + M5Cardputer 1.1.1
python3 tools/genfont.py fonts src/cdufont.h   # 用 B612 Mono 重新生成屏幕字体
```

`test/screens.cpp` 在电脑上用同一份 `main.cpp` 运行，显示屏、GPS 和 SD 卡都是模拟的。它会检查主要流程，并生成上面用到的截图：

```
cd test && g++ -std=c++17 -Ishim -I../src -include shim/M5Cardputer.h screens.cpp -o screens
SDROOT=../examples ./screens out/
```

## 致谢

- 屏幕字体：[B612 Mono](https://github.com/polarsys/b612)，SIL Open Font License 1.1（`fonts/OFL.txt`）。
- 基于 M5Unified / M5GFX / M5Cardputer。
