# CDU737 — Boeing 737 CDU simulator for M5Stack Cardputer ADV

**English** | [中文](README_zh.md)

![cover](docs/cover.png)

CDU737 turns the M5Stack Cardputer ADV into a pocket Boeing 737-800 FMC Control Display Unit. It runs the full pre-flight flow (IDENT → POS INIT → RTE → PERF INIT → N1 LIMIT → TAKEOFF REF), lets you edit LEGS with direct-to, and has the MOD / EXEC / ERASE logic and scratchpad messages of the real unit. With a GPS module it shows live position and UTC time and sequences waypoints as you fly. You can also load your own flight plans from the SD card.

> The built-in navigation database, N1, V-speeds, trim and fuel figures are approximate demo values. For fun and learning only. **Never use this for real-world navigation.**

## Features

- 24 × 14 CDU page layout on the 240 × 135 screen, with a cockpit font (B612 Mono). Small labels, large data, cyan predictions, magenta active waypoint.
- Pages: IDENT, INIT/REF INDEX, POS INIT / POS REF / GPS STATUS, RTE, DEP/ARR, LEGS, PERF INIT, N1 LIMIT, TAKEOFF REF, APPROACH REF, CLB / CRZ / DES, PROG, HOLD, FIX INFO, REF NAV DATA, FPL IMPORT, KEY MAP.
- Route editing: company routes, VIA/TO entry, insert/delete waypoints, direct-to, speed/altitude constraints (`250/10000`, `/FL240`, `/5000A`).
- MOD route → EXEC light → EXEC to commit or ERASE to undo.
- Great-circle course and distance for every leg, with climb/cruise/descent speed and altitude predictions.
- **GPS** (Cap LoRa-1262 or any NMEA receiver): live position, UTC date/time, ground speed, track and altitude. Distances and ETAs are measured from present position, and waypoints sequence automatically.
- **Flight plan import from SD**: X-Plane `.fms` (SimBrief exports this), Garmin `.fpl`, or a plain text route. Waypoints and airports that carry coordinates are added to the database automatically.
- User nav data file (`/cdu/navdata.txt`) for your own waypoints and airports.
- The (1)–(6) markers on both screen edges show which line-select key belongs to each line.

## Screenshots

| | | |
|---|---|---|
| ![](docs/screens/02_pos_init.png) POS INIT with GPS | ![](docs/screens/06_legs.png) RTE LEGS | ![](docs/screens/08_takeoff_ref.png) TAKEOFF REF |
| ![](docs/screens/04_fpl_import.png) FPL IMPORT | ![](docs/screens/10_prog.png) PROGRESS (in flight) | ![](docs/screens/03_gps_status.png) GPS STATUS |
| ![](docs/screens/07_perf_init.png) PERF INIT | ![](docs/screens/11_direct_to.png) Direct-to (MOD) | ![](docs/screens/12_key_map.png) KEY MAP |

## Install

- **Launcher (SD card):** copy `firmware/CDU737-Cardputer.bin` to the SD card and install it from Launcher.
- **M5Burner:** search for **CDU737**.
- **Full flash (esptool):** write `firmware/CDU737-Cardputer-full.bin` at offset `0x0`.

## Keys

The CDU has line-select keys (LSKs) on both sides of the screen. On the Cardputer they are on the number row with **opt** held down. Press **fn + k** on the device to see this table at any time.

| CDU key | Cardputer ADV |
|---|---|
| Left LSK 1–6 | `opt` + `1` … `6` |
| Right LSK 1–6 | `opt` + `7` `8` `9` `0` `-` `=` |
| Home (INIT/REF INDEX) | `fn` + `esc` |
| INIT REF / RTE / LEGS / DEP ARR | `fn` + `i` / `r` / `l` / `d` |
| CLB / CRZ / DES | `fn` + `c` / `z` / `e` |
| PROG / N1 LIMIT / HOLD / FIX | `fn` + `p` / `n` / `h` / `f` |
| MENU | `tab` or `fn` + `m` |
| PREV / NEXT PAGE | `fn` + `,` / `fn` + `/` (left / right arrows) |
| GPS STATUS / FPL IMPORT / KEY MAP | `fn` + `g` / `o` / `k` |
| Screen brightness + / − | `fn` + `;` / `fn` + `.` (up / down arrows) |
| EXEC | `enter` |
| CLR (hold to clear all) | `del` |
| DEL | `fn` + `del` |
| +/− | `-` |
| Letters, digits, `.` `/` space | type directly |

**How entry works:** type into the scratchpad (bottom line), then press the LSK beside the field you want to fill. With an empty scratchpad, pressing an LSK copies that field into the scratchpad. To delete a field, press `fn` + `del` (scratchpad shows `DELETE`) and then the field's LSK. When the route is modified, an `EXEC` tag lights at the right end of the scratchpad line. Press `enter` to commit, or `<ERASE` to undo.

## Quick start: a pre-flight

1. **IDENT** → `POS INIT>` (right LSK 6).
2. Type `KJFK`, press left LSK 2 (REF AIRPORT). Press right LSK 1 to copy the GPS/LAST position, then right LSK 4 to set IRS position.
3. `ROUTE>`: type `JFKBOS1` → left LSK 2 (CO ROUTE), or set ORIGIN / DEST yourself. Type `31L` → left LSK 3 (RUNWAY).
4. `ACTIVATE>` (right LSK 6), then `enter` (EXEC).
5. **PERF INIT** (`fn` + `i`): ZFW `58.5` (L3), RESERVES `2.4` (L4), COST INDEX `30` (L5), CRZ ALT `FL240` (R1).
6. **N1 LIMIT**: optional assumed temperature, e.g. `40` → L1.
7. **TAKEOFF REF**: FLAPS `5` (L1), CG `22` (L3), then press R1/R2/R3 with an empty scratchpad to accept V1/VR/V2. The page shows `PRE-FLT COMPLETE`.

Built-in demo airports: KJFK, KBOS, KORD, KSFO, KLAX, EGLL, ZBAA, ZSPD. Demo company routes: `JFKBOS1`, `SFOLAX1`.

## GPS

Plug in the **Cap LoRa-1262** (GNSS + LoRa), or any NMEA GPS wired to G15 (RX) / G13 (TX). The baud rate (115200 / 9600 / 38400 / 57600) is detected automatically. If no data arrives, RX and TX are swapped automatically.

- **GPS STATUS** (`fn` + `g`) shows whether it is working. `NO DATA` means nothing is received. `NO FIX` means data is arriving but there is no position yet (go near a window or outside; the first fix can take 1–3 minutes). `3D FIX` means it is working.
- **POS INIT 1/3:** LAST POS becomes a live, green **GPS POS**, and GMT/date come from GPS.
- **POS REF 2/3:** FMC, IRS and GPS positions, plus ground speed, track, GPS altitude and HDOP.
- **LEGS / PROG** (route active): the first leg is measured from present position, and ETAs use GPS ground speed.
- **Waypoint sequencing:** the runway leg completes above 40 kt. A waypoint sequences within 1 NM, or once you pass abeam it.
- **FIX INFO:** radial and distance are measured from present position.

## Import a flight plan

Put files on the SD card in the `/cdu/` folder. `.fms` and `.fpl` files also work in the card root.

| Format | Notes |
|---|---|
| `.fms` | X-Plane 11/12 FMS. SimBrief can export it. Every waypoint has coordinates, and DEPRWY sets the departure runway. |
| `.fpl` | Garmin FPL (XML) with coordinates. |
| `.txt` | Route text such as `KJFK/31L DCT HTO BDR HFD V3 PUT DCT KBOS`, or one `IDENT LAT LON` per line. |

Then:

1. On **RTE** press `FPL IMPORT>` (right LSK 3), or use `fn` + `o`, or INDEX → `FPL IMPORT>`.
2. Press the left LSK next to a file to load it.
3. On RTE press `ACTIVATE>` → `enter` (EXEC).

You can also type the file name (without extension) into **CO ROUTE** on the RTE page.

Waypoints and airports with coordinates are added to the database, so plans between airports that are not built in still work. Names without coordinates that are not in the database (for example airway names) are skipped, and the scratchpad tells you how many were skipped.

### User nav data: `/cdu/navdata.txt`

```
# waypoint: IDENT LAT LON (decimal degrees, S/W negative)
TSTWP 35.000 -120.000
# airport: APT IDENT LAT LON ELEV_FT RWY,RWY...
APT KSAN 32.733 -117.190 17 09,27
```

Example files for every format are in [`examples/cdu/`](examples/cdu). Copy the `cdu` folder to the root of your SD card.

## Build

```
pio run                                        # PlatformIO, espressif32@6.9.0 + M5Cardputer 1.1.1
python3 tools/genfont.py fonts src/cdufont.h   # regenerate the screen font from B612 Mono
```

`test/screens.cpp` runs the same `main.cpp` on a PC with a fake display, GPS and SD card. It checks the main flows and writes the screenshots used above:

```
cd test && g++ -std=c++17 -Ishim -I../src -include shim/M5Cardputer.h screens.cpp -o screens
SDROOT=../examples ./screens out/
```

## Credits

- Screen font: [B612 Mono](https://github.com/polarsys/b612), SIL Open Font License 1.1 (`fonts/OFL.txt`).
- Built on M5Unified / M5GFX / M5Cardputer.
