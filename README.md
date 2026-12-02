# GRIDRUNNER — Wi-Fi coverage surveyor
M5Stack **Cardputer-ADV** + **Cap LoRa-1262** (ATGM336H GNSS on G15/G13, 115200 baud, auto-falls back to 9600).
Optional microSD card for logs and exports.

## Build the .bin (about 5 min the first time)
1. Install PlatformIO: `pip install platformio`
2. In this folder, run `pio run`
3. The output files are in `.pio/build/m5cardputer-adv/`:
   * `gridrunner_merged.bin`: the full image. Flash it at **0x0** with https://espressif.github.io/esptool-js/ or `esptool.py --chip esp32s3 write_flash 0x0 gridrunner_merged.bin`
   * `firmware.bin`: the app image only. Copy it to the SD card and launch it from **M5Launcher**, or flash it at 0x10000.
   * To build and flash in one step over USB-C: `pio run -t upload`. If the port doesn't show up, hold **G0** while plugging in.

No local toolchain? Push this folder to a GitHub repo. The included Actions workflow builds both .bin files, and you download them from the run's *Artifacts*.

## Field workflow (3-acre garden)
1. Power on outdoors, ideally with a clear sky. The SSID picker opens on first boot. Pick the SSID your APs broadcast (the `xN` column is how many APs are sending it).
2. **7 CONFIG → EXPECTED APS**: set how many APs should exist. Any shortfall shows up as missing in AUDIT.
3. Wait for `GNSS LOCK ACQUIRED`. The first fix becomes the map origin.
4. Walk slow lanes about 10 m apart. Each scan (~1 s) is binned into 3 m cells.
5. Check **6 AUDIT** often. Watch the red ticker and the DOWN/LOST counts.
6. When an AP looks dead, go to **3 NODES**, select it, press ENTER for **HUNT**, and follow the Geiger clicks. If the AP is physically there but silent, it's down. If you find a working AP, press **p** to pin its exact spot on the map.
7. Press **b** to save the list of APs as a *baseline* (on SD). Next session, any baseline AP that is never heard shows as **DOWN** by name. You can rename APs (`n` in NODES) or edit `/survey/base_<ssid>.txt` on a PC.
8. Press **x** to export: `/survey/sNNN/map.kml` (open it in Google Earth; it includes coverage tiles, a serving-AP layer, AP markers and your track), plus `cells.csv`, `summary.txt` and the raw `log.csv` (every sample, written continuously).

## Status meanings
`LIVE` heard < 10 s ago · `FADE` 10–45 s · `LOST` > 45 s (you may just be out of range) · `DOWN` in the baseline but never heard this session.

## Keys
Navigation: `;` up, `.` down, `,` left, `/` right (or hold fn for the arrow layer). `` ` `` = back. TAB = next view.

| View | Keys |
|---|---|
| Everywhere | `1`–`7` jump to view, `x` export, `w` drop waypoint, `s` sound on/off, `r` rotate screen (saved) |
| 1 RADAR | ENTER = hunt the strongest AP |
| 2 MAP | pan with arrows, `=`/`-` zoom, `c` follow me, `f` fit the whole survey, `m`/`M` cycle map mode, `[` `]` pick AP (switches to single-AP mode), `t` trail, `a` AP markers, `g` grid, `l` legend |
| 3 NODES | select, ENTER = hunt, `n` rename, `b` save baseline |
| 4 HUNT | `[` `]` switch AP, `p` pin AP location here, `u` unpin |
| 5 SPECTRUM | `o` show/hide neighbouring networks |
| 7 CONFIG | `,` `/` adjust value, ENTER = apply/action |

Map modes:
* **BEST RSSI**: strongest signal from any AP
* **SERVING AP**: which AP wins each cell
* **SINGLE AP**: one AP's footprint
* **DEAD ZONES**: green / yellow / red
* **OVERLAP**: how many APs are usable in each cell (0 / 1 / 2 / 3+), which shows redundancy
* **SAMPLES**: where you've already walked enough

The RGB LED follows signal strength (blinks red when nothing is heard).

## Notes
* ESP32-S3 radios see **2.4 GHz only**. A 5 GHz-only radio will look "down".
* AP locations are estimates: an RSSI-weighted centroid of where you heard each AP. They become exact once you pin them.
* Cells keep the **best** RSSI seen, and a cell where no target AP was heard counts as dead.
* The map holds 2,000 cells (about 4.4 acres at 3 m). Use a 4–5 m cell size for bigger sites.
