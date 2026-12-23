# thinG OS devices

The device trees of [thinG OS](https://github.com/RedLicorice/thinG-OS): one folder for each board, with all that makes
the system run on it. The system repo has this repo as the submodule `boards/`; it does not build alone.

| Folder | Board | Chip | Screen |
|---|---|---|---|
| `am175` | Waveshare ESP32-S3-Touch-AMOLED-1.75C, **the watch** | ESP32-S3 | 466 x 466 round AMOLED |
| `f318` | Guition JC3636F318, **the knob** | ESP32-S31 | 360 x 360 round, a wheel, an LED ring |
| `stopwatch` | M5Stack StopWatch (the driver of `am175`) | ESP32-S3 | 466 x 466 round AMOLED |
| `watcher` | Seeed SenseCAP Watcher | ESP32-S3 | 412 x 412 round, a wheel |
| `am18` | Waveshare ESP32-S3-Touch-AMOLED-1.8 | ESP32-S3 | 368 x 448 AMOLED |
| `cores3` | M5Stack CoreS3 and CoreS3-SE | ESP32-S3 | 320 x 240 |
| `lcd349` | Waveshare ESP32-S3-Touch-LCD-3.49 | ESP32-S3 | 640 x 172 |
| `crow7` | Elecrow CrowPanel Advance 7.0 | ESP32-S3 | 800 x 480 |
| `tab5` | M5Stack Tab5 | ESP32-P4 | 720 x 1280 |

thinG OS is developed on the watch and the knob. The other trees come from TFN OS; we build them, but we do not have
those boards to test.

## A folder

| File | |
|---|---|
| `board_caps.h` | the capabilities: the frame of the apps, the screen, the sensors, the keys |
| `board*.c` | the driver: the screen, the touch, the power, the sound pins |
| `sdkconfig.defaults` | the build options of the board, after the common `sdkconfig.defaults` of the system |
| `rfp_wiring.inc` | the connectors and pads that the radio and bus apps show |
| `partitions.csv` | the flash layout, when the board has one of its own |

`boards.json` of the system repo lists the kinds; `docs/board_guide.md` there tells how to add one.

## Licence

[MIT](LICENSE). The trees started in [TFN OS](https://github.com/TFNOS/tfn-os) by Omer Agmon; the history here keeps the
author of each change.
