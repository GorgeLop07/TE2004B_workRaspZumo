# RaspZumo_Reto — Zumo 2040 + Pico 2 W (TE2004B, AgroZumo)

| Folder | Board | Role |
|---|---|---|
| `Zumo2040_RouteSoundNav/` | Zumo 2040 (RP2040) | Navigation on FreeRTOS SMP, both cores. Core 0: `Can` (5 ms) and `Control` (10 ms: encoders, pose estimate, pure pursuit, sound mode, motors). Core 1: `Gray` (reflectance sensors) and `Monitor` (USB status). Target `ZumoRouteFollower`. |
| `Pico2w_PositioningAudio_CAN/` | Pico 2 W (RP2350) | Gateway and audio. Core 0: Wi-Fi/UDP camera pose -> CAN 0x101, tone events -> CAN 0x102. Core 1: MAX4466 on GP26 -> DSP (FIR/IIR + Goertzel) -> queue. Target `Pico2wPositioningAudioCAN`. |
| `common/can_protocol/` | both | `lp_can.h` (0x101 pose), `audio_can.h` (0x102 tone). |
| `common/FreeRTOS-Kernel/` | Zumo | FreeRTOS V11.1.0 kernel (RP2040 SMP port). |
| `experimentos/` | — | Lap logs and plots from the track tests (`experimentos/README.md`). |
| `tests/` | PC | Host unit tests of the firmware sources (`make -C tests test`, logs in `tests/results/`). |
| `report/` | — | Final report in LaTeX (`cd report && pdflatex main.tex` twice). Items marked TODO need data that is not in the repository. |
| `documentation/` | — | Challenge statement, report and rubric PDFs. |

```
Camera --UDP/Wi-Fi--> Pico 2 W core0 --MCP2515/CAN 500 kbps--> Zumo core0
Mic --ADC+DMA--> Pico 2 W core1 --queue--> core0 --CAN 0x102--> Zumo core0
Reflectance sensors --> Zumo Gray task (core 1) --mutex--> Control task (core 0)
```

## Build
```
cmake -G Ninja -S Zumo2040_RouteSoundNav      -B build/zumo   && ninja -C build/zumo
cmake -G Ninja -S Pico2w_PositioningAudio_CAN -B build/pico2w && ninja -C build/pico2w
```
Pico SDK 2.3.1. Pololu library in `Zumo2040_RouteSoundNav/zumo-2040-robot/`.

How the system works today and how the gray-field (color) mode fits in: `FUNCIONAMIENTO.md` (Spanish).
