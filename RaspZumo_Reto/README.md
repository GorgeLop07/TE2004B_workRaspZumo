# RaspZumo_Reto — Zumo 2040 + Pico 2 W (TE2004B, AgroZumo)

| Folder | Board | Role |
|---|---|---|
| `Zumo2040_RouteSoundNav/` | Zumo 2040 (RP2040) | Navigation. Core 0: 10 ms control loop (encoders, CAN, pure pursuit, sound mode, motors). Core 1: five-sensor reflectance sampler. Target `ZumoRouteFollower`. |
| `Pico2w_PositioningAudio_CAN/` | Pico 2 W (RP2350) | Gateway and audio. Core 0: Wi-Fi/UDP camera pose -> CAN 0x101, tone events -> CAN 0x102. Core 1: MAX4466 on GP26 -> DSP (FIR/IIR + Goertzel) -> queue. Target `Pico2wPositioningAudioCAN`. |
| `common/can_protocol/` | both | `lp_can.h` (0x101 pose), `audio_can.h` (0x102 tone). |
| `tests/` | PC | Host unit tests of the firmware sources (`make -C tests test`, logs in `tests/results/`). |
| `report/` | — | Final report in LaTeX (`cd report && pdflatex main.tex` twice). Items marked TODO need data that is not in the repository. |
| `documentation/` | — | Challenge statement, report and rubric PDFs. |

```
Camera --UDP/Wi-Fi--> Pico 2 W core0 --MCP2515/CAN 500 kbps--> Zumo core0
Mic --ADC+DMA--> Pico 2 W core1 --queue--> core0 --CAN 0x102--> Zumo core0
Reflectance sensors --> Zumo core1 --shared sample--> Zumo core0
```

## Build
```
cmake -G Ninja -S Zumo2040_RouteSoundNav      -B build/zumo   && ninja -C build/zumo
cmake -G Ninja -S Pico2w_PositioningAudio_CAN -B build/pico2w && ninja -C build/pico2w
```
Pico SDK 2.3.1. Pololu library in `Zumo2040_RouteSoundNav/zumo-2040-robot/`.
