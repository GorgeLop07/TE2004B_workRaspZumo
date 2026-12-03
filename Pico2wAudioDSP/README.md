# Pico2wAudioDSP — Módulo DSP (REQ-AUD-01…10)

Detecta tonos de comando con el micrófono MAX4466 en la **Pico 2 W**, los acondiciona con un
**FIR multibanda** y un **banco IIR** (ambos diseñados a mano), valida con **Goertzel** y manda el
campo elegido al Zumo por CAN (`ID 0x102`) usando el mismo MCP2515 que ya probaron.

```
Pico2wAudioDSP/
├── main.c, audio_input.c   firmware: ADC+DMA a 8 kHz, bucle de detección, CAN, comandos serial
├── dsp/                    núcleo DSP (C11, float): lo comparten la Pico y la PC
│   ├── dsp_config.h          tonos, Fs, órdenes y umbrales: TODO se cambia aquí
│   ├── dsp_design.hpp        diseño FIR/IIR desde las ecuaciones (sin cajas negras)
│   ├── dsp_coeffs.h          GENERADO: coeficientes que se compilan en la Pico
│   └── dsp_runtime.c         bufer circular, FIR, IIR, Goertzel, validación
├── host/                   banco de pruebas en la PC (C++): AWGN + NoiseX-92, FFT, estrés, benchmark
├── matlab/                 la misma cadena en MATLAB, paso a paso, para entender y experimentar (ver matlab/README.md)
├── firmware/Pico2wAudioDSP.uf2  firmware ya compilado (Pico 2 W)
├── docs/reporte_final/     reporte final (2 págs + portada) y descripción de cálculo (Entregable 1), en LaTeX/PDF
└── mcp2515.c/h             driver CAN (pines Pico 2 W: GP4/5/6/7, INT GP20)
```

## Tonos y mapeo (REQ-AUD-01)

| Campo | Tono | Bin Goertzel (N=320, 40 ms) |
|---|---|---|
| 1 (A) | 1000 Hz | 40 |
| 2 (B) | 1300 Hz | 52 |

Separación 300 Hz (≥ 150 Hz), ambos > 100 Hz. Cambiar en `dsp/dsp_config.h` y correr `make -C host gen`.

## Probar en la PC (sin hardware)

```bash
cd host
make gen            # diseña los filtros -> dsp/dsp_coeffs.h + out/design_report.txt
make run            # banco de pruebas completo (~3 min) y figuras en host/out/
```
Necesita los WAV de NoiseX-92 en `host/noise/` (`factory1.wav`, `volvo.wav`, de
`github.com/speechdnn/Noises/tree/master/NoiseX-92`).

## Probar en la Pico 2 W

1. Compilar con la extensión de VS Code (abrir esta carpeta) y flashear el `.uf2`. Abrir el monitor serial.
2. Debe verse `[SPI] PASS`, `CAN listo`, y cada segundo una línea `[AUD] fs=8000.x Hz CPU=… DC=… pp=… rms=…`.
   - `pp` es el pico a pico (Max−Min) del ADC en cuentas: calibrar la ganancia del MAX4466 con silencio y con el tono a 1 m.
   - `fs` debe ser ≈ 8000 (REQ-AUD-02), `DC` ≈ 2048 con el micrófono en silencio, `overruns=0`.
3. Dejar el ambiente **sin tonos** ~3 s: imprime `[CAL] listo` con los umbrales.
4. Reproducir el tono de 1000 o 1300 Hz (celular/bocina) cerca del micrófono. Aparece
   `*** COMANDO campo N … -> CAN 0x102 enviado`.
5. Comandos serial: `b` benchmark (Entregable 4), `t` autoprueba AWGN en la placa, `c` recalibrar,
   `r`/`f`/`i` decidir sin filtro/FIR/IIR, `v` ver cada bloque.

### ⚠ El pin GP29
En la Pico 2 W **GP29 no sale al header**: es ADC3 y mide VSYS/3 (comparte línea con el reloj del
WiFi). Los pines ADC del header son GP26/27/28. Si el micrófono está soldado a GP29 y no se ve señal,
mover el cable a **GP26** y poner `#define MIC_GPIO 26` en `main.c`.

### Integración con el robot
El mensaje está en `audio_can.h` (`0x102`, DLC 4: campo, SNR, amplitud, seq). Para correr el detector en
la misma Pico 2 W que manda la pose (`0x101`, WiFi), `Pico2wLocalPositioningCAN` ya incluye
`audio_cmd.c/h` (compila `dsp/dsp_runtime.c` de esta carpeta, sin copiarla) y el Zumo
(`Avance2/route_follower.c`) decodifica `0x102`: campo 1 = ir hacia el blanco, campo 2 = hacia el negro.


## Adquisición de datos desde la laptop (serial USB)

1. Flashear: mantener BOOTSEL al conectar la Pico 2 W y copiar `firmware/Pico2wAudioDSP.uf2` a la unidad que aparece.
   (Es el firmware con el micrófono MAX4466 en GP26; el Zumo solo recibe `0x102` por CAN.)
2. En la laptop: `pip install pyserial`, estar en el grupo `dialout` (o `sudo`) y cerrar otros monitores seriales.
3. Desde `host/`:
```bash
python3 capture.py --list                                    # ver el puerto (/dev/ttyACM0)
python3 capture.py bench   --port /dev/ttyACM0               # Entregable 4: us/muestra, MAC, CPU en la placa
python3 capture.py monitor --port /dev/ttyACM0 --seconds 20  # fs, overruns, DC, pp, clip (REQ-AUD-02)
python3 capture.py selftest --port /dev/ttyACM0              # autoprueba AWGN dentro de la placa
python3 capture.py record  --port /dev/ttyACM0 --label f1_snr0 --field 1 --snr 0 --seconds 30
python3 analyze_capture.py captures/*.csv                    # SNR de salida, ganancia y acierto por bloque
```
`record` pide: (1) encender el ruido de fondo sin tono y ENTER (recalibra el umbral), (2) encender el tono y ENTER
(graba). Usa `--field 0` para solo ruido. El firmware agrega el comando `k` (CSV por bloque de 40 ms con potencias
y amplitudes de Goertzel de las tres cadenas). `host/fake_pico.py` simula la placa para probar los scripts sin hardware.
