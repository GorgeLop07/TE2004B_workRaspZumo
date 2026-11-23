# Pico2wAudioDSP_R1 — Avance 1 del módulo DSP

Adquisición determinista (MAX4466), mapeo de tonos, Goertzel y FFT de diagnóstico para la Pico 2 W.
**Sin filtros ni ruido** (fases posteriores). El reporte formal está en `docs/Reporte_Avance1_DSP.pdf` (fuente y figuras en `docs/reporte/`; se regenera con `python3 docs/reporte/make_report.py`). La carpeta limpia para entregar (solo reporte + código) se arma con `python3 docs/reporte/make_entrega.py` en `../Entrega_Avance1`.

## Cargar el firmware en la Pico 2 W
**Opción rápida:** mantén BOOTSEL al conectar la Pico por USB y copia `firmware/Pico2wAudioDSP_R1.uf2` a la unidad `RP2350`.

**Compilar desde el código** (Pico SDK 2.3.1 y toolchain en `~/.pico-sdk`, como en VS Code):
```
mkdir build && cd build && cmake -G Ninja .. && ninja      # genera Pico2wAudioDSP_R1.uf2
```

## Conexiones
MAX4466: `OUT` → **GP26** (pin 31, ADC0) · `VCC` → 3V3(OUT) (pin 36) · `GND` → GND.
(GP29 no sale al header. Para GP27/GP28: `cmake -DMIC_GPIO=27 ..`.)

## Uso (monitor serial 115200)
| Tecla | Acción |
|---|---|
| `h` | ayuda |
| `k` | tabla de tonos (k, coeficientes, separación) |
| `c` | calibrar umbral (1.6 s en silencio) |
| `v` | imprime cada bloque de Goertzel |
| `s` | un espectro FFT |
| `m` | espectro continuo (para el visor) |

Cada segundo imprime `[AUD] fs=… overruns=… CPU=… DC=… pp=… clip=…`. Al detectar un tono imprime `TONO campo N`.

Visor del espectro (cerrar antes el monitor serial; solo uno puede abrir el puerto):
```
python3 host/spectrum_viewer.py            # en vivo      |   --demo  sin placa
```

## Pruebas en PC (sin hardware)
```
cd host && make test        # Goertzel y FFT con la misma fuente que corre en la Pico
cd host && make sim         # SIMULACION del canal del microfono (modelo supuesto, no es medicion fisica)
```
MATLAB: `cd matlab; explain_goertzel` (Goertzel y bins paso a paso, figura en `matlab/out/`).

## Estructura
```
src/        main.c, audio_input.{c,h}, tone_goertzel.{c,h}, fft.{c,h}, dsp_config.h (Fs, tonos, N)
host/       r1_test.c (prueba en PC), r1_sim.c (simulación), spectrum_viewer.py, Makefile
matlab/     explain_goertzel.m, galg.m (Programa 8.20), dsp_params.m
docs/       Reporte_Avance1_DSP.pdf, reporte/ (fuente del reporte y make_entrega.py), r1_test_log.txt, r1_sim_log.txt, figs/
firmware/   Pico2wAudioDSP_R1.uf2
```
