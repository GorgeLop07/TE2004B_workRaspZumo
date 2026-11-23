#!/usr/bin/env python3
"""Arma la carpeta limpia de entrega: SOLO el reporte (PDF) y el codigo de la Raspberry Pi Pico (sin README).

    python3 docs/reporte/make_entrega.py            # crea ../../../Entrega_Avance1
    python3 docs/reporte/make_entrega.py --zip      # ademas crea Entrega_Avance1.zip al lado

Antes de entregar conviene regenerar el PDF:  python3 docs/reporte/make_report.py
La carpeta se reconstruye desde cero cada vez, asi que no hay que limpiarla a mano."""
import os, shutil, sys, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.abspath(os.path.join(HERE, "..", ".."))            # Pico2wAudioDSP_R1
DEST = os.path.abspath(os.path.join(PROJ, "..", "Entrega_Avance1"))
DPROJ = os.path.join(DEST, "Pico2wAudioDSP_R1")

CODE = ["CMakeLists.txt", "pico_sdk_import.cmake", ".gitignore",
        "src/main.c", "src/audio_input.c", "src/audio_input.h", "src/tone_goertzel.c", "src/tone_goertzel.h",
        "src/fft.c", "src/fft.h", "src/dsp_config.h",
        "host/Makefile", "host/r1_test.c", "host/r1_sim.c", "host/spectrum_viewer.py",
        "matlab/explain_goertzel.m", "matlab/galg.m", "matlab/dsp_params.m",
        "firmware/Pico2wAudioDSP_R1.uf2",
        "docs/r1_test_log.txt", "docs/r1_sim_log.txt"]
PDF = os.path.join(PROJ, "docs", "Reporte_Avance1_DSP.pdf")

README = """# Pico2wAudioDSP_R1 — Avance 1 del módulo DSP

Adquisición determinista (MAX4466), mapeo de tonos, Goertzel y FFT de diagnóstico para la Raspberry Pi Pico 2 W.
**Sin filtros ni ruido** (fases posteriores). El reporte está en `../Reporte_Avance1_DSP.pdf`.
Los algoritmos siguen a Tan, L. y Jiang, J. (2013), *Digital Signal Processing: Fundamentals and Applications* (2.ª ed.): Goertzel (Sec. 8.11.3, pp. 377–383, Programa 8.20), FFT por decimación en el tiempo (Sec. 4.5.2, pp. 128–130) y ventana Hanning (Ec. 4.32). Las pruebas de `host/r1_test.c` reproducen los Ejemplos 8.26, 8.27 y 8.29 y la Tabla 4.2 del libro.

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
cd host && make sim         # SIMULACIÓN del canal del micrófono (modelo supuesto, no es medición física)
```
MATLAB: `cd matlab; explain_goertzel` (Goertzel y bins paso a paso, con los ejemplos 8.26 y 8.27 del libro); `galg.m` es el Programa 8.20 del libro.

## Estructura
```
src/        main.c, audio_input.{c,h}, tone_goertzel.{c,h}, fft.{c,h}, dsp_config.h (Fs, tonos, N)
host/       r1_test.c (prueba en PC), r1_sim.c (simulación), spectrum_viewer.py, Makefile
matlab/     explain_goertzel.m, galg.m (Programa 8.20), dsp_params.m
firmware/   Pico2wAudioDSP_R1.uf2
docs/       r1_test_log.txt, r1_sim_log.txt
```
"""
ROOT_README = """# Entrega — Avance 1, módulo DSP de audio

- `Reporte_Avance1_DSP.pdf` — reporte del avance.
- `Pico2wAudioDSP_R1/` — proyecto para la Raspberry Pi Pico 2 W (código, firmware `.uf2` y pruebas). Ver su `README.md`.
"""

def main():
    assert os.path.basename(DEST) == "Entrega_Avance1"          # seguridad antes de borrar
    if not os.path.exists(PDF): sys.exit("Falta el PDF; corre antes: python3 docs/reporte/make_report.py")
    if os.path.isdir(DEST): shutil.rmtree(DEST)
    for rel in CODE:
        src = os.path.join(PROJ, rel)
        if not os.path.exists(src): sys.exit("Falta " + rel)
        dst = os.path.join(DPROJ, rel); os.makedirs(os.path.dirname(dst), exist_ok=True); shutil.copy2(src, dst)
    shutil.copy2(PDF, os.path.join(DEST, "Reporte_Avance1_DSP.pdf"))
    print("Carpeta lista:", DEST)
    if "--zip" in sys.argv:
        zp = DEST + ".zip"
        with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
            for d, _, fs in os.walk(DEST):
                for f in fs:
                    p = os.path.join(d, f); z.write(p, os.path.relpath(p, os.path.dirname(DEST)))
        print("ZIP:", zp)

if __name__ == "__main__": main()
