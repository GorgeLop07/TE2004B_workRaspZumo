# Notas de contexto para Claude (no es parte de ningún entregable)

Archivo de apoyo para retomar el trabajo en futuras sesiones. Última actualización: 2026-11-23.

## Cómo encontrar la conversación original
- ID de sesión: `bc1d0453-54ec-43ea-a4c9-acf234e910c9`
- Transcripción completa: `~/.claude/projects/-home-dafondron-Projects-clases-TE2004B/bc1d0453-54ec-43ea-a4c9-acf234e910c9.jsonl`
- La sesión no tiene un nombre asignado por mí; en Claude Code se puede reanudar con `claude --resume` (o `/resume`) y elegirla por fecha/ID.
- Memorias persistentes: `~/.claude/projects/-home-dafondron-Projects-clases-TE2004B/memory/` (`dsp-r1-entrega.md`, `feedback-no-datos-fisicos-inventados.md`).

## Mapa de carpetas (en `TE2004B_workRaspZumo/`)
| Carpeta | Qué es |
|---|---|
| `Pico2wAudioDSP_R1/` | **Trabajo del Avance 1** (solo adquisición + Goertzel + FFT). Aquí se edita todo, incluido el generador del reporte. |
| `Entrega_Avance1/` | Carpeta **limpia** generada (solo PDF + código de la Pico, sin README). No editar a mano; se reconstruye. |
| `Pico2wAudioDSP/` | Proyecto DSP **completo** (FIR/IIR, ruido, detector validado, CAN). Terminado; solo se le agregaron comentarios de referencia al libro. |
| `PicoCAN/`, `Pico2wCAN/` | Pruebas SPI/CAN del MCP2515 (ya funcionan; TX con timeout/ACK y salud del bus). |
| `Pico2wLocalPositioningCAN/`, `ZumoLocalPositioningCAN/` | Proyectos de posicionamiento local (aún con el bug viejo de TX y sin bus-health). |

## Regenerar el Avance 1
```
cd Pico2wAudioDSP_R1
python3 docs/reporte/make_report.py     # genera docs/Reporte_Avance1_DSP.pdf (reportlab, fuentes Liberation/DejaVu)
python3 docs/reporte/make_entrega.py    # reconstruye ../Entrega_Avance1 (con --zip crea el .zip)
cd host && make test && make sim        # pruebas en PC y simulación del canal
```
Compilar firmware: `cmake -G Ninja <ruta Pico2wAudioDSP_R1>` en una carpeta de build aparte y `ninja`; copiar el `.uf2` a `firmware/` ANTES de `make_entrega.py`.
El reporte lee el contenido de `docs/reporte/make_report.py` (texto), `docs/reporte/diagrams/*.dot` (graphviz `dot`), `docs/reporte/make_eq.py` (ecuaciones PNG) y `docs/figs/`.

## Estado técnico
- Fs 8 kHz, tonos 1000/1300 Hz (los cambió el usuario el 20-nov; antes eran 700/1000), N = 320 (bloque 40 ms, k = 40 y 52), FFT 1024 puntos.
- Micrófono en **GP26** (ADC0). GP29 NO sirve en la Pico 2 W (ADC3/VSYS + CYW43).
- Goertzel sigue el Programa 8.20 de Tan y Jiang (N+1 iteraciones, x(N)=0); ventana Hanning Ec. 4.32 (denominador N−1), amplitud A = 2|X|/Σw. Pruebas en PC reproducen Ejemplos 8.26, 8.27, 8.29 y Tabla 4.2 del libro.
- Detector (`r1_det_*` en `src/tone_goertzel.c`): umbral = máx(0.01, μ+6σ) con 40 bloques de calibración; cambio de campo tras 2 bloques iguales. No incluye REQ-AUD-08.
- Simulación del canal (`host/r1_sim.c`): modelo SUPUESTO (sesgo +0.03, ruido 0.010 rms, zumbido 60 Hz 0.003, 12 bits). Límite de detección ≈ 0.010 FS (piso del umbral), 0 falsas alarmas en 10 min, latencia 65–90 ms.
- Firmware: ~40.6 KB flash, ~36.7 KB RAM estática; compila sin avisos con Pico SDK 2.3.1.

## Preferencias y decisiones del usuario (respetar)
- Reporte en **español**, formato del "Avance de Reto: Entrega 2" (portada con logo del Tec, incisos a)–i), problemas, bibliografía APA). Profesor: **Alfredo Esquivel Jaramillo**, Grupo 601.
- Decir **"avance"**, no "revisión". "Nosotros lo supervisamos" (no "el operador"). "Bocina", no "altavoz".
- **Sin reflexiones** de integrantes. **Sin README** ni inciso de "proyecto entregado" ni tabla de correspondencia con el libro en el entregable. Sin recursos del firmware.
- Se quitó la frase "no es una medición física" del título del inciso i.1, pero el texto sigue diciendo que es una simulación con modelo supuesto y que los valores no fueron medidos. **No presentar datos simulados como mediciones físicas**; la columna "Valor medido" del inciso i.2 está vacía a propósito.
- Fotos del funcionamiento: no hay; solo si el usuario las proporciona.
- Libro de referencia: `~/Downloads/Digital_Signal_Processing_2nd_Ed_Fundame.pdf` (Tan y Jiang, 2013, 2.ª ed.). Página impresa = página del PDF − 17.

## Pendientes
1. Medir en la Pico con el MAX4466 (línea `[AUD]`: fs, overruns, DC, clip; detección de 1000/1300 Hz; pico de FFT; tiempo de FFT) y llenar "Valor medido" (inciso i.2). Si el usuario pega la salida, actualizar el reporte y regenerar.
2. Opcional: alinear el proyecto completo `Pico2wAudioDSP` con Ec. 4.32 y Programa 8.20 (requiere rehacer la verificación C vs MATLAB).
3. Opcional: regenerar `CUESTIONARIO_ESTUDIO` (está desactualizado: usa 700/1000 Hz y N = 400).
4. Opcional: llevar la corrección de TX/bus-health del MCP2515 a los proyectos LocalPositioning y manejar `0x102` en el Zumo.

## Gotchas del entorno
- Shell zsh: los globs sin coincidencia abortan el comando (`rm -f x-*.png` falla si no hay archivos; citar `'--exclude=*.png'`).
- MATLAB en scripts: usar la ruta completa `/usr/local/MATLAB/R2025a/bin/matlab -batch "addpath(...); script"`; redirigir la salida a archivo (si se canaliza a `head` parece colgarse).
- Borrados con comodín (`rm -rf *`) están bloqueados por el sistema; usar rutas explícitas.
- Scratchpad de la sesión: `/tmp/claude-1000/-home-dafondron-Projects-clases-TE2004B/bc1d0453-54ec-43ea-a4c9-acf234e910c9/scratchpad` (puede borrarse; las carpetas de build ahí son desechables).
