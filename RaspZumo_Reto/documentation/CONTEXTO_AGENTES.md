# Contexto para agentes: qué hay, qué sirve y cómo trabajar aquí

Estado al 2 de diciembre de 2026, noche anterior a la presentación. Léelo antes de tocar código o el robot. Las
rutas son relativas a `RaspZumo_Reto/`.

## 1. En una frase

Un Zumo 2040 (RP2040, FreeRTOS SMP en los dos núcleos) hace estas cosas en secuencia:
1. Da una vuelta P14 → P1 → … → P14 sobre una línea negra, guiado por una cámara ArUco en el techo.
2. Va al centro de un campo gris.
3. Ahí se pasa solo a un modo "ciego": encoders + giroscopio + mapa de gris.
4. Va al punto blanco o al negro según un tono de 1000 o 1300 Hz.

El tono lo detecta una Pico 2 W montada en el robot, que también recibe la pose de la cámara por Wi-Fi. Las dos
placas se hablan por CAN a 500 kbps (MCP2515).

## 2. Versión que se presenta

- **Etiqueta `presentacion`** (commit 06dd136 en `main`): es la versión probada en la pista.
- Los `.uf2` de las dos placas están en `presentacion/`, con el procedimiento en `presentacion/README.md`.
- La etiqueta `presentacionPodriaSer` (44ee049) es una versión anterior que también funcionó. En ella el campo gris
  se hace con cámara, sin modo ciego.
- Para regresar a la versión de la presentación: `git checkout presentacion`.

## 3. Qué funciona y qué tan bien (medido en la pista)

| Parte | Estado | Dato | Dónde está el registro |
|---|---|---|---|
| Vuelta sobre la línea | Funciona | Batería cargada: 18.6 s, error lateral medio 12.5 mm, máx. 32 mm. Batería baja: 21.1 s, 17 / 48 mm | `experimentos/vueltas/lap_J_estimator.txt`, `lap_M_presentacion.txt` |
| Conteo de los 14 waypoints | Funciona (corregido el 2 de dic) | `Passed P1 at 2.44 s` … `Passed P14 at 21.08 s` | `experimentos/ciego/prueba5_presentacion.txt` (eventos) |
| Traslado P14 → centro gris (`goto.c`) | Funciona | ~16 s, llega a < 50 mm | ídem |
| Paso automático a modo ciego con mapa | Funciona | `BLIND mode ON ... + gray map` al llegar al centro | ídem |
| Tonos reales de la Pico → punto blanco/negro | Funciona | Tonos recibidos por CAN 0x102 | ídem |
| Precisión del modo ciego con mapa | **Débil** | Llegadas reales: 34 mm (blanco) y 101 mm (negro); en la prueba 4, 98 y 183 mm. Mediana 42–68 mm | `experimentos/ciego/README.md` |
| Modo ciego sin mapa (encoders + giroscopio) | Mejor que con mapa | 19–43 mm de mediana (pruebas del compañero) | `experimentos/ciego/README.md` |
| Mapa de gris de la hoja | Hecho | 96 % de la hoja; degradado radial, meseta de ~42 µs en los dos tercios claros | `experimentos/gris/README.md` |
| FreeRTOS SMP | Funciona | 5 tareas, ~1–2 % de CPU por tarea, periodo de control 10.00 ms | `FUNCIONAMIENTO.md` §2 |
| Pico 2 W | Funciona, sigue siendo *bare-metal* | Pose por CAN con su edad, latido cada 100 ms | `Pico2w_PositioningAudio_CAN/main.c` |

## 4. Mapa del código

Documentos principales:
- `FUNCIONAMIENTO.md`: cómo funciona todo. Es el documento vigente.
- `ARQUITECTURA.md`: versión anterior, sin FreeRTOS.
- `AVANCE_UBICACION_MAPA.md`: lo que agregó el compañero (mapa, `goto`, giroscopio, modo ciego).

**Zumo** (`Zumo2040_RouteSoundNav/`):

| Archivo | Qué hace |
|---|---|
| `route_follower.c` | `main()`, creación de tareas, lazo de control de 10 ms, lectura de encoders y giroscopio, recepción de CAN |
| `route_config.h` | **Todos los parámetros**: waypoints, velocidades, ganancias, estimador, puntos del campo gris, `GRAY_AUTO_BLIND`, modo ciego |
| `lap.c` | Arranque de la vuelta, seguimiento de ruta (pure pursuit), conteo de waypoints, traslado al centro |
| `pose_est.c` | Estimador de pose: odometría cada 10 ms + muestra de cámara corregida por su edad |
| `path.c`, `survey_route.h` | Ruta de la vuelta (puntos cada 15 mm sobre la forma de la línea) y perfil de velocidad |
| `drive.c` | PWM de motores: compensación del motor izquierdo y PI sobre los encoders |
| `goto.c` | Ir a un punto: gira en su lugar y luego avanza en arco |
| `sound_mode.c` | Modo sonido: tonos → puntos, medición de gris al llegar, encendido y apagado del modo ciego |
| `localize.c`, `locate_task.c`, `gyro.c`, `graymap.c`, `gray_map_grid.h` | Modo ciego (filtro de partículas), giroscopio LSM6DSO, barrido y mapa de gris |
| `can_task.c`, `mcp2515.c` | Tarea dueña del SPI/CAN |
| `sampler.c`, `graylevel.c` | Tarea `Gray`: lectura de los 5 sensores de reflectancia |
| `monitor.c`, `perf.c` | Tarea `Monitor`: línea de estado, mensajes de log, CPU por tarea |
| `flightlog.c` | Registrador interno de la corrida (tecla `F`) |
| `console.c` | Teclas por USB (`H` imprime la ayuda) |
| `survey.c` | Modo para medir puntos de la línea con la cámara (tecla `V`) |

**Tareas de FreeRTOS:**

| Tarea | Núcleo | Prioridad | Periodo |
|---|---|---|---|
| `Can` | 0 | 5 | 5 ms |
| `Control` | 0 | 4 | 10 ms |
| `Gray` | 1 | 3 | 20 ms |
| `Locate` | 1 | 2 | 50 ms |
| `Monitor` | 1 | 1 | 1 s |

**Otras carpetas:**
- **Pico 2 W** (`Pico2w_PositioningAudio_CAN/`):
  - Núcleo 0: Wi-Fi/UDP (red `embedded`), pose de la cámara → CAN 0x101, tonos → CAN 0x102.
  - Núcleo 1: micrófono por ADC+DMA a 8 kHz, filtros FIR/IIR y Goertzel (`dsp/`).
- **Protocolo CAN** (`common/can_protocol/`): `lp_can.h` (0x101; los bits 3–7 del estado llevan la edad en pasos
  de 20 ms) y `audio_can.h` (0x102).
- **Kernel** (`common/FreeRTOS-Kernel`): FreeRTOS V11.1.0. La configuración está en
  `Zumo2040_RouteSoundNav/config/FreeRTOSConfig.h`.
- **Pruebas en PC** (`tests/`): `make -C tests test`. Pruebas UT-01..UT-11 del Zumo (odometría, ruta, lazo de
  ruedas, gradiente, estimador, ruta densa, `goto`, barrido, ubicación sin cámara) más las del DSP. Todas pasan; los
  resultados quedan en `tests/results/`.
- **Herramientas de PC** (`Zumo2040_RouteSoundNav/host_test/`): ver `LOGS_Y_HERRAMIENTAS.md`.

## 5. Compilar y flashear

```
cmake -G Ninja -S Zumo2040_RouteSoundNav -B <dir>/zumo -DPICO_SDK_PATH=$HOME/pico-sdk \
      -DPICO_TOOLCHAIN_PATH=<arm-gnu-toolchain-14.2>
ninja -C <dir>/zumo                       # -> ZumoRouteFollower.uf2
cmake -G Ninja -S Pico2w_PositioningAudio_CAN -B <dir>/pico2w ... && ninja -C <dir>/pico2w   # -> Pico2wPositioningAudioCAN.uf2
```

- Pico SDK 2.3.1 y Arm GNU 14.2. El gcc 9 de `/opt` es demasiado viejo para el RP2350.
- **No compilar en `build/`**: la carpeta está en el repo con la caché de CMake de otra máquina. Usa otra carpeta.
- **Flashear:** el usuario pone la placa en bootloader. La unidad `RPI-RP2` (Zumo) o `RP2350` (Pico 2 W) aparece en
  `/media/$USER/`; se copia el `.uf2` y se hace `sync`.
- **RAM del Zumo:** quedan ~7.7 KB libres (`__bss_end__` = 0x2003E1E4; el límite es 0x20040000). El estado `R`
  ocupa ~136 KB, el heap de FreeRTOS 40 KB, el buffer del barrido 38 KB y el registrador 19 KB. Revisa con
  `arm-none-eabi-nm` antes de agregar buffers.

## 6. Cómo se opera (lo hace el usuario; el agente lee por USB)

1. Encender el Zumo. Por USB debe salir:
   - `MCP2515 CANSTAT after reset=0x80`. Si sale 0x00, el módulo CAN no tiene alimentación o contacto: hay que
     reacomodarlo y presionar Reset. El firmware reintenta y pita mientras tanto.
   - `Gyro (LSM6DSO): ready`.
2. Antes de pedir el arranque, confirmar en la línea de estado `CAN=fresh` y la pose cerca de (−420, 100) en P14.
   Una pose congelada o con valores absurdos (por ejemplo, (1589, −2937)) significa que la cámara no ve el marcador.
3. El usuario desconecta el USB y presiona **A**. El robot hace la vuelta, el traslado y el modo ciego. Los tonos los
   toca el usuario.
4. El usuario vuelve a conectar el USB **sin presionar Reset**. Entonces:
   - `x` y luego `d`: registro de la vuelta.
   - `f`: registrador de toda la corrida.

Reglas que el usuario pidió:
- Nunca pedirle que presione A con el USB conectado si no quiere que arranque.
- El botón **B** del Zumo no se usa: es el *chip select* de la flash y congela al otro núcleo.

## 7. Trampas conocidas

- **Batería baja:** la vuelta pasa de 18.6 a 21 s y crece el error. Se nota en el registro: menos *ticks* por PWM
  (0.052 en lugar de 0.063) y el PI metiendo +300 de PWM.
- **Cámara:** la latencia es de 150 a 350 ms y la cadencia cambia según la red (pares cada 200 ms, o una muestra
  cada 90–100 ms). El estimador lo compensa con la edad que manda la Pico más `ROUTE_CAMERA_AGE_BIAS_MS` (50 ms).
  A veces la cámara da saltos de metros al perder el marcador: ignorarlos en el análisis.
- **El tono de 1000 Hz tiene dos usos:** en espera o en DONE arranca la vuelta; en modo sonido significa blanco.
- **El INT del MCP2515 va desconectado de GP12** (lo usa el encoder); el CAN se lee por *polling*.
- **Los `/dev/ttyACM*` cambian de número** con cada reinicio. `serlog.py` los sigue solo.
- **Puerto en modo *raw*:** con eco activado, la salida del robot regresa como teclas. `serlog.py` ya lo hace.
- **Mapa de gris en el filtro:** dos tercios de la hoja leen ~42 µs (meseta), así que el mapa casi no informa y
  puede jalar mal al filtro. Por eso el modo ciego con mapa es el más débil.
- **Cambios por teclas** (`+ - [ ] ( ) < > { }`): se pierden al reiniciar. Los valores por defecto están en
  `route_config.h`.

## 8. Pendientes (no son necesarios para la presentación)

- Precisión del modo ciego con mapa. Opciones:
  - Usar `GRAY_AUTO_BLIND 1` (sin mapa).
  - Usar la curva 1D lectura → radio solo fuera de la meseta.
  - Medir `GRAY_SENSOR_FORWARD_MM` con regla.
- Pico 2 W en FreeRTOS SMP. Faltan el port RP2350 y lwIP para FreeRTOS.
- Requisitos que faltan:
  - REQ-LOC-11/12: marcar lecturas fuera del rango calibrado.
  - REQ-AUD-07: Dijkstra.
  - REQ-CAM-04: tiempo de espera en cada waypoint.

## 9. Convenciones del repo (pedidas por el usuario)

- **Commits y PRs sin coautores de IA**: nada de `Co-Authored-By: Claude` ni menciones parecidas. El autor es
  EMendezJ <emeji2005@gmail.com>.
- Documentos en español; comentarios del código en inglés, como el resto del código.
- **La ruta de la vuelta** se describe como "pasa por los 14 waypoints y entre ellos sigue la forma de la línea,
  medida con la cámara". No presentarla como "waypoints extra".
- Registros y gráficas van en `experimentos/`, no junto al código.
- Respuestas al usuario en español.
