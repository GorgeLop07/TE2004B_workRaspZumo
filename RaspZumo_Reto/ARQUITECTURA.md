# Arquitectura del proyecto (fase final)

> En la parte del Zumo, `FUNCIONAMIENTO.md` es el documento vigente: ahora corre sobre FreeRTOS SMP, se guía con un
> estimador de pose y tiene la configuración final de la vuelta. Esta descripción es de la versión anterior.

Robot **Zumo 2040** que recorre una ruta de 14 waypoints guiado por una cámara externa, llega al centro de un campo
gris y se mueve hacia el lado blanco o negro según un **tono** que escucha una segunda placa, la **Pico 2 W**.
Las dos placas se hablan por **CAN** (MCP2515, 500 kbps).

## 1. Vista general

```
                      iPhone / cámara con ArUco                    micrófono MAX4466
                                │  (JSON por WiFi, UDP :5000)             │ (ADC GP26)
                                ▼                                         ▼
                    ┌─────────────────────────────  Pico 2 W (RP2350) ─────────────────────────┐
                    │ core 0: WiFi/lwIP + CAN (único dueño del SPI)   core 1: audio + DSP        │
                    │   · parsea el marcador del equipo → pose        · ADC+DMA a 8 kHz           │
                    │   · cada 50 ms manda CAN 0x101 (pose)           · FIR + banco IIR + Goertzel│
                    │   · manda CAN 0x102 cuando hay un tono  ◄────── · detector de tono → cola   │
                    └──────────────────────────────┬────────────────────────────────────────────┘
                                                   │  CAN 500 kbps (0x101 pose, 0x102 tono)
                    ┌──────────────────────────────▼────────────────────────────────────────────┐
                    │                        Zumo 2040 (RP2040)                                   │
                    │ core 0: lazo de control cada 10 ms     core 1: sensores de reflectancia     │
                    │   encoders, CAN, máquina de estados,     (lectura RC bloqueante, cada 20 ms) │
                    │   pure pursuit, modo sonido, motores                                        │
                    └─────────────────────────────────────────────────────────────────────────────┘
```

| Carpeta | Qué es |
|---|---|
| `Zumo2040_RouteSoundNav/` | Firmware del Zumo: ruta, control, modo sonido |
| `Pico2w_PositioningAudio_CAN/` | Firmware de la Pico 2 W: pose de la cámara → CAN, audio/DSP → CAN |
| `common/can_protocol/` | Formato de los mensajes CAN, compartido por las dos placas (`lp_can.h`, `audio_can.h`) |
| `tests/` | Pruebas unitarias en PC (`make test`) |
| `report/` | Reporte final en LaTeX (`main.tex` → `main.pdf`) |
| `build/zumo`, `build/pico2w` | Compilaciones (`.uf2` para flashear) |

## 2. Hardware

- **Zumo 2040**: dos motores (PWM GP14/15), encoders en cuadratura por PIO (izq. GP12/13, der. GP8/9), 5 sensores de
  reflectancia (GP22..18, emisor GP26), un nodo CAN MCP2515 en SPI0 (GP0–3).
- **Pico 2 W**: MCP2515 en SPI0 (GP4–7), micrófono MAX4466 en GP26 (ADC0), WiFi (CYW43).
- Bus CAN a 500 kbps. En el Zumo, el INT del MCP2515 **va desconectado de GP12** (lo usa el encoder; el CAN se lee por polling).

## 3. Mensajes CAN

IDs estándar, *big-endian*.

| ID | Quién manda | Contenido | Periodo |
|---|---|---|---|
| `0x101` LP_DATA | Pico 2 W | x [mm], y [mm], ángulo [0.1°], estado (válido/fresco), secuencia | 50 ms |
| `0x102` AUDIO_CMD | Pico 2 W | campo (1 = 1000 Hz, 2 = 1300 Hz), SNR [dB], amplitud/255, secuencia | al detectar un tono |
| `0x7F0` | Zumo (tecla `C`) | frame de prueba del bus | manual |

El Zumo considera la pose **fresca** si el CAN llegó hace menos de 300 ms, la secuencia avanzó en 300 ms y el estado
trae válido+fresco. Sin pose fresca el robot se detiene (no hay odometría de respaldo en la vuelta).

## 4. Pico 2 W: qué hace cada core

**Core 0** (lazo con `cyw43_arch_poll`): recibe por UDP (puerto 5000) las líneas JSON de la cámara, extrae el marcador
del equipo (id 1) y arma la pose en mm/décimas de grado; cada 50 ms la manda por CAN. También saca de la cola los eventos
de tono y los manda por CAN. Es el **único** que toca el MCP2515.

**Core 1** (`audio_core.c`): lee el micrófono con ADC + DMA a 8 kHz y filtra el ruido; mide el ruido ambiente durante
2 s al arrancar; después detecta los tonos con un banco de Goertzel (N = 320, bins de 1000 y 1300 Hz) y un umbral
adaptativo `max(0.01, μ + 6σ)`, con persistencia de 4 bloques y tiempo muerto entre eventos. Los eventos pasan al core 0
por una `queue_t` de 8 elementos. Pasos DSP: `dsp/` (FIR M = 256, IIR, Goertzel).

Teclas por USB: `C` recalibra el ruido ambiente. Cada 10 s imprime una línea `[MC]` con tiempos del core 1.

## 5. Zumo: qué hace cada core

**Core 0** (`route_follower.c`, lazo de 10 ms): `poll_encoders` → `poll_can` → `console_poll` → arranque de vuelta →
`lap_step` / `transfer_step` / `sound_step` → `console_status` → `perf`. Todo el estado vive en una estructura
(`robot_t`, en `robot.h`).

**Core 1** (`sampler.c`): lee los 5 sensores de reflectancia cada 20 ms. Una lectura espera hasta 5 ms con interrupciones
apagadas; en el core 0 eso frenaba el control, ahora solo frena este core. Publica la muestra más reciente dentro de una
`critical_section`, y el core 0 la copia cuando la necesita.

> **Aviso importante.** Los dos cores esperan con `busy_wait_ms`, **no** con `sleep_ms`. Con `sleep_ms` en ambos cores,
> uno puede perder el despertar de la alarma compartida y quedarse dormido para siempre (síntoma: el Zumo deja de imprimir
> por USB y la lectura del core 1 se congela).

### Archivos del Zumo

| Archivo | Rol |
|---|---|
| `route_follower.c` | `main()`: arranque, lanza el core 1, lazo de 10 ms, lectura de CAN |
| `robot.h` | `robot_t` (todo el estado) y funciones auxiliares |
| `lap.c` | Chequeos de arranque, pure pursuit, pausa por pérdida de pose, camino al centro gris |
| `path.c/.h` | Construye la ruta: rectas exactas + semicírculos + arcos en las esquinas + perfil de velocidad |
| `drive.c/.h` | Velocidad de ruedas en lazo cerrado con los encoders; único lugar que escribe el PWM de los motores |
| `sound_mode.c`, `spinscan.c`, `gradient.c`, `soundnav.c`, `graylevel.c` | Modo sonido: giro de calibración, gradiente de gris, navegación |
| `odometry.c`, `encoders.c` | Odometría y lectura de encoders (PIO) |
| `mcp2515.c` | Driver CAN |
| `sampler.c` | Core 1 (sensores) |
| `console.c`, `perf.c`, `runlog.h` | Teclas USB, línea de estado, tiempos, bitácora de la vuelta |
| `route_config.h` | **Todos los parámetros**: waypoints, ganancias, velocidades, geometría del campo gris |

## 6. La ruta y cómo se sigue

**Waypoints**: 14 puntos P1..P14 en mm, en el sistema de la cámara. La vuelta empieza y termina en P14
(`route_order`, 15 entradas).

**Construcción de la ruta** (`path_build`, tabla `route_segment_type`): cada par de waypoints sobre una recta se maneja
como **recta exacta** (camino más corto). Los pares **1→2, 3→4, 5→6, 7→8, 9→10** son **vueltas en U** en forma de
semicírculo de radio igual a la mitad de la distancia entre las dos rectas, siguiendo la línea negra de la pista. Las
parejas 11→12 y 13→14 son **esquinas** de radio `ROUTE_CORNER_RADIUS_MM` (80 mm). La ruta se muestrea cada ~15 mm con
arco, curvatura y **velocidad** (v ∝ √R en curvas, con límites de frenado y aceleración por mm).

**Seguimiento** (`follow_sample` en `lap.c`, una vez por cada muestra nueva de la cámara):
1. Busca el punto más cercano de la ruta, siempre hacia adelante (ventana de 40 puntos).
2. **Pure pursuit**: apunta a un punto a cierta distancia (*lookahead*) y calcula la curvatura del círculo que lo une.
   El *lookahead* crece con la velocidad en las rectas (hasta 400 mm a 5000 PWM) y se queda en 80 mm en las curvas.
3. Convierte la curvatura en velocidades de rueda `v·(1 ∓ k·ancho/2)`; si el ángulo al objetivo pasa de 90° gira en el lugar.
4. Se detiene si el robot queda a más de 350 mm de la ruta o si pierde la pose.

**Control de ruedas** (`drive.c`): el PWM base viene de la ruta y un **PI sobre los encoders** compensa que los dos
motores no sean idénticos (ganancias KP 1.5, KI 0.10, corrección máxima ±500 PWM).

**Qué usa cada cosa**: la *posición* sale **solo de la cámara**. Los encoders solo igualan las ruedas durante la vuelta
(y alimentan la odometría del modo sonido). Los sensores de reflectancia no siguen la línea: solo miden el gris.

Velocidad por defecto de la vuelta: **5000 PWM** (`ROUTE_CRUISE_SPEED`); las demás magnitudes de curva escalan con
`cruise / ROUTE_SPEED_REF` (2500). Se ajusta antes de arrancar con `+`/`-`.

## 7. Máquina de estados del Zumo

```
CAN_MONITOR ──B / tono 1000 Hz──► RUNNING (vuelta) ──fin de ruta──► RUNNING (al centro gris) ──► SOUND
     ▲                              │  ▲                                                          │
     │                  pose perdida│  │pose recuperada                                          tono
     │                              ▼  │                                                           ▼
     │                       PAUSED_DATA_LOSS                                          va hacia blanco/negro
     └────────────── X (paro manual) / falla ──────► DONE ◄─────────────────────────────── (llegó o paro)
```

- **Arranque** (`B` por USB, botón **A** del Zumo, o el tono de 1000 Hz estando en espera): exige encoders ok, pose fresca y estar a menos
  de 120 mm de P14; si no, lo rechaza e imprime el motivo.
- **Pérdida de pose**: se detienen los motores y la vuelta se reanuda cuando vuelve.
- **Vuelta terminada** → se va sola al centro del campo gris (`GRAY_CENTER_*`).

## 8. Modo sonido (campo gris)

1. **Giro de calibración**: gira 360° en el lugar leyendo los sensores cada 3° para relacionar lectura y dirección.
2. **Esperar el tono**: campo 1 (1000 Hz) = ir al **blanco**; campo 2 (1300 Hz) = ir al **negro**.
3. **Navegar**: ajusta un plano a las lecturas de gris (índice de reflectancia vs. posición) para obtener la dirección del
   gradiente y avanza hacia el lado pedido, con un pequeño zigzag para que la pendiente se note. Para en cuanto se acerca
   al valor de referencia del extremo. La posición viene de la odometría, corregida con la cámara.

Estando en espera, el tono de 1000 Hz **no** significa blanco: arranca la vuelta.

## 9. Teclas del Zumo (USB serial)

`B` arrancar vuelta · `G` ir al centro gris · `W`/`K` simular tono blanco/negro · `+`/`-` velocidad de la vuelta (antes de `B`) ·
`R` leer sensores de gris · `Z` repetir la calibración · `X` paro · `D` volcar la bitácora (CSV) · `C` frame CAN de prueba · `H` ayuda.

Cada segundo imprime una línea de estado con el tiempo máximo del lazo del core 0 y las lecturas del core 1.
Para analizar una vuelta: `D` al terminar y `python3 host_test/analyze_log.py captura.txt salida.png`.

## 10. Compilar y flashear

```
# Zumo
cmake -G Ninja -S Zumo2040_RouteSoundNav -B build/zumo && ninja -C build/zumo
#   → build/zumo/ZumoRouteFollower.uf2
# Pico 2 W
cmake -G Ninja -S Pico2w_PositioningAudio_CAN -B build/pico2w && ninja -C build/pico2w
#   → build/pico2w/Pico2wPositioningAudioCAN.uf2
# Pruebas en PC
make -C tests test
```

Se usa el Pico SDK 2.3.1. Para flashear: BOOTSEL y copiar el `.uf2`. Los puertos `/dev/ttyACM*` **cambian de número**
cada vez que se reinicia una placa; conviene identificarlas por número de serie (`udevadm info`).

## 11. Pruebas y reporte

- `tests/`: 6 pruebas unitarias en PC (odometría, ruta, lazo de ruedas, gradiente, detector de tonos). Resultados en `tests/results/`.
- `report/main.pdf`: reporte final siguiendo el formato de la materia. Los datos que faltan (mediciones en hardware,
  costos, fechas, responsables, fotos) están marcados en rojo como `[TODO]`.

## 12. Lo que no está implementado

Estos puntos del reto **no** existen en el código (el reporte lo dice así):

- Estimación del **radio** y del ángulo **alfa** (LOC-07, 08, 13): el firmware estima la dirección del gradiente, no esos valores.
- Ruta óptima con **Dijkstra** (AUD-07) y filtro de ventana de la cámara (CAM-02).
- Tiempo de espera en un waypoint (CAM-04) y zumbador/LED (CAM-05).
- **Registro por WiFi** de la vuelta: se probó y se quitó (el Pico transmitía bien, pero la red no entregaba los paquetes a la PC). El volcado por USB (`D`) sigue siendo la vía.
- Corrección de la inclinación de la cámara con el ArUco exterior.

## 13. Cosas que conviene recordar

- Si el Zumo deja de imprimir: revisar que ningún lazo use `sleep_ms` en los dos cores (ver §5).
- A 5000 PWM las vueltas en U son lo más delicado; el lookahead de curva fijo en 80 mm es para que el robot no corte el semicírculo.
- El tono de 1000 Hz tiene doble uso (arranque en espera / blanco en modo sonido). Si un tono sobra al terminar la vuelta,
  puede volver a arrancarla estando cerca de P14.
- No hay datos de calibración por sensor ni mediciones reales de varios parámetros (`MEASURE` en `route_config.h`).
