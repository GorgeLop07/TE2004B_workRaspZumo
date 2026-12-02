# Logs y herramientas: cómo leer lo que imprime el robot

Las rutas son relativas a `RaspZumo_Reto/`. Los scripts están en `Zumo2040_RouteSoundNav/host_test/` y usan
Python 3 con numpy y matplotlib (`analyze_log.py` usa además pandas).

## 1. Capturar la salida del Zumo por USB

```
python3 Zumo2040_RouteSoundNav/host_test/serlog.py zumo.log 14400     # registra 4 h con marca de tiempo
printf 'd' > zumo.log.tx                                               # manda una tecla al robot
```

- `serlog.py` vuelve a abrir el puerto cuando el robot se reinicia o se desconecta (`## lost` / `## opened`).
- Pone el puerto en modo *raw*, para que la salida del robot no regrese como teclas.
- Lo que se escriba en `<log>.tx` se envía al robot y el archivo se borra.
- Cada línea empieza con los segundos desde que arrancó el logger. Los analizadores ignoran ese prefijo.

## 2. Línea de estado (una por segundo)

```
[RUNNING] CAN=fresh frames=3959 age=50ms | x=-365 y=106 ang=92.0 | idx=120/445 lap audio=none gray=41 |
ctl loop max=857us period max=10007us | gray reads=17251 max=5017us | TEC=0 REC=0 EFLG=0x00 rx overflows=2 |
CPU core0=4.6% core1=1.9% idle=193% | log drops=0 | stop=lap complete
```

| Campo | Qué significa |
|---|---|
| Estado | Uno de: `CAN_MONITOR` (esperando), `RUNNING`, `PAUSED_DATA_LOSS` (sin cámara), `SOUND`, `MAPPING`, `DONE` |
| `CAN` | `fresh` si la pose llegó hace poco y con secuencia nueva |
| `x`, `y`, `ang` | Última pose de la cámara: mm y grados |
| `idx` | Punto de la ruta, y fase (`lap` o `to-centre`) |
| `ctl loop max`, `period max` | Peor paso y peor periodo del lazo de control |
| `TEC`, `REC`, `EFLG` | Errores del bus CAN |
| `stop` | Por qué se detuvo la última vez |

## 3. Mensajes de eventos

| Mensaje | Cuándo |
|---|---|
| `Route start accepted (...)` | Arranque de la vuelta, con la configuración |
| `Start refused: ...` | Arranque rechazado (y el motivo) |
| `Passed P5 at 8.28 s (off path 13 mm)` | Cada waypoint |
| `One lap complete at P14 in 21.08 s` | Fin de la vuelta |
| `Going to the gray centre ...` / `At the gray field centre` | Traslado al centro |
| `BLIND mode ON: pose from encoders + gyro + gray map ...` | Entra al modo ciego |
| `AUDIO CMD field=1 snr=4 dB ... -> go to WHITE` / `Tone -> WHITE target` | Tono recibido por CAN 0x102 |
| `ARRIVED WHITE target (490,-1060): blind estimate (...) 25 mm off, camera (...) 34 mm off; gray 41 us, reference 42 us (-2 %)` | Llegada a un punto: lo que creía el robot, lo que vio la cámara y la lectura de gris contra la referencia |

Líneas de alta frecuencia (el registrador interno no las guarda):

| Línea | Frecuencia | Contenido |
|---|---|---|
| `RUNNING ARC ...` | Cada 200 ms durante la vuelta | Pose estimada, cámara, error lateral, curvatura, velocidad, PWM |
| `GOTO ...` | Cada 200 ms yendo a un punto | Pose usada, cámara, distancia y error de rumbo |
| `LOC blind=(...) cam=(...) err=...` | Cada 500 ms en modo ciego | Filtro contra cámara (la cámara va retrasada, así que este error incluye el retraso) |

## 4. Registro de la vuelta (teclas `x` y luego `d`)

Bloque `#LOG_BEGIN ... #LOG_END`:
- `#META` trae la configuración de esa vuelta.
- Hay una fila `L,...` cada 50 ms y otra por cada muestra de cámara.
- Columnas: `t_ms, x_mm, y_mm, angle_ddeg, seq, pivot, path_idx, xte_mm, alpha_ddeg, curvature, speed, cmd_l, cmd_r,
  enc_l, enc_r, trim_l, trim_r, est_x, est_y, est_ang, cam, age_ms, cam_err`.
- Caben ~80 s. Se borra al arrancar la vuelta.

```
python3 Zumo2040_RouteSoundNav/host_test/analyze_log.py vuelta.txt vuelta.png
```

Imprime:
- Tiempo de vuelta.
- Error lateral (medio, p95, máximo).
- Periodo y edad de la cámara.
- Error del estimador contra la cámara.
- *Ticks* por PWM (sirve para notar la batería baja).

## 5. Registrador interno de toda la corrida (tecla `f`)

Bloque `#FLIGHT_BEGIN ... #FLIGHT_END`:
- **Eventos** `E,<t_ms> <texto>`: todos los mensajes salvo los de alta frecuencia. Anillo de 5 KB.
- **Trayectoria** `F,t_ms,state,flags,x,y,th_ddeg,cam_x,cam_y,cam_th_ddeg,cam_age_ms,spread_mm,gray_us`: un
  registro cada 250 ms durante `RUNNING`, `PAUSED` y `SOUND`. Caben 600 registros (150 s). Si la corrida es más
  larga, se pierde lo más viejo, normalmente la vuelta, que tiene su propio registro.
  - `flags`: 1 = ciego, 2 = con mapa de gris, 4 = traslado al centro, 8 = yendo a un punto, 16 = el punto es el
    blanco.
  - `x`, `y`, `th` son la pose con la que se guía el robot. `cam_*` es la última pose de la cámara y `cam_age_ms` su
    edad.
- Se borra al arrancar la vuelta o el traslado (tecla `G`).

```
python3 Zumo2040_RouteSoundNav/host_test/analyze_flight.py corrida.txt corrida.png
```

Imprime los eventos y las llegadas. En modo ciego también da el error contra la cámara: compara cada pose de la
cámara con la pose del robot **en el instante en que la cámara lo vio** (interpola la trayectoria). La gráfica
muestra la cámara, la pose normal y la pose ciega.

## 6. Otras herramientas

| Script | Para qué |
|---|---|
| `sim_lap.py` | Simulador de la vuelta con el `path.c` y el `pose_est.c` reales y el modelo de retraso de la cámara. Ejemplo: `CRUISE=5500 ROUTE_LOOKAHEAD_MAX_MM=120 python3 sim_lap.py new out.png`. Da tiempos ~1.5 s más optimistas que la pista, pero sirve para comparar cambios. |
| `pathtool.py` | Carga la ruta (densa o geométrica; `NO_SURVEY=1` fuerza la geométrica), curvatura y velocidad |
| `survey_to_route.py` | Genera `survey_route.h` a partir de los puntos de la línea medidos con la tecla `V` |
| `gray_map.py` | Descarga y grafica los barridos del campo gris y genera `gray_map_grid.h` (ver su encabezado) |
| `sim_sound.py`, `sim_path.py` | Simulaciones del modo sonido por gradiente y de la ruta geométrica (versiones anteriores) |

## 7. Catálogo de experimentos (`experimentos/`)

| Carpeta | Contenido | Índice |
|---|---|---|
| `vueltas/` | Una vuelta por archivo, de la primera medición (34.4 s) a la versión de la presentación | Tabla en `experimentos/README.md` |
| `ciego/` | Pruebas del modo ciego (1–3 del compañero; 4 y 5 son la secuencia completa con el registrador) | `experimentos/ciego/README.md` |
| `gris/` | Barridos del campo gris y el mapa | `experimentos/gris/README.md` |
| `ruta/` | Puntos de la línea medidos y la gráfica de la ruta | — |
| `sonido/`, `primeras_pruebas/` | Capturas de las primeras integraciones (CAN, tonos) | — |

**Ajustar el estimador con registros reales:** se compila `pose_est.c` como biblioteca compartida (`gcc -shared
-fPIC pose_est.c odometry.c`). Después se reproducen los encoders y las muestras de cámara de un registro de vuelta
con otros parámetros, y se compara la diferencia contra la cámara. Así se eligieron los valores de la vuelta J
(diferencia mediana de 8.2 a 3.7 mm).
