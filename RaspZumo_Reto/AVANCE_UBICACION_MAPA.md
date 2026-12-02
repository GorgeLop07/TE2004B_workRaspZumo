# Avance: campo gris, mapa y ubicación sin cámara (2 dic 2026)

Resumen de lo que se agregó al firmware del Zumo (`Zumo2040_RouteSoundNav/`) después de la vuelta en FreeRTOS:
ir a un punto, el mapa del campo gris y la navegación sin la cámara. Los detalles y los registros de cada prueba
están en `experimentos/gris/README.md` y `experimentos/ciego/README.md`.

## 1. Qué hay nuevo

| Pieza | Archivos | Qué hace |
|---|---|---|
| Ir a un punto | `goto.c/.h` | Gira en su lugar si el punto le queda a más de 60°, luego avanza en arco y frena al acercarse. Modo línea para seguir un segmento recto. Reemplaza la ruta al centro gris (ya no existe el paro `too far from path`). |
| Tonos → puntos | `sound_mode.c` | En modo sonido, 1000 Hz manda al punto blanco y 1300 Hz al negro. Al llegar promedia los 5 sensores y compara con la lectura de referencia del mapa. |
| Barrido del campo | `graymap.c/.h`, `sound_mode.c` | Recorre la hoja en carriles rectos (3 pasadas: X, Y y X desplazada) y guarda pose + 5 sensores cada 25 mm. Si se atora, salta el punto; `N` reanuda. |
| Mapa gris | `host_test/gray_map.py`, `gray_map_grid.h` | En la PC: mediana por celda de 20 mm, limpieza de cintas, curva lectura vs. radio y la tabla que se compila en el Zumo (55 × 48 celdas, un byte cada una). |
| Giroscopio | `gyro.c/.h` | Driver del LSM6DSO (I2C0, GP4/GP5). Da el rumbo aunque las orugas patinen. El sesgo se recalcula cuando el robot está quieto. |
| Ubicación sin cámara | `localize.c/.h`, `locate_task.c/.h` | Filtro de partículas en la tarea `Locate` (núcleo 1, prioridad 2, 50 ms): encoders + giroscopio y, opcional, el mapa gris. Cola de odometría desde `Control`, buzón de pose de regreso. |
| Pruebas en PC | `tests/unit_zumo.c` | UT-09 ir a un punto, UT-10 barrido, UT-11 ubicación sin cámara con el mapa real. Todas pasan. |

Tareas de FreeRTOS ahora: `Can` (núcleo 0), `Control` (núcleo 0), `Gray` (núcleo 1), `Locate` (núcleo 1), `Monitor`
(núcleo 1).

## 2. Teclas nuevas (monitor serial del Zumo)

| Tecla | Qué hace |
|---|---|
| `G` | Ir al centro gris |
| `W` / `K` | Simular el tono blanco / negro (ir a ese punto) |
| `0` / `1` / `2` | Guardar el centro / punto blanco / punto negro en la pose actual (imprime los `#define`) |
| `M` / `N` / `J` | Barrido del campo / reanudarlo / descargar las muestras (CSV) |
| `L` | Modo ciego: encoders + giroscopio, la cámara solo se registra para comparar |
| `O` | Modo ciego con el mapa gris dentro del filtro (experimental) |

## 3. Resultados

**Hoja gris** (medida con la cámara): x de −547 a 536 mm, y de −1109 a −167 mm; centro (−5, −638).
Degradado radial desde la esquina blanca (535, −1105), ~43 µs, hasta la oscura (−547, −174), ~125 µs.
La lectura se queda en una meseta de ~42 µs hasta ~700 mm de la esquina blanca; solo el tercio oscuro de la hoja
permite ubicar con la lectura.

**Barridos:** 4 corridas, la última con 3 pasadas sobre toda la hoja (1521 muestras). El mapa robusto cubre el 96 %
de la hoja y el 90 % de las celdas tiene 2 o más carriles. La distancia de los sensores al centro del robot se ajustó
con los mismos datos: ~51 mm (antes estaba en 35).

**Ir a los puntos con cámara:** blanco y negro con ~26 mm de error.

**Ir a los puntos sin cámara** (centro → negro → blanco → negro, la cámara solo registra el error):

| Prueba | Fuentes | Error contra la cámara (mediana / máx.) | Llegadas |
|---|---|---|---|
| 2 | encoders + giroscopio (`L`) | 19 / 53 mm | 23, 31, 40 mm |
| 2 | + mapa gris, sensores a 35 mm (`O`) | 82 / 185 mm | 79, 190, 155 mm |
| 3 | encoders + giroscopio (`L`) | 43 / 154 mm | 51, —, 73 mm |
| 3 | + mapa gris, sensores a 50 mm (`O`) | 60 / 142 mm | 62, 46, 128 mm |

El giroscopio es lo que hace funcionar el modo ciego: en ~660° de giro coincide con la cámara a menos de 6°. Con
encoders solos, el patinaje al girar en su lugar mete errores de 10 a 30 % en el rumbo. El mapa gris dentro del
filtro todavía no mejora la posición; se usa para confirmar la llegada.

## 4. Qué se puede mejorar

**Precisión del mapa gris:**
- Medir la distancia de la fila de sensores al centro del robot con regla (hoy es un ajuste de los datos, ~51 mm con
  un valle plano de 46 a 61 mm) y rehacer el mapa con ese valor.
- Barrer más lento y con carriles más juntos en el tercio oscuro, que es la única zona útil para ubicar.
- Compensar el retraso entre la lectura de los sensores y la pose de la cámara al construir el mapa.
- Leer los sensores con los emisores apagados y restar (luz ambiente y reflejos de la hoja brillosa).
- Calibrar cada sensor con dos puntos (claro y oscuro), no solo con su desfase.

**Uso del mapa en la ubicación:**
- Usar la curva 1D lectura → distancia a la esquina blanca (`experimentos/gris/mapa_hoja_curva.csv`) solo cuando la
  lectura sale de la meseta (> ~55 µs), en vez de la tabla 2D en toda la hoja.
- Repetir más corridas de `L` contra `O`: entre repeticiones del mismo modo la mediana varió de 19 a 43 mm.
- El filtro tarda hasta ~38 ms de los 50 ms de su periodo (el RP2040 no tiene FPU): bajar partículas o usar tablas
  para seno/coseno.

**Otros:**
- Los carriles del barrido 4 salieron inclinados por el radio de llegada; desde el barrido 5 se siguen como líneas.
- La carpeta `build/zumo` del repo trae la caché de CMake de otra máquina: compilar en otra carpeta.
