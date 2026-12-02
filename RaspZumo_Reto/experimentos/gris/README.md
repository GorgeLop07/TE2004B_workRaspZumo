# Barridos del campo gris (2 dic 2026)

Modo barrido de la Zumo: tecla `M` (zigzag por la hoja), `N` continúa si se detuvo, `J` descarga. Cada muestra
tiene la pose estimada, la última posición de la cámara y los 5 sensores.

| Archivo | Zona | Muestras | Lecturas |
|---|---|---|---|
| `esquinas_hoja.txt` | 4 esquinas de la hoja (centro del robot, cámara, mm) | — | — |
| `barrido5_3pasadas.txt` | **toda la hoja, 3 pasadas** (X, Y, X desplazada 40 mm), 35 carriles rectos, una muestra cada 25 mm | 1521 | 30–191 µs |
| `barrido4_completo.txt` | **toda la hoja**, 11 carriles a 80 mm, una muestra cada 20 mm | 686 | 30–390 µs |
| `barrido1_centro.txt` | 60 × 60 cm alrededor de (50, −580) | 784 | 36–58 µs |
| `barrido2_intento.txt` | se atoró al primer giro | 71 | 64–73 µs |
| `barrido3_oscuro.txt` | 40 × 35 cm alrededor de (−200, −250) | 500 | 42–232 µs |

**Resultado** (`mapa_hoja.png`, curva en `mapa_hoja_curva.csv`):

- La hoja va de x = −547 a 536 mm y de y = −1109 a −167 mm (cámara). Su centro es (−5, −638).
- El degradado es radial desde la **esquina blanca (535, −1105)**, ~43 µs, hacia la **esquina oscura (−547, −174)**, ~128 µs.
- La lectura se queda en una meseta de ~42 µs hasta ~700 mm de la esquina blanca y después sube (60 µs a 1 m,
  ~100 µs a 1.25 m, ~200 µs en la esquina oscura). En la meseta, la reflectancia no distingue posiciones; fuera de
  ella la curva es monótona y sirve como calibración radio ↔ lectura (REQ-LOC-07).

Regenerar: `python3 ../../Zumo2040_RouteSoundNav/host_test/gray_map.py sheet mapa_hoja.png esquinas_hoja.txt barrido4_completo.txt barrido1_centro.txt barrido3_oscuro.txt`

**Mapa robusto** (`mapa_gris_robusto.png`, cuadrícula en `mapa_gris_robusto_grid.csv`): todas las corridas juntas en
celdas de 20 mm, con la mediana de cada celda y los offsets de los sensores quitados. Cubre el 96 % de la hoja y el
88 % de las celdas tiene 2 o más carriles. La mancha de cinta en (0, −1150), en la orilla de abajo, solo aparecía en
un sensor del barrido 4 y la mediana la elimina; el script marca y reemplaza esas manchas (columna `tape`).

**Qué tanto ubica la lectura sola:** con el ruido medido (~6 µs por sensor), una lectura ubica al robot a menos de
5 cm en la dirección del degradado solo en el 32 % de la hoja (la parte oscura). En la meseta clara hace falta la
odometría para saber dónde está.

Regenerar el mapa robusto: `python3 ../../Zumo2040_RouteSoundNav/host_test/gray_map.py grid mapa_gris_robusto.png esquinas_hoja.txt barrido5_3pasadas.txt barrido4_completo.txt barrido1_centro.txt barrido3_oscuro.txt`

**Distancia de los sensores al centro del robot (`GRAY_SENSOR_FORWARD_MM`).** No se midió a mano: se ajustó con
los mismos datos. En el barrido de 3 pasadas cada zona se recorrió en direcciones opuestas; si la distancia está
mal, el mapa "de ida" queda corrido contra el "de vuelta". El desacuerdo es mínimo con ~51 mm (valle plano de 46 a
61 mm), no los 35 mm que estaban puestos. Ahora es 50 mm en el firmware, y los mapas se regeneran con
`GRAY_FWD_MM=50` (los volcados anteriores dicen `sensor_fwd=35`).
