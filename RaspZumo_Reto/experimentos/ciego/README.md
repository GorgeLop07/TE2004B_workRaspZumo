# Navegación sin cámara en el campo gris (2 dic 2026)

Modo ciego: la Zumo se guía solo con sus sensores. La cámara se usa **una vez** para saber dónde arranca y después
solo se registra para medir el error real (líneas `LOC ... cam=... err=...`). Filtro de partículas en la tarea
`Locate` (núcleo 1, FreeRTOS): `localize.c`, `locate_task.c`; giroscopio LSM6DSO en `gyro.c`.

Recorrido de cada prueba: centro gris → esquina negra (−500, −215) → esquina blanca (490, −1060) → esquina negra.

| Archivo | Fuentes de la pose | Error contra la cámara (mediana / máx.) | Llegadas (error real) |
|---|---|---|---|
| `prueba1_gris_v1.txt` | encoders + giroscopio + mapa gris, primera versión | — / 363 mm | 80, 189, 218 mm |
| `prueba2_giro_encoders.txt` | **encoders + giroscopio** (tecla `L`) | **19 / 53 mm** | **23, 31, 40 mm** |
| `prueba2_giro_encoders_gris.txt` | encoders + giroscopio + mapa gris (tecla `O`) | 82 / 185 mm | 79, 190, 155 mm |
| `prueba3_giro_encoders.txt` | encoders + giroscopio (tecla `L`), repetición | 43 / 154 mm | 51, — (cámara sin ver), 73 mm |
| `prueba3_giro_encoders_gris50.txt` | + mapa gris rehecho con los sensores a 50 mm (tecla `O`) | 60 / 142 mm | 62, 46, 128 mm |

Conclusiones:

- El giroscopio da el rumbo: en ~660° de giro coincide con la cámara a menos de 6° (error de escala 0.4 %). Con
  los encoders solos, el patinaje al girar en su lugar hace que el rumbo falle entre 10 y 30 %.
- Al pivotear, `(izq + der) / 2` no es cero porque un motor es más débil; ahora el filtro no avanza al pivotear.
- Meter el mapa gris al filtro lo empeoró. Dos tercios de la hoja son una meseta (~42 µs) que no da información,
  y en la zona oscura el mapa y el modelo del sensor todavía no coinciden lo suficiente (la distancia de los
  sensores al centro del robot, `GRAY_SENSOR_FORWARD_MM`, no está medida). Por eso el gris se usa para
  **confirmar** la llegada (lectura contra la referencia del mapa) y el filtro con gris queda como experimental.

**Prueba 3 (mapa gris con la distancia de los sensores corregida, 35 → 50 mm):** el mapa ya no empeora tanto como
en la prueba 2 (mediana 60 mm contra 82), y el rumbo sale mejor con gris (mediana 3° contra 8°), pero sigue sin
ganarle a encoders + giroscopio solos. Entre repeticiones del mismo modo hay mucha variación (19 contra 43 mm de
mediana en `L`), así que con tres corridas no se puede afirmar una mejora de unos pocos centímetros.

**Prueba 4: secuencia completa sola** (`prueba4_secuencia_completa_ciego_mapa.txt`, registrador interno, tecla `F`).
Vuelta → centro gris con la cámara → al llegar se pasa solo al modo ciego con mapa (`GRAY_AUTO_BLIND 2`) → tonos
reales de la Pico (blanco, negro, blanco). La pose ciega contra la cámara (en el instante en que la cámara vio al
robot): mediana 68 mm, p95 173 mm; rumbo con ~10° de error. Llegadas: el robot creía estar a 24–25 mm de cada
punto, pero la cámara lo vio a 98 mm (negro) y 183 mm (blanco). Igual que en las pruebas 2 y 3, el mapa dentro del
filtro no ayuda: para la demostración conviene `GRAY_AUTO_BLIND 1` (sin mapa) o `0` (con cámara).

**Prueba 5: versión de la presentación** (`prueba5_presentacion.txt`). Misma secuencia que la prueba 4. Llegadas
según la cámara: blanco 34 mm, negro 101 mm (el robot creía estar a 25 mm de ambos). Pose ciega contra la cámara:
mediana 42 mm, p95 81 mm. El máximo de 2.6 m es un salto de la cámara (se dejó de ver el marcador), no del robot.
