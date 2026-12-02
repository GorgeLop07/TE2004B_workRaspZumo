# Experimentos

Registros y gráficas de las pruebas en la pista. No forman parte del firmware.

- `vueltas/`: un archivo por vuelta.
  - El `.txt` es el volcado del Zumo (tecla `d`).
  - El `.png` es la gráfica de `analyze_log.py`: ruta, error lateral, velocidades y retraso de la cámara.
- `primeras_pruebas/`: capturas de CAN y de la Pico de las primeras integraciones.
- `sonido/`: capturas del modo sonido y de la detección de tonos.
- `ruta/`: puntos de la línea medidos con la cámara (`survey_points.txt`) y gráfica de la ruta resultante.

Para analizar una vuelta:

```
python3 ../Zumo2040_RouteSoundNav/host_test/analyze_log.py vueltas/lap_K_slow275.txt salida.png
```

## Evolución del tiempo de vuelta

"Error" es el error lateral de la pose de la cámara contra la ruta: medio / máximo, en mm. Antes de la vuelta E, la
ruta de referencia era la geométrica (rectas y semicírculos entre waypoints), así que esos errores no se comparan
directamente con los de después.

| Vuelta | Tiempo | Error medio / máx. | Cambio probado |
|---|---|---|---|
| `baseline_5000` | 34.4 s | 57 / 180 | Punto de partida: se guía solo con cada muestra de la cámara, cruise 5000 |
| `A_estimator_5000` | 27.8 s | 63 / 131 | Estimador de pose (encoders cada 10 ms + cámara corregida por su retraso) |
| `B_slow250` | 26.0 s | 72 / 145 | Curvas más rápidas (radio de frenado 250): más error, se descartó |
| `C_rtos` | 27.6 s | 54 / 114 | Firmware en FreeRTOS SMP (cuatro tareas, dos núcleos) |
| `D_gains` | 28.3 s | 49 / 106 | Ganancia de giro distinta por lado |
| `E_survey` | 24.8 s | 13.5 / 26 | Ruta que sigue la forma medida de la línea |
| `F_gains` | 24.6 s | 12.7 / 26 | Ajuste de ganancias de giro (checkpoint "ruta funcionando") |
| `G_ramps` | 22.9 s | 22.7 / 41 | Rampas de aceleración y frenado ×2 |
| `H_motorcomp` | 20.8 s | 14.3 / 40 | Compensación del motor izquierdo (×1.045) y PWM máx. 6000 |
| `I_5500` | 19.3 s | 20.3 / 48 | Cruise 5500 |
| `J_estimator` | 18.6 s | **12.5 / 32** | Parámetros del estimador ajustados con los registros de H e I: **configuración final** (la más precisa) |
| `K_slow275` | **18.1 s** | 13.9 / 42 | Radio de frenado en curva 275 mm: la más rápida, pero se sale más; se regresó a 400 |
| `L_right112` | 18.2 s | 16.2 / 46 | Ganancia derecha 1.12: peor en las rectas, se regresó a 1.20 |
| `final` | 18.4 s | 19.3 / 62 | Verificación con la configuración de K |
| `M_presentacion` | 21.1 s | 17.1 / 48 | Versión de la presentación (configuración J, con modo ciego al final). Batería baja: los motores daban ~17 % menos velocidad por PWM |

En la vuelta `final` cambió la entrega de la cámara: llegaron todas las muestras, cada 90 ms y con 175 ms de retraso,
en lugar de pares cada 200 ms. Además, las muestras traían más ruido (p95 de 24 mm contra 14 mm en K). Al repetir el
estimador sobre ese registro con otras ganancias, la mejora es menor al 10 %. Es decir, el error extra viene de las
muestras de la cámara, no de la configuración.
