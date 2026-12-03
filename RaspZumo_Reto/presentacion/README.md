# Firmware para la presentación

Versión probada en la pista el 2 de diciembre de 2026 (etiqueta `presentacion`). Se compiló desde este mismo commit.

| Archivo | Placa | Código |
|---|---|---|
| `ZumoRouteFollower.uf2` | Zumo 2040 (RP2040) | `Zumo2040_RouteSoundNav/` |
| `Pico2wPositioningAudioCAN.uf2` | Pico 2 W (RP2350) del shield | `Pico2w_PositioningAudio_CAN/` |
| `AgroZumo_Presentacion_Final.pptx` | — | Presentación final (35 diapositivas, incluye el módulo DSP y los videos de las pruebas) |

**Para flashear:** mantener BOOTSEL (en el Zumo, el botón de bootloader), conectar el USB y copiar el `.uf2` a la
unidad `RPI-RP2` (Zumo) o `RP2350` (Pico 2 W). La Pico 2 W se conecta a la red `embedded`.

## Qué hace, en orden y sin cable

1. **Vuelta sobre la línea:**
   - Arranca con el botón **A**, con el robot en P14 viendo hacia P1.
   - Recorre P14 → P1 → … → P14 con la cámara + encoders, en ~18.6 s con batería cargada.
   - Cuenta cada waypoint al pasarlo.
2. **Traslado al centro del campo gris**, con la cámara + encoders.
3. **Al llegar al centro, se pasa solo al modo ciego:** encoders + giroscopio + mapa de gris. La cámara solo se
   registra para comparar.
4. **Tonos de la Pico:** 1000 Hz lo manda al punto **blanco** y 1300 Hz al **negro**. Al llegar, lee los 5 sensores y
   los compara con la referencia del mapa.

Para quitar el modo ciego hay que cambiar `GRAY_AUTO_BLIND` en `route_config.h` y recompilar:
- `1`: ciego sin mapa.
- `0`: con cámara.

## Antes de presentar

- **Cargar la batería del Zumo.** Con la batería baja, la vuelta pasa de ~18.6 s a ~21 s y se sale más de la línea.
- Encender el Zumo y revisar por USB que imprima `CANSTAT after reset=0x80` y `Gyro (LSM6DSO): ready`. Si CANSTAT
  sale en 0x00, acomodar el módulo CAN y presionar Reset (el robot pita mientras lo reintenta).
- La cámara tiene que estar mandando: en la línea de estado, `CAN=fresh` y la pose cerca de (−420, 100) en P14.
  Si el arranque se rechaza, suenan dos pitidos graves.

## Después de la corrida (opcional, con el USB y sin presionar Reset)

| Tecla | Qué descarga | Cómo analizarlo |
|---|---|---|
| `x`, luego `d` | Registro de la vuelta | `python3 Zumo2040_RouteSoundNav/host_test/analyze_log.py vuelta.txt vuelta.png` |
| `f` | Registrador interno: toda la corrida | `python3 Zumo2040_RouteSoundNav/host_test/analyze_flight.py corrida.txt corrida.png` |

## Resultados de la prueba final (batería baja)

- **Vuelta:** 21.1 s, error lateral medio 17 mm, máx. 48 mm. Los 14 waypoints se contaron en orden.
  Registro: `experimentos/vueltas/lap_M_presentacion.txt`.
- **Llegadas en modo ciego con mapa, error real según la cámara:**
  - Blanco: 34 mm.
  - Negro: 101 mm. La lectura de gris salió 28 % más oscura que la referencia, así que se metió de más hacia la
    esquina oscura.

  Registro: `experimentos/ciego/prueba5_presentacion.txt`.
- Con batería cargada, la misma configuración dio 18.6 s y 12.5 / 32 mm (vuelta J, `experimentos/vueltas/`).

Cómo funciona todo: `../FUNCIONAMIENTO.md`.
