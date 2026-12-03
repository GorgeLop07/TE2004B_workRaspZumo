# Evidencia SIMULADA (formato de ejemplo) - NO son mediciones fisicas

Estos archivos los genero `host/sim_pico` (misma cadena DSP C que corre en la Pico 2 W, pero con un
microfono **sintetico**: offset 0.03 + ruido blanco sigma=0.10 + tono) y se capturaron con los mismos
`capture.py` / `analyze_capture.py` que se usaran con la placa. Sirven para:
- mostrar como se ve la evidencia de terminal (`*.consola.txt`, `*.log`) y los datos (`*.csv`, `resumen.csv`);
- ensayar el procedimiento antes de tener la placa.

**No** se deben presentar como mediciones del microfono fisico ni llenar con ellos las columnas "Valor medido".
Lo que NO puede simularse y sigue pendiente en la placa: CPU/us por muestra (benchmark `b`), fs real, overruns,
offset real del MAX4466, pico a pico, clipping y CAN. En las lineas `[AUD]` del simulador, `CPU=n/d` lo indica.

Reproducir: `cd host && make sim_pico` y luego `python3 fake_pico.py --snr 5 --field 1 &` y
`python3 capture.py record --port <ruta> --label x --field 1 --snr 5 --seconds 15 --out sim_out --yes`.
