#!/usr/bin/env python3
"""Genera tablas.tex (tablas del reporte) directamente de los CSV del banco de pruebas."""
import csv
OUT = "../../host/out"
rows = lambda n: list(csv.DictReader(open(f"{OUT}/{n}")))
SC = [("AWGN", "AWGN"), ("AWGN+NoiseX", "AWGN + NoiseX"), ("NoiseX", "NoiseX")]
sw = rows("snr_sweep.csv"); st = [x for x in rows("stress.csv") if x["snr_db"] != "false_alarms"]
g = lambda sc, snr, ch, k: float(next(x[k] for x in sw if x["scenario"] == sc and float(x["snr_db"]) == snr and x["chain"] == ch))
r = lambda sc, snr, ch: 100 * float(next(x["correct_rate"] for x in st if x["scenario"] == sc and float(x["snr_db"]) == snr and x["chain"] == ch))
L = []
L.append(r"\begin{tabular}{@{}l l rrrr@{}}\toprule")
L.append(r"Escenario & Cadena & $-5$ dB & $0$ dB & $5$ dB & $10$ dB \\ \midrule")
for sc, nm in SC:
    for i, ch in enumerate(["FIR", "IIR"]):
        L.append(f"{nm if i == 0 else ''} & {ch} & " + " & ".join(f"{g(sc, s, ch, 'snr_gain_db'):+.1f}" for s in (-5, 0, 5, 10)) + r" \\")
    L.append(r"\addlinespace[2pt]")
L[-1] = r"\bottomrule\end{tabular}"
open("tabla_snr.tex", "w").write("\n".join(L))
L = [r"\begin{tabular}{@{}l l rrrrr@{}}\toprule", r"Escenario & Cadena & $-5$ & $0$ & $5$ & $10$ & $-10$ dB \\ \midrule"]
for sc, nm in SC:
    for i, ch in enumerate(["sin_filtro", "FIR", "IIR"]):
        L.append(f"{nm if i == 0 else ''} & {ch.replace('_', ' ')} & " + " & ".join(f"{r(sc, s, ch):.0f}" for s in (-5, 0, 5, 10, -10)) + r" \\")
    L.append(r"\addlinespace[2pt]")
L[-1] = r"\bottomrule\end{tabular}"
open("tabla_acierto.tex", "w").write("\n".join(L))
print(open("tabla_snr.tex").read()); print(open("tabla_acierto.tex").read())

# --- Tabla de robustez del borde (-10 dB): 3 semillas (calibracion y ruido distintos) ---
seeds = {"12345": "stress.csv", "777": "stress_seed777.csv", "2024": "stress_seed2024.csv"}
D = {k: [x for x in rows(v) if x["snr_db"] != "false_alarms"] for k, v in seeds.items()}
L = [r"\begin{tabular}{@{}l l rrr r@{}}\toprule", r"Escenario & Cadena & sem.\ 12345 & sem.\ 777 & sem.\ 2024 & media \\ \midrule"]
for sc, nm in SC:
    for i, ch in enumerate(["sin_filtro", "FIR", "IIR"]):
        v = [100 * float(next(x["correct_rate"] for x in D[k] if x["scenario"] == sc and float(x["snr_db"]) == -10 and x["chain"] == ch)) for k in seeds]
        L.append(f"{nm if i == 0 else ''} & {ch.replace('_', ' ')} & " + " & ".join(f"{a:.0f}" for a in v) + f" & {sum(v)/3:.0f}" + r" \\")
    L.append(r"\addlinespace[2pt]")
L[-1] = r"\bottomrule\end{tabular}"
open("tabla_semillas.tex", "w").write("\n".join(L))
