#!/usr/bin/env python3
"""Figura del reporte final. Solo grafica los CSV que genera host/bench (no disena nada)."""
import csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = "../../host/out"
rows = lambda n: list(csv.DictReader(open(f"{OUT}/{n}")))
COL = {"sin_filtro": "gray", "FIR": "tab:blue", "IIR": "tab:orange"}
LAB = {"sin_filtro": "sin filtro", "FIR": "FIR", "IIR": "IIR"}

fig, ax = plt.subplots(1, 3, figsize=(13, 3.5))
s = rows("spectra.csv")
f = np.array([float(x["f_hz"]) for x in s]); m = f <= 2200
for key, ch in [("raw_db", "sin_filtro"), ("fir_db", "FIR"), ("iir_db", "IIR")]:
    ax[0].plot(f[m], np.array([float(x[key]) for x in s])[m], c=COL[ch], lw=.9, label=LAB[ch], alpha=.9 if ch != "sin_filtro" else .6)
for t in (1000, 1300): ax[0].axvline(t, c="red", ls=":", lw=.8)
ax[0].set(xlabel="f [Hz]", ylabel="PSD [dB]", title="(a) Espectro a SNR = 0 dB (AWGN + 2 NoiseX-92)"); ax[0].legend(fontsize=8); ax[0].grid(alpha=.3)

sw = [x for x in rows("snr_sweep.csv") if x["scenario"] == "AWGN+NoiseX"]
for ch in COL:
    d = [x for x in sw if x["chain"] == ch]
    ax[1].plot([float(x["snr_db"]) for x in d], [float(x["snr_out_db"]) for x in d], "o-", c=COL[ch], label=LAB[ch])
ax[1].set(xlabel="SNR de entrada [dB]", ylabel="SNR de salida [dB]", title="(b) SNR de banda ancha tras el filtro"); ax[1].grid(alpha=.3); ax[1].legend(fontsize=8)

st = [x for x in rows("stress.csv") if x["snr_db"] != "false_alarms" and x["scenario"] == "AWGN+NoiseX"]
for ch in COL:
    d = [x for x in st if x["chain"] == ch]
    ax[2].plot([float(x["snr_db"]) for x in d], [100 * float(x["correct_rate"]) for x in d], "o-", c=COL[ch], ms=4, label=LAB[ch])
ax[2].axvspan(-5, 10, color="green", alpha=.07)
ax[2].set(xlabel="SNR de entrada [dB]", ylabel="Comandos correctos [%]", title="(c) Curva de estrés (AWGN + NoiseX-92)"); ax[2].invert_xaxis(); ax[2].grid(alpha=.3); ax[2].legend(fontsize=8)
fig.tight_layout(); fig.savefig("fig_hallazgos.png", dpi=170)
