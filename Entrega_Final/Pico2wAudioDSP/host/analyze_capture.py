#!/usr/bin/env python3
"""Analiza los CSV de capture.py (uno por condicion) y produce la tabla de mediciones.

Por cada captura y cadena (sin filtro / FIR / IIR):
  - SNR de banda ancha a la salida: tono = A^2/2 (A = amplitud de Goertzel en el bin del tono),
    ruido = potencia de salida - tono.  (Misma definicion que host/bench.cpp.)
  - Acierto por bloque: mag[campo] >= umbral calibrado Y mag[campo] > mag[otro campo].
  - Con field=0 (solo ruido): bloques que superarian el umbral (falsa alarma por bloque).
Uso:  python3 analyze_capture.py captures/*.csv        ->  captures/resumen.csv y tabla en pantalla
"""
import csv, math, re, sys, os

CH = ["sin_filtro", "FIR", "IIR"]
def read(path):
    meta, rows = {}, []
    with open(path) as f:
        first = f.readline()
        for kv in re.findall(r"(\w+)=(\S+)", first): meta[kv[0]] = kv[1]
        for r in csv.DictReader(f): rows.append({k: float(v) for k, v in r.items()})
    return meta, rows

def analyze(path, skip=10):
    meta, rows = read(path); field = int(meta.get("field", 1))
    rows = [r for r in rows if r["thrRawA1"] > 0][skip:]      # thr=0: aun calibrando
    out = []
    names = ["Raw", "FIR", "IIR"]
    for c, nm in enumerate(names):
        p = [r["p" + nm] for r in rows]
        a = [(r[nm.lower() + "A1"], r[nm.lower() + "A2"]) for r in rows]
        thr = [(r["thr" + nm.capitalize() + "A1"], r["thr" + nm.capitalize() + "A2"]) for r in rows]
        res = dict(file=os.path.basename(path), label=meta.get("label", ""), field=field, snr_nominal=meta.get("snr_db", "nan"), chain=CH[c], blocks=len(rows))
        res["noise_power_dBFS"] = 10 * math.log10(sum(p) / len(p)) if rows else float("nan")
        if field in (1, 2):
            i = field - 1
            tone = [x[i] ** 2 / 2 for x in a]
            # Potencias PROMEDIADAS (no dB por bloque): pOut - tono por bloque puede salir <= 0 por el error de
            # estimacion de Goertzel y eso inflaria el promedio en dB.
            pt = sum(tone) / len(tone); pn = max(sum(p) / len(p) - pt, 1e-12)
            res["snr_out_db"] = 10 * math.log10(max(pt, 1e-12) / pn)
            res["block_hit_pct"] = 100 * sum(1 for x, t in zip(a, thr) if x[i] >= t[i] and x[i] > x[1 - i]) / len(rows)
        else:
            res["snr_out_db"] = float("nan")
            res["block_hit_pct"] = 100 * sum(1 for x, t in zip(a, thr) if x[0] >= t[0] or x[1] >= t[1]) / len(rows)
        out.append(res)
    for o in out[1:]:
        o["snr_gain_db"] = o["snr_out_db"] - out[0]["snr_out_db"]
    out[0]["snr_gain_db"] = 0.0
    return out

if __name__ == "__main__":
    files = [f for f in sys.argv[1:] if f.endswith(".csv") and "resumen" not in f]
    if not files: sys.exit(__doc__)
    allr = [r for f in files for r in analyze(f)]
    print(f"{'captura':<22}{'campo':>6}{'SNR nom':>8}  {'cadena':<11}{'bloques':>8}{'SNR sal [dB]':>13}{'ganancia':>10}{'acierto/bloque %':>18}")
    for r in allr:
        print(f"{r['label']:<22}{r['field']:>6}{r['snr_nominal']:>8}  {r['chain']:<11}{r['blocks']:>8}{r['snr_out_db']:>13.2f}{r['snr_gain_db']:>10.2f}{r['block_hit_pct']:>18.1f}")
    outdir = os.path.dirname(files[0]) or "."
    with open(os.path.join(outdir, "resumen.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(allr[0].keys())); w.writeheader(); w.writerows(allr)
    print("->", os.path.join(outdir, "resumen.csv"))
