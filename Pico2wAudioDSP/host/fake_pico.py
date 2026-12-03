#!/usr/bin/env python3
"""Pico SIMULADA en un pty (NO es hardware): lanza ./sim_pico (misma cadena DSP, microfono sintetico)
y la expone como puerto serial. Sirve para probar/ensayar capture.py y analyze_capture.py sin placa.
Uso: python3 fake_pico.py --snr 5 --field 1 & ; python3 capture.py record --port <ruta impresa> ..."""
import os, pty, subprocess, sys, select, tty
here = os.path.dirname(os.path.abspath(__file__))
m, s = pty.openpty(); tty.setraw(s)
print(os.ttyname(s), flush=True)
p = subprocess.Popen([os.path.join(here, "sim_pico")] + sys.argv[1:], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
os.set_blocking(p.stdout.fileno(), False)
while p.poll() is None:
    r, _, _ = select.select([m, p.stdout], [], [], 0.1)
    if m in r:
        try: d = os.read(m, 256)
        except OSError: break
        p.stdin.write(d)
    if p.stdout in r:
        d = p.stdout.read(65536)
        if d: os.write(m, d.replace(b"\n", b"\r\n"))
