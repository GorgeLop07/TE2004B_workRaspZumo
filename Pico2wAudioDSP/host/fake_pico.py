#!/usr/bin/env python3
"""Pico simulada en un pty, SOLO para probar capture.py/analyze_capture.py sin hardware.
Imprime en la consola la ruta del puerto falso. Uso: python3 fake_pico.py & ; python3 capture.py record --port <ruta> ..."""
import os, pty, sys, threading, time, random, math
m, s = pty.openpty(); print(os.ttyname(s), flush=True)
cap = [False]; seq = [0]; cal = [None]
def rd():
    while True:
        for ch in os.read(m, 64).decode():
            if ch == "c": os.write(m, b"[CAL] calibrando...\r\n"); cal[0] = time.time() + 1.0
            elif ch == "k":
                cap[0] = not cap[0]; seq[0] = 0
                os.write(m, b"K_HDR,seq,pRaw,pFIR,pIIR,rawA1,rawA2,firA1,firA2,iirA1,iirA2,thrRawA1,thrRawA2,thrFirA1,thrFirA2,thrIirA1,thrIirA2\r\n" if cap[0] else b"K_OFF\r\n")
threading.Thread(target=rd, daemon=True).start()
while True:
    time.sleep(0.04)
    if cal[0] and time.time() > cal[0]: os.write(m, b"[CAL] listo. Umbrales (FIR): 0.0400 @ 1000 Hz, 0.0400 @ 1300 Hz\r\n"); cal[0] = None
    if cap[0]:
        a = 0.2 + random.gauss(0, .01); n = 0.05 + abs(random.gauss(0, .005))
        os.write(m, f"K,{seq[0]},{0.02+a*a/2:.3e},{0.003+a*a/2:.3e},{0.004+a*a/2:.3e},{a:.5f},{n:.5f},{a:.5f},{n/5:.5f},{a:.5f},{n/3:.5f},0.04,0.04,0.04,0.04,0.04,0.04\r\n".encode()); seq[0] += 1
