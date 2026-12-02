#!/usr/bin/env python3
"""Adquisicion por serial desde la laptop para el firmware Pico2wAudioDSP.

Uso (la Pico 2 W conectada por USB, monitor serial CERRADO en otros programas):
  python3 capture.py --list                                   # puertos disponibles
  python3 capture.py bench   --port /dev/ttyACM0              # Entregable 4: tiempos en la placa
  python3 capture.py monitor --port /dev/ttyACM0 --seconds 20 # lineas [AUD]: fs, overruns, DC, pp, clip
  python3 capture.py selftest --port /dev/ttyACM0             # autoprueba AWGN dentro de la placa
  python3 capture.py record  --port /dev/ttyACM0 --label f1_snr0 --field 1 --snr 0 --seconds 30

'record' guarda un CSV por bloque de 40 ms (comando 'k' del firmware) en captures/<label>.csv y el
texto completo en captures/<label>.log. Flujo interactivo: ENTER -> recalibra con el AMBIENTE (ruido
encendido, SIN tono) -> cuando dice [CAL] listo, enciende el tono y ENTER -> graba N segundos.
Con --field 0 graba solo ruido (para falsas alarmas y potencia de ruido).
"""
import argparse, glob, os, sys, time
import serial

def open_port(path):
    return serial.Serial(path, 115200, timeout=0.2)

def lines(ser, seconds=None, until=None, echo=True, log=None):
    """Genera lineas de texto hasta que pasen `seconds`, o hasta que `until(line)` sea cierto."""
    t_end = time.time() + seconds if seconds else None
    buf = b""
    while True:
        if t_end and time.time() > t_end: return
        chunk = ser.read(4096)
        if chunk:
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                ln = raw.decode("utf-8", "replace").rstrip("\r")
                if log: log.write(ln + "\n")
                if echo and not ln.startswith("K,"): print(ln)
                yield ln
                if until and until(ln): return

def drain(ser):
    time.sleep(0.3); ser.reset_input_buffer()

def cmd_bench(ser, a):
    out = open(os.path.join(a.out, "bench_pico.txt"), "w")
    ser.write(b"b")
    for ln in lines(ser, seconds=60, until=lambda l: "Periodo de muestreo disponible" in l, log=out): pass
    out.close(); print("Guardado en", out.name)

def cmd_selftest(ser, a):
    out = open(os.path.join(a.out, "selftest_pico.txt"), "w")
    ser.write(b"t")
    n = 0
    for ln in lines(ser, seconds=600, log=out, until=lambda l: l.strip().startswith("-10 |") or l.strip().startswith("-10|")): pass
    out.close(); print("Guardado en", out.name)

def cmd_monitor(ser, a):
    out = open(os.path.join(a.out, f"monitor_{int(time.time())}.log"), "w")
    for ln in lines(ser, seconds=a.seconds, log=out): pass
    out.close(); print("Guardado en", out.name)

def cmd_record(ser, a):
    base = os.path.join(a.out, a.label)
    log = open(base + ".log", "w"); csv = open(base + ".csv", "w")
    csv.write(f"# label={a.label} field={a.field} snr_db={a.snr} seconds={a.seconds}\n")
    if not a.yes: input("1) Enciende el RUIDO de fondo (sin tono) y presiona ENTER para recalibrar... ")
    ser.write(b"c")
    for ln in lines(ser, seconds=30, until=lambda l: l.startswith("[CAL] listo"), log=log): pass
    if not a.yes: input("2) Calibrado. Enciende el TONO (campo %d) y presiona ENTER para grabar %g s... " % (a.field, a.seconds))
    drain(ser)
    ser.write(b"k")                                   # alterna la captura; confirmamos con K_HDR/K_OFF
    header = None; events = 0
    for ln in lines(ser, seconds=3, until=lambda l: l.startswith("K_HDR") or l.startswith("K_OFF"), log=log):
        if ln.startswith("K_HDR"): header = ln
        elif ln.startswith("K_OFF"): ser.write(b"k")   # estaba encendida: la reencendemos
    t_end = time.time() + a.seconds; nrows = 0
    if header is None:
        for ln in lines(ser, seconds=2, until=lambda l: l.startswith("K_HDR"), log=log):
            if ln.startswith("K_HDR"): header = ln
    if header is None: sys.exit("No llego K_HDR: se esta usando el firmware nuevo (comando 'k')?")
    csv.write(header[len("K_HDR,"):] + "\n")
    for ln in lines(ser, seconds=a.seconds, log=log):
        if ln.startswith("K,"): csv.write(ln[2:] + "\n"); nrows += 1
        elif ln.startswith("*** COMANDO"): events += 1
    ser.write(b"k"); csv.close(); log.close()
    print(f"\nListo: {nrows} bloques ({nrows * 0.04:.1f} s), {events} lineas de comando. -> {base}.csv")

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", nargs="?", choices=["bench", "selftest", "monitor", "record"])
    ap.add_argument("--port"); ap.add_argument("--list", action="store_true")
    ap.add_argument("--label", default="captura"); ap.add_argument("--field", type=int, default=1, choices=[0, 1, 2])
    ap.add_argument("--snr", type=float, default=float("nan"), help="SNR nominal que ajustaste en el montaje (informativo)")
    ap.add_argument("--seconds", type=float, default=30); ap.add_argument("--out", default="captures")
    ap.add_argument("--yes", action="store_true", help="sin pausas interactivas")
    a = ap.parse_args()
    ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if a.list or not a.action:
        print("Puertos:", ports or "(ninguno: conecta la Pico por USB)"); return
    os.makedirs(a.out, exist_ok=True)
    port = a.port or (ports[0] if ports else None)
    if not port: sys.exit("No hay puerto serial; usa --port")
    ser = open_port(port); print("Conectado a", port); drain(ser)
    {"bench": cmd_bench, "selftest": cmd_selftest, "monitor": cmd_monitor, "record": cmd_record}[a.action](ser, a)

if __name__ == "__main__":
    main()
