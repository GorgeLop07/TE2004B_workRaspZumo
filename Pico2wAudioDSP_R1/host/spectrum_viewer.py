#!/usr/bin/env python3
"""REQ-AUD-09: visor del espectro que manda la Pico (comando 'm' del firmware R1).

  python3 spectrum_viewer.py                 # busca /dev/ttyACM* y grafica en vivo
  python3 spectrum_viewer.py /dev/ttyACM0
  python3 spectrum_viewer.py --demo          # sin placa: senal sintetica (prueba el visor)
  python3 spectrum_viewer.py --demo --save out/r1_spectrum.png   # sin ventana, guarda PNG

Los tonos y Fs se leen de ../dsp/dsp_config.h. Ayuda a ver: los picos de los
campos, el piso de ruido y que no hay fuga espectral a otras frecuencias."""
import argparse, glob, os, re, sys, threading, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
cfg = open(os.path.join(HERE, "..", "src", "dsp_config.h"), encoding="utf-8").read()
FS = int(re.search(r"DSP_FS_HZ\s+(\d+)", cfg).group(1))
TONES = [float(v) for v in re.search(r"DSP_TONE_HZ_INIT\s*\{([^}]*)\}", cfg).group(1).split(",")]
NGZ = int(re.search(r"DSP_GOERTZEL_N\s+(\d+)", cfg).group(1))

state = {"spec": None, "n": 1024, "us": 0, "status": "esperando datos...", "aud": ""}

def reader(port):
    import serial
    s = serial.Serial(port, 115200, timeout=0.5)
    s.write(b"m")                                   # activa el espectro continuo
    while True:
        line = s.readline().decode(errors="ignore").strip()
        if line.startswith("SPEC,"):
            p = line.split(",")
            try:
                state["n"], state["us"] = int(p[2]), int(p[3])
                state["spec"] = np.array(p[4:], dtype=float) / 10.0
            except ValueError:
                pass
        elif line.startswith("TONO") or line.startswith("(silencio"):
            state["status"] = line
        elif line.startswith("[AUD]"):
            state["aud"] = line[6:]

def demo_spec(t):
    n = 1024
    i = np.arange(n) + int(t * FS)
    x = 0.01 * np.random.randn(n)
    f = TONES[int(t // 3) % len(TONES)] if (int(t) % 6) < 3 else None
    if f: x += 0.3 * np.sin(2 * np.pi * f * i / FS)
    x += 0.02 * np.sin(2 * np.pi * 60 * i / FS)
    w = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / n)
    X = np.fft.rfft((x - x.mean()) * w)
    return 20 * np.log10(2 * np.abs(X) / w.sum() + 1e-9), f

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--demo", action="store_true")
    ap.add_argument("--save")
    a = ap.parse_args()
    if a.save:
        import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    if not a.demo:
        port = a.port or (sorted(glob.glob("/dev/ttyACM*")) or [None])[0]
        if not port:
            sys.exit("No hay /dev/ttyACM*. Conecta la Pico (firmware Pico2wAudioDSP_R1) o usa --demo")
        threading.Thread(target=reader, args=(port,), daemon=True).start()

    fig, ax = plt.subplots(figsize=(10, 5))
    f = np.arange(513) * FS / 1024
    line, = ax.plot(f, np.full(513, -140.0), lw=1)
    for k, t in enumerate(TONES):
        ax.axvline(t, color="C3", ls="--", lw=0.8)
        ax.text(t, -8, f" campo {k+1}\n {t:.0f} Hz", color="C3", va="top", fontsize=8)
    ax.set_xlim(0, FS / 2); ax.set_ylim(-120, 0)
    ax.set_xlabel("Frecuencia [Hz]"); ax.set_ylabel("Amplitud [dBFS]"); ax.grid(alpha=0.3)
    title = ax.set_title("")
    t0 = time.time()

    def update(_):
        if a.demo:
            state["spec"], ft = demo_spec(time.time() - t0)
            state["status"] = f"(demo) tono {ft:.0f} Hz" if ft else "(demo) silencio"
            state["us"] = 0
        sp = state["spec"]
        if sp is not None and len(sp) == 513:
            line.set_ydata(sp)
            pk = int(np.argmax(sp[1:])) + 1
            title.set_text(f"Pico: {pk*FS/1024:.1f} Hz, {sp[pk]:.1f} dBFS | FFT 1024 pts, dF={FS/1024:.2f} Hz"
                           + (f", {state['us']} us en la Pico" if state["us"] else "") + f"\n{state['status']}   {state['aud'][:90]}")
        return line, title

    if a.save:
        update(0); fig.savefig(a.save, dpi=130, bbox_inches="tight"); print("guardado", a.save); return
    ani = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
    plt.show()

if __name__ == "__main__":
    main()
