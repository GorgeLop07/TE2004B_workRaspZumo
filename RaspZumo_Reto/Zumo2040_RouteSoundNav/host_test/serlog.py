"""Timestamped serial logger for the Zumo: follows the board across resets/re-enumeration
(ttyACM numbers change). Lines written to sys.argv[1] for sys.argv[2] seconds.
Anything written to <log>.tx is sent to the board (then the file is removed).
The port is put in raw mode: with echo on, the board's own output would come back as key presses."""
import os, sys, time, glob, tty
log, dur = sys.argv[1], float(sys.argv[2])
out = open(log, "w", buffering=1); t0 = time.time()
fd, port, buf = None, None, b""
def stamp(msg): out.write(f"{time.time() - t0:8.3f} {msg}\n")
while time.time() - t0 < dur:
    if fd is None:
        ports = sorted(glob.glob("/dev/ttyACM*"))
        if not ports: time.sleep(0.05); continue
        try:
            port = ports[-1]
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            tty.setraw(fd)
            stamp(f"## opened {port}")
        except OSError: fd = None; time.sleep(0.1); continue
    if os.path.exists(log + ".tx"):
        data = open(log + ".tx", "rb").read(); os.remove(log + ".tx")
        try: os.write(fd, data); stamp(f"## sent {data!r}")
        except OSError as e: stamp(f"## send failed {e}")
    try:
        d = os.read(fd, 4096)
    except BlockingIOError:
        time.sleep(0.003); continue
    except OSError:
        d = b""
    if not d:                                   # EOF: the board went away
        stamp(f"## lost {port}"); os.close(fd); fd = None; time.sleep(0.2); continue
    buf += d
    while b"\n" in buf:
        line, buf = buf.split(b"\n", 1)
        stamp(line.decode(errors="replace").rstrip())
