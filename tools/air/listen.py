"""Runs on the Pi on the robot: writes down everything the brain prints, and shows it in the replay page.
Open http://robot.local:8000 on a laptop or phone. Started by itself at power-on (setup.sh)."""
import http.server, pathlib, sys, threading, time
import serial
from cobs import cobs

HERE = pathlib.Path(__file__).resolve().parent
RUNS = HERE / "runs"


def new_file():
    """A new file every time the Pi starts, so nothing old is ever overwritten."""
    RUNS.mkdir(exist_ok=True)
    last = max([int(p.stem[5:]) for p in RUNS.glob("runs_*.csv") if p.stem[5:].isdigit()], default=0)
    path = RUNS / f"runs_{last + 1:03d}.csv"
    path.touch()
    return path


def decode(packet):
    """What the program printed, out of one packet from the brain (b"" if it's something else or damaged)."""
    try:
        data = cobs.decode(packet)
    except cobs.DecodeError:
        return b""
    return data[4:] if data[:4] in (b"sout", b"serr") else b""


def user_port():
    from pros.serial.devices.vex import find_v5_ports
    ports = find_v5_ports("user")
    return ports[0].device if ports else None


def listen(path, fixed=None):
    while True:
        try:
            port = fixed or user_port()
            if port:
                with serial.Serial(port, 115200, timeout=0.2) as s, path.open("ab", buffering=0) as out:
                    print("connected to", port, flush=True)
                    waiting = b""
                    while True:
                        *packets, waiting = (waiting + s.read(max(1, s.in_waiting))).split(b"\0")
                        waiting = waiting[-65536:]
                        for p in packets:
                            out.write(decode(p))
        except (OSError, serial.SerialException) as e:  # brain off or unplugged: look for it again
            print("lost the brain:", e, flush=True)
        time.sleep(1)


def serve(path, port=8000):
    class Page(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            what = self.path.split("?")[0]
            if what == "/": file, kind = HERE / "replay.html", "text/html; charset=utf-8"
            elif what == "/runs.csv": file, kind = path, "text/csv; charset=utf-8"
            else: return self.send_error(404)
            data = file.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *a): pass

    http.server.ThreadingHTTPServer(("", port), Page).serve_forever()


if __name__ == "__main__":
    file = new_file()
    threading.Thread(target=listen, args=(file, sys.argv[1] if len(sys.argv) > 1 else None), daemon=True).start()
    serve(file)
