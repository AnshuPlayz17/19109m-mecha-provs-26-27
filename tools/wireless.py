"""Upload code and collect runs over the brain's own Bluetooth. No cables, nothing extra on the robot.

    python3 tools/wireless.py        (from the project folder, in VS Code's terminal)

The brain has to be on Bluetooth: Settings > Radio Type. SET IT BACK TO VEXNET BEFORE A MATCH: field control needs it.
"""
import os, pathlib, subprocess, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
VENV = ROOT / "tools" / ".venv"
PYTHON = VENV / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
NEEDS = ["pros-cli==3.5.6", "sentry-sdk<2", "setuptools<80", "bleak"]  # pros-cli breaks with newer sentry / setuptools


def own_python():
    """The first time: get what this needs into tools/.venv, then run from there."""
    ready = VENV / "ready"
    if not ready.exists():
        print("First time: getting the tools (needs internet, a minute or two)...")
        subprocess.check_call([sys.executable, "-m", "venv", str(VENV)])
        subprocess.check_call([str(PYTHON), "-m", "pip", "install", "-q", "--disable-pip-version-check", *NEEDS])
        ready.touch()
    sys.exit(subprocess.call([str(PYTHON), __file__, *sys.argv[1:]]))


if __name__ == "__main__" and pathlib.Path(sys.prefix).resolve() != VENV.resolve() and "--here" not in sys.argv:
    try:
        own_python()
    except KeyboardInterrupt:
        sys.exit()

import asyncio, http.server, threading, time, webbrowser
from bleak import BleakClient, BleakScanner
from cobs import cobs
from pros.conductor import Project
from pros.serial.devices.vex import V5Device
from pros.serial.devices.vex.message import Message
from pros.serial.ports import BasePort


def uuid(end):
    return "08590f7e-db05-467e-8757-72f6faeb" + end


# the brain's Bluetooth service, as in the open-source vex-v5-serial library
SERVICE, PAIRING = uuid("13d5"), uuid("13e5")
SYSTEM_IN, SYSTEM_OUT = uuid("1306"), uuid("13f5")  # answers from the brain / commands to it
PROGRAM_IN = uuid("1316")                           # what our program prints
NOT_PAIRED = b"\xde\xad\xfa\xce"
PIECE = 228                                         # bytes of a file per message (a message fits 244)
IN_FLIGHT = 8                                       # messages sent before the first answer has to be back


class Bluetooth(BasePort):
    """The connection to the brain, looking like a cable to the PROS code."""

    def __init__(self, on_print):
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True).start()
        self.on_print, self.client, self.pin = on_print, None, None
        self.buffer, self.news = bytearray(), threading.Condition()

    def do(self, job, timeout=30):
        future = asyncio.run_coroutine_threadsafe(job, self.loop)
        try:
            return future.result(timeout)
        except BaseException:
            future.cancel()
            raise

    @property
    def connected(self):
        return self.client is not None and self.client.is_connected

    def connect(self, ask_pin):
        self.close()
        found = self.do(BleakScanner.discover(timeout=5, service_uuids=[SERVICE]))
        if not found:
            return False
        brain = found[0]
        if len(found) > 1:
            for i, d in enumerate(found): print(f"  {i + 1}: {d.name or d.address}")
            pick = input("More than one brain is near. Which one is yours? ").strip()
            if not pick.isdigit() or not 1 <= int(pick) <= len(found): return False
            brain = found[int(pick) - 1]
        self.client = BleakClient(brain)
        self.do(self.client.connect())
        if not self.paired() and not (self.pin and self.enter(self.pin)):
            self.do(self.client.write_gatt_char(PAIRING, b"\xff" * 4, response=False))  # the brain shows a code
            code = ask_pin().strip()
            if len(code) != 4 or not code.isdigit() or not self.enter(bytes(int(c) for c in code)):
                self.close()
                raise ConnectionError("that code didn't work")
        self.do(self.client.start_notify(SYSTEM_IN, self.answer))
        self.do(self.client.start_notify(PROGRAM_IN, lambda _, data: self.on_print(bytes(data))))
        return True

    def paired(self):
        return bytes(self.do(self.client.read_gatt_char(PAIRING)))[:4] != NOT_PAIRED

    def enter(self, pin):
        self.do(self.client.write_gatt_char(PAIRING, pin, response=False))
        ok = bytes(self.do(self.client.read_gatt_char(PAIRING)))[:4] == pin
        self.pin = pin if ok else None  # only remembered until this program ends
        return ok

    def close(self):
        if self.client:
            try: self.do(self.client.disconnect(), 5)
            except Exception: pass
        self.client = None

    def answer(self, _, data):
        with self.news:
            self.buffer.extend(data)
            self.news.notify_all()

    # what the PROS code uses
    def read(self, n_bytes=0):
        with self.news:
            if n_bytes > 0: self.news.wait_for(lambda: len(self.buffer) >= n_bytes, 1)
            n = n_bytes if n_bytes > 0 else len(self.buffer)
            data = bytes(self.buffer[:n])
            del self.buffer[:n]
            return data

    def write(self, data):
        if not self.connected: raise ConnectionError("the robot disconnected")
        self.do(self.client.write_gatt_char(SYSTEM_OUT, bytes(data), response=False), 10)

    def __str__(self): return "Bluetooth"


class Brain(V5Device):
    """The PROS upload, with small messages. It doesn't wait for every answer, but it checks every one."""

    def __init__(self, port):
        super().__init__(port)
        self.default_timeout = 2.0
        self.unanswered = 0

    def ft_initialize(self, *args, **kwargs):
        self.unanswered = 0
        answer = super().ft_initialize(*args, **kwargs)
        answer["max_packet_size"] = 2 * min(PIECE, answer["max_packet_size"] // 2 // 4 * 4)  # the PROS code halves it
        return answer

    def ft_write(self, addr, payload):
        data = addr.to_bytes(4, "little") + bytes(payload) + bytes(-len(payload) % 4)
        packet = bytes([*self._form_simple_packet(0x56), *self._form_extended_payload(0x13, data)])
        self.port.write(packet)
        self.unanswered += 1
        if self.unanswered >= IN_FLIGHT: self.check_answer()

    def check_answer(self):
        rx = self._rx_packet(timeout=5)
        answer = Message(rx["raw"], b"")
        answer["payload"], answer["command"] = Message(rx["raw"], b"", internal_rx=rx["payload"]), rx["command"]
        self._rx_ext_packet(answer, 0x13, 0)
        self.unanswered -= 1

    def ft_complete(self, *args, **kwargs):
        while self.unanswered: self.check_answer()
        kwargs["timeout"] = max(kwargs.get("timeout", 0), 5.0)
        return super().ft_complete(*args, **kwargs)


class Printed:
    """Turns what the brain sends into text, and keeps it in runs/."""

    def __init__(self, folder):
        folder.mkdir(exist_ok=True)
        self.path = folder / time.strftime("runs_%Y-%m-%d_%H-%M-%S.csv")
        self.path.touch()
        self.waiting = b""

    def add(self, data):
        *packets, self.waiting = (self.waiting + data).split(b"\0")
        self.waiting = self.waiting[-65536:]
        for p in packets:
            try: text = cobs.decode(p)
            except cobs.DecodeError: continue
            if text[:4] in (b"sout", b"serr"):
                with self.path.open("ab") as f: f.write(text[4:])


def page(printed):
    """The replay page with the runs coming in, only on this computer."""
    class Page(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            files = {"/": (ROOT / "tools" / "replay.html", "text/html"), "/runs.csv": (printed.path, "text/csv")}
            if self.path not in files: return self.send_error(404)
            file, kind = files[self.path]
            data = file.read_bytes()
            self.send_response(200)
            for k, v in (("Content-Type", kind + "; charset=utf-8"), ("Content-Length", len(data)), ("Cache-Control", "no-store")):
                self.send_header(k, str(v))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *a): pass

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Page)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return f"http://127.0.0.1:{server.server_port}/"


def upload(port):
    if subprocess.call(["pros", "make"], cwd=ROOT) != 0:
        return print("The build didn't work, so nothing was uploaded.")
    project = Project(str(ROOT))
    options = dict(project.upload_options)
    began = time.time()
    for attempt in (1, 2):
        try:
            Brain(port).upload_project(project, slot=int(options.get("slot", 1)) - 1, remote_name=project.name, icon="USER902x.bmp",
                                       ide="PROS", ide_version=project.kernel, description=options.get("description", "Made with PROS"),
                                       compress_bin=True, run_after=V5Device.FTCompleteOptions.RUN_SCREEN)
            return print(f"Uploaded in {time.time() - began:.0f} s.")
        except Exception as e:
            print("The upload failed:", str(e) or type(e).__name__)
            time.sleep(1)                 # let answers that are still on their way come in, then drop them
            port.read()
            if attempt == 1 and port.connected: print("Trying once more...")
            else: return


def connect(port):
    print("Looking for the robot...")
    try:
        if port.connect(lambda: input("Type the 4 numbers on the brain's screen: ")): return print("Connected.")
        print("No robot found. Is the brain on, near, and Settings > Radio Type on Bluetooth?")
    except Exception as e:
        print("Couldn't connect:", str(e) or type(e).__name__)
    port.close()


def main():
    printed = Printed(ROOT / "runs")
    port = Bluetooth(printed.add)
    address = page(printed)
    print("Runs:", address, "\nSaved in:", printed.path)
    webbrowser.open(address)
    connect(port)
    try:
        while True:
            key = input("\nEnter = build and upload, q = quit: " if port.connected else "\nEnter = connect again, q = quit: ")
            if key.strip().lower() == "q": break
            if port.connected: upload(port)
            else: connect(port)
    except (KeyboardInterrupt, EOFError):
        pass
    port.close()
    print("\nBefore a match: set the brain back to VEXnet (Settings > Radio Type).")


if __name__ == "__main__":
    main()
