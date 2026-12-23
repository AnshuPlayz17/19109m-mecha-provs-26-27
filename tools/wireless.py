"""One page for everything: get the newest code from GitHub, build it, upload it over the brain's own Bluetooth, see the runs.

    python3 tools/wireless.py        (from the project folder, in VS Code's terminal)

The brain has to be on Bluetooth: Settings > Radio Type. SET IT BACK TO VEXNET BEFORE A MATCH: field control needs it.
"""
import os, pathlib, subprocess, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
VENV = ROOT / "tools" / ".venv"
PYTHON = VENV / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
NEEDS = ["pros-cli==3.5.6", "sentry-sdk<2", "setuptools<80", "bleak"]  # pros-cli breaks with newer sentry / setuptools
# a Mac's own Python 3.9: the newest Bluetooth parts say they support it but don't
NEEDS += [f"pyobjc-{part}<12; sys_platform == 'darwin' and python_version < '3.10'"
          for part in ("core", "framework-Cocoa", "framework-CoreBluetooth", "framework-libdispatch")]


def own_python():
    """The first time: get what this needs into tools/.venv, then run from there."""
    ready = VENV / "ready"
    if not ready.exists() or ready.read_text() != "\n".join(NEEDS):
        print("First time: getting the tools (needs internet, a minute or two)...")
        subprocess.check_call([sys.executable, "-m", "venv", str(VENV)])
        subprocess.check_call([str(PYTHON), "-m", "pip", "install", "-q", "--disable-pip-version-check", *NEEDS])
        ready.write_text("\n".join(NEEDS))
    sys.exit(subprocess.call([str(PYTHON), __file__, *sys.argv[1:]]))


if __name__ == "__main__" and pathlib.Path(sys.prefix).resolve() != VENV.resolve() and "--here" not in sys.argv:
    try:
        own_python()
    except KeyboardInterrupt:
        sys.exit()

import asyncio, http.server, json, queue, re, threading, time, webbrowser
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
PORT = 19109                                        # the page: http://localhost:19109 (always the same, to bookmark)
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

    def connect(self, ask):
        self.close()
        found = self.do(BleakScanner.discover(timeout=5, service_uuids=[SERVICE]))
        if not found:
            return False
        brain = found[0]
        if len(found) > 1:
            names = ", ".join(f"{i + 1} = {d.name or d.address}" for i, d in enumerate(found))
            pick = ask(f"More than one brain is near. Type the number of yours: {names}").strip()
            if not pick.isdigit() or not 1 <= int(pick) <= len(found): return False
            brain = found[int(pick) - 1]
        self.client = BleakClient(brain)
        self.do(self.client.connect())
        if not self.paired() and not (self.pin and self.enter(self.pin)):
            self.do(self.client.write_gatt_char(PAIRING, b"\xff" * 4, response=False))  # the brain shows a code
            code = ask("Type the 4 numbers on the brain's screen").strip()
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
        self.progress = lambda part: None

    def ft_initialize(self, *args, **kwargs):
        self.unanswered = 0
        answer = super().ft_initialize(*args, **kwargs)
        self.sent, self.size = 0, max(kwargs.get("length", 1), 1)
        answer["max_packet_size"] = 2 * min(PIECE, answer["max_packet_size"] // 2 // 4 * 4)  # the PROS code halves it
        return answer

    def ft_write(self, addr, payload):
        data = addr.to_bytes(4, "little") + bytes(payload) + bytes(-len(payload) % 4)
        packet = bytes([*self._form_simple_packet(0x56), *self._form_extended_payload(0x13, data)])
        self.port.write(packet)
        self.unanswered += 1
        self.sent += len(payload)
        self.progress(min(1, self.sent / self.size))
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


def build_number(text):
    found = re.search(r"BUILD\s*=\s*(\d+)", text)
    return int(found[1]) if found else None


def git(*args):
    """Runs git; never stops to ask for a password."""
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, timeout=60, stdin=subprocess.DEVNULL,
                          env={**os.environ, "GIT_TERMINAL_PROMPT": "0"})


class Robot:
    """Does the jobs the page asks for, one at a time."""

    def __init__(self):
        self.printed = Printed(ROOT / "runs")
        self.port = Bluetooth(self.printed.add)
        self.jobs, self.answers = queue.Queue(maxsize=1), queue.Queue()
        self.busy, self.say, self.bad, self.question, self.part = False, "", False, "", None
        self.uploaded = self.newest = None
        self.log = ""

    def tell(self, text, bad=False, log=""):
        print(text, flush=True)
        self.say, self.bad, self.log = text, bad, log[-3000:]

    def status(self):
        here = build_number((ROOT / "include" / "ui.hpp").read_text(encoding="utf-8"))
        return dict(connected=self.port.connected, busy=self.busy, say=self.say, bad=self.bad, log=self.log, question=self.question,
                    part=self.part, here=here, newest=self.newest, uploaded=self.uploaded)

    def ask(self, text):
        while not self.answers.empty(): self.answers.get()
        self.question = text
        try: return self.answers.get(timeout=120)
        except queue.Empty: raise ConnectionError("no answer was typed")
        finally: self.question = ""

    def start(self, job):
        """False if it's still doing something else."""
        if self.busy: return False
        try: self.jobs.put_nowait(job)
        except queue.Full: return False
        return True

    def work(self):
        while True:
            job = self.jobs.get()
            self.busy = True
            try: getattr(self, job)()
            except Exception as e: self.tell(f"That didn't work: {str(e) or type(e).__name__}", bad=True)
            self.busy, self.part = False, None

    def look_for_new_code(self):
        while True:
            try:
                if not self.busy and git("fetch", "--quiet").returncode == 0:
                    self.newest = build_number(git("show", "@{u}:include/ui.hpp").stdout)
            except Exception: pass  # no internet: try again later
            time.sleep(20)

    # the jobs
    def connect(self):
        self.tell("Looking for the robot...")
        try:
            if self.port.connect(self.ask): return self.tell("Connected.")
        except Exception as e:
            self.port.close()
            return self.tell(f"Couldn't connect: {str(e) or type(e).__name__}", bad=True)
        self.port.close()
        self.tell("No robot found. Is the brain on, near, and Settings > Radio Type on Bluetooth?", bad=True)

    def get_and_build(self):
        self.tell("Getting the newest code...")
        tool = pathlib.Path(__file__).read_bytes()
        pulled = git("pull", "--ff-only")
        if pulled.returncode != 0:
            self.tell("Couldn't get the newest code, so nothing was uploaded.", bad=True, log=pulled.stderr or pulled.stdout)
            return False
        if pathlib.Path(__file__).read_bytes() != tool:
            self.tell("This tool was updated too. Close it (Ctrl+C in the terminal), start it again, then press the button again.", bad=True)
            return False
        return self.build()

    def build(self):
        self.tell("Building...")
        try: made = subprocess.run(["pros", "make"], cwd=ROOT, capture_output=True, text=True, stdin=subprocess.DEVNULL)
        except FileNotFoundError: raise RuntimeError("the `pros` command wasn't found. Start this from VS Code's PROS terminal")
        if made.returncode != 0: self.tell("The build didn't work, so nothing was uploaded.", bad=True, log=made.stdout + made.stderr)
        return made.returncode == 0

    def fix(self, text):
        """Writes one fix ("Fix a miss" on the page) into include/nudges.hpp. A second fix for the same step is added to the first."""
        run, step, *much = text.split(",")
        step, much = int(step), [float(q) for q in much]
        if not re.fullmatch(r"[A-Z0-9]{2,4}", run) or not 2 <= step <= 64 or len(much) != 3 or not all(abs(m) <= 10 for m in much):  # also stops nan
            raise ValueError("that fix doesn't look right")
        file = ROOT / "include" / "nudges.hpp"
        code = file.read_text(encoding="utf-8")
        old = re.search(rf'\n\t(?:mlib::)?(?:Nudge )?\{{"{run}", {step}, ([^}}]*)\}},[^\n]*', code)
        if old: much = [a + float(b.strip().rstrip("f")) for a, b in zip(much, old[1].split(","))]; code = code.replace(old[0], "")
        much = [round(max(-m, min(m, q)), 2) for q, m in zip(much, (3, 3, 10))]
        line = f'\n\tmlib::Nudge {{"{run}", {step}, ' + ", ".join(f"{q:.2f}f" for q in much) + "},"
        if any(much): code = code.replace("\n};", line + "\n};")
        file.write_text(code, encoding="utf-8")
        self.tell(f"Saved for {run} step {step}: {much[0]:+.2f} in deeper, {much[1]:+.2f} in right, {much[2]:+.1f} degrees. Press Upload my fixes when you're ready.")

    def fixes(self):
        """Builds what's on the laptop, with the fixes, and uploads it. Doesn't need the internet."""
        if self.build(): self.upload()

    def update(self):
        if self.get_and_build(): self.upload()

    def cable(self):
        """The backup: the normal PROS upload, through the controller or a cable to the brain."""
        if not self.get_and_build(): return
        self.tell("Uploading over the cable...")
        sent = subprocess.run(["pros", "upload"], cwd=ROOT, capture_output=True, text=True, stdin=subprocess.DEVNULL)
        if sent.returncode != 0:
            return self.tell("The cable upload didn't work. Is the controller or the brain plugged in?", bad=True, log=sent.stdout + sent.stderr)
        self.done("over the cable")

    def done(self, how):
        self.uploaded = self.status()["here"]
        self.tell(f"Build {self.uploaded} is on the robot ({how}).")

    def upload(self):
        project = Project(str(ROOT))
        options = dict(project.upload_options)
        began = time.time()
        for attempt in (1, 2):
            self.tell("Uploading..." if attempt == 1 else "That failed. Trying once more...")
            brain = Brain(self.port)
            brain.progress = lambda part: setattr(self, "part", part)
            try:
                brain.upload_project(project, slot=int(options.get("slot", 1)) - 1, remote_name=project.name, icon="USER902x.bmp",
                                     ide="PROS", ide_version=project.kernel, description=options.get("description", "Made with PROS"),
                                     compress_bin=True, run_after=V5Device.FTCompleteOptions.RUN_SCREEN)
                return self.done(f"{time.time() - began:.0f} s over Bluetooth")
            except Exception as e:
                problem = str(e) or type(e).__name__
                time.sleep(1)  # let answers that are still on their way come in, then drop them
                self.port.read()
                if not self.port.connected: break
        self.tell("The upload failed. Try again, or use the cable. The robot may not have a working program now.", bad=True, log=problem)


def serve(robot):
    """The page, only for this computer."""
    class Page(http.server.BaseHTTPRequestHandler):
        def send(self, data, kind="application/json", code=200):
            self.send_response(code)
            for k, v in (("Content-Type", kind + "; charset=utf-8"), ("Content-Length", len(data)), ("Cache-Control", "no-store")):
                self.send_header(k, str(v))
            self.end_headers()
            self.wfile.write(data)

        def ours(self):  # other websites must not be able to press the buttons
            return self.headers.get("Host") in (f"localhost:{PORT}", f"127.0.0.1:{PORT}")

        def do_GET(self):
            if not self.ours(): return self.send_error(403)
            if self.path == "/": self.send((ROOT / "tools" / "replay.html").read_bytes(), "text/html")
            elif self.path in ("/fonts/outfit.woff2", "/fonts/figtree.woff2"): self.send((ROOT / "tools" / self.path[1:]).read_bytes(), "font/woff2")
            elif self.path == "/runs.csv": self.send(robot.printed.path.read_bytes(), "text/csv")
            elif self.path == "/status": self.send(json.dumps(robot.status()).encode())
            else: self.send_error(404)

        def do_POST(self):
            if not self.ours() or self.headers.get("X-Robot") != "1": return self.send_error(403)
            text = self.rfile.read(min(int(self.headers.get("Content-Length") or 0), 100)).decode("utf-8", "replace")
            if self.path == "/answer": robot.answers.put(text)
            elif self.path == "/fix":
                if robot.busy: return self.send(b"{}", code=409)
                try: robot.fix(text)
                except (ValueError, OSError) as e: robot.tell(f"Not saved: {e}", bad=True)
            elif self.path in ("/connect", "/update", "/cable", "/fixes"):
                if not robot.start(self.path[1:]): return self.send(b"{}", code=409)
            else: return self.send_error(404)
            self.send(b"{}")

        def log_message(self, *a): pass

    server = http.server.ThreadingHTTPServer(("127.0.0.1", PORT), Page)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return f"http://localhost:{PORT}/"


def main():
    robot = Robot()
    try: address = serve(robot)
    except OSError:
        webbrowser.open(f"http://localhost:{PORT}/")
        return print("It's already running in another window, so I just opened the page.")
    for job in (robot.work, robot.look_for_new_code): threading.Thread(target=job, daemon=True).start()
    print("Everything is on this page, bookmark it:", address, "\nLeave this window open. Ctrl+C stops it.")
    webbrowser.open(address)
    try:
        while True: time.sleep(1)
    except KeyboardInterrupt:
        pass
    robot.port.close()
    print("\nBEFORE A MATCH: set the brain back to VEXnet (Settings > Radio Type).")


if __name__ == "__main__":
    main()
