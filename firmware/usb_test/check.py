"""Checks a bare XIAO ESP32-S3 that runs usb_test.ino: memory, a 500 Hz log over USB, and Wi-Fi.

Run from the repo root, with a name for the module:  python firmware/usb_test/check.py 1
Prints a table and saves it in out/. Windows only, because it uses netsh.
The Wi-Fi part moves this PC to the board's own network for about 30 s and then back. --no-wifi leaves it out.
"""
import argparse
import ctypes
import re
import select
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import serial
from serial.tools import list_ports

OUT = Path(__file__).parents[2] / "out"
USB_VENDOR = 0x303A  # Espressif. The USB port that is built into the chip
PATTERN = np.array([1, 3, 7, 1009, 4001, 30011])  # same list in usb_test.ino
LOG_LINES, LOG_HZ = 5000, 500
ECHOES = 200
PACKETS, PACKET_HZ, PACKET_BYTES = 500, 50, 100

# Fixed before the first run. ESTIMATE where the reason is only a judgement
MEMORY_MB = 8  # flash and PSRAM each, Seeed's page for this module
RATE_ERROR = 0.001  # the filters assume the time step is right
WORST_STEP_MS = 2.5  # ESTIMATE, half a millisecond late. In simulation the PID survives 16 ms of delay
USB_MS = 5.0  # ESTIMATE, median there and back
WIFI_LOST = 0.01  # ESTIMATE. Only targets and logs use Wi-Fi, the control loop stays on the drone
WIFI_MS = 20.0  # ESTIMATE, 95 % of the packets there and back
SIGNAL_DBM = -60  # ESTIMATE for a metre or so. Finds a loose antenna


def numbers(counter: int) -> list[int]:
    """The six numbers the board sends with this counter."""
    return [int(x) for x in (counter * PATTERN) % 65536 - 32768]


def read_log(lines: list[tuple[float, str]], count: int) -> dict:
    """Judges a log of `count` lines. Each entry is (arrival on the PC's clock in s, text)."""
    good, damaged = {}, 0
    for arrival, text in lines:
        try:
            counter, board_us, *values = [int(x) for x in text.removeprefix("D,").split(",")]
            ok = text.startswith("D,") and 0 <= counter < count and values == numbers(counter)
        except ValueError:
            ok = False
        if ok:
            good[counter] = arrival, board_us
        else:
            damaged += 1
    result = {"lost": count - len(good), "damaged": damaged, "rate_hz": 0.0, "worst_ms": float("inf")}
    if len(good) > 1:
        k = np.array(sorted(good))
        arrival, board_us = np.array([good[i] for i in k]).T
        # A line through all arrivals, because a single one can be late by a few ms
        result["rate_hz"] = 1 / np.polyfit(k, arrival - arrival[0], 1)[0]
        # Only between neighbours: a lost line is not a late step. The board's clock starts again at 2^32 us
        steps = np.diff(board_us)[np.diff(k) == 1] % 2**32
        result["worst_ms"] = steps.max() / 1000 if len(steps) else float("inf")
    return result


def judge(result: dict) -> list[tuple[str, str, str, bool]]:
    """Rows of (check, measured, limit, passed). Checks that did not run are left out."""
    rows = []

    def row(key, name, show, limit, passed):
        if key in result:
            rows.append((name, show(result[key]), limit, bool(passed(result[key]))))

    for key, name in (("flash", "Flash"), ("psram", "PSRAM")):
        row(key, name, lambda v: f"{v / 2**20:g} MB", f"{MEMORY_MB} MB", lambda v: v == MEMORY_MB * 2**20)
    row("lost", "Log lines lost", lambda v: f"{v} of {LOG_LINES}", "0", lambda v: v == 0)
    row("damaged", "Log lines damaged", str, "0", lambda v: v == 0)
    row("rate_hz", "Log rate, PC's clock", lambda v: f"{v:.3f} Hz", f"{LOG_HZ} Hz +- {RATE_ERROR:.1%}", lambda v: abs(v / LOG_HZ - 1) <= RATE_ERROR)
    row("worst_ms", "Longest 2 ms step, Wi-Fi off", lambda v: f"{v:.3f} ms", f"< {WORST_STEP_MS} ms", lambda v: v < WORST_STEP_MS)
    row("usb_ms", "USB there and back, median", lambda v: f"{np.median(v):.2f} ms", f"< {USB_MS:g} ms", lambda v: np.median(v) < USB_MS)
    row("wifi", "Wi-Fi", str, "connects", lambda v: v == "connects")
    row("signal_dbm", "Wi-Fi signal at the board", lambda v: f"{v} dBm", f"> {SIGNAL_DBM} dBm", lambda v: SIGNAL_DBM < v < 0)
    row("wifi_lost", "Wi-Fi packets lost", lambda v: f"{v:.1%} of {PACKETS}", f"<= {WIFI_LOST:.0%}", lambda v: v <= WIFI_LOST)
    row("wifi_ms", "Wi-Fi there and back, 95 %", lambda v: f"{np.percentile(v, 95):.1f} ms" if len(v) else "none", f"< {WIFI_MS:g} ms",
        lambda v: len(v) > 0 and np.percentile(v, 95) < WIFI_MS)
    row("wifi_worst_ms", "Longest 2 ms step, Wi-Fi on", lambda v: f"{v:.3f} ms", f"< {WORST_STEP_MS} ms", lambda v: v < WORST_STEP_MS)
    return rows


def table(rows: list[tuple[str, str, str, bool]]) -> str:
    lines = [f"{'Check':<32}{'Measured':>16}{'Limit':>18}"]
    return "\n".join(lines + [f"{name:<32}{value:>16}{limit:>18}  {'pass' if ok else 'FAIL'}" for name, value, limit, ok in rows])


# --- USB

class Board:
    def __init__(self, port: str):
        self.serial = serial.Serial()
        self.serial.port, self.serial.timeout = port, 0.05
        self.serial.dtr = self.serial.rts = False  # these two lines can restart the chip
        self.serial.open()
        self.rest = b""

    def lines(self, until: str, timeout: float) -> list[tuple[float, str]]:
        """Everything up to the line that starts with `until`, that one included."""
        found, end = [], time.perf_counter() + timeout
        while time.perf_counter() < end:
            data = self.serial.read(self.serial.in_waiting or 1)
            now = time.perf_counter()
            *whole, self.rest = (self.rest + data).split(b"\n")
            for raw in whole:
                found.append((now, raw.decode("ascii", "replace").strip()))
                if found[-1][1].startswith(until):
                    return found
        raise TimeoutError(f"no '{until}' from the board within {timeout:g} s")

    def ask(self, command: str, until: str | None = None, timeout: float = 2) -> str:
        self.serial.write(command.encode() + b"\n")
        return self.lines(until or command, timeout)[-1][1]


def fields(line: str) -> dict:
    return dict(word.split("=", 1) for word in line.split() if "=" in word)


def find_port() -> str:
    ports = [p.device for p in list_ports.comports() if p.vid == USB_VENDOR]
    if len(ports) != 1:
        sys.exit(f"Found {len(ports)} ESP32 ports, need exactly 1. None: try another USB cable, or hold BOOT while plugging in, then flash again.")
    return ports[0]


def check_usb(board: Board) -> dict:
    for _ in range(5):  # the board may just have started
        try:
            info = board.ask("info", timeout=1)
            break
        except TimeoutError:
            continue
    else:
        sys.exit("The port is there, but the program does not answer. Flash usb_test.ino first.")
    print(info)
    info = fields(info)
    result = {"flash": int(info["flash"]), "psram": int(info["psram"])}

    board.serial.write(f"log {LOG_LINES}\n".encode())
    *log, end = board.lines("log end", LOG_LINES / LOG_HZ + 5)
    print(end[1])
    result |= read_log(log, LOG_LINES)

    result["usb_ms"] = []
    for i in range(ECHOES):
        start = time.perf_counter()
        board.ask(f"echo {i:08d}")
        result["usb_ms"].append((time.perf_counter() - start) * 1000)
    return result


# --- Wi-Fi

PROFILE = """<?xml version="1.0"?>
<WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">
<name>{ssid}</name><SSIDConfig><SSID><name>{ssid}</name></SSID></SSIDConfig>
<connectionType>ESS</connectionType><connectionMode>manual</connectionMode>
<MSM><security>
<authEncryption><authentication>WPA2PSK</authentication><encryption>AES</encryption><useOneX>false</useOneX></authEncryption>
<sharedKey><keyType>passPhrase</keyType><protected>false</protected><keyMaterial>{password}</keyMaterial></sharedKey>
</security></MSM></WLANProfile>"""


def netsh(*words: str) -> str:
    return subprocess.run(["netsh", "wlan", *words], capture_output=True, text=True, errors="replace", timeout=15).stdout


def current_network() -> str | None:
    """Name of the saved network this PC is on, or None."""
    text = netsh("show", "interfaces")
    found = re.search(r"^\s*Profile\s*:\s*(.+?)\s*$", text, re.M)
    return found[1] if found and re.search(r"^\s*State\s*:\s*connected\s*$", text, re.M) else None


def scan():
    """Makes Windows look for new networks now. netsh cannot do that."""
    wlan, handle, version, interfaces = ctypes.windll.wlanapi, ctypes.c_void_p(), ctypes.c_ulong(), ctypes.c_void_p()
    if wlan.WlanOpenHandle(2, None, ctypes.byref(version), ctypes.byref(handle)):
        return
    if not wlan.WlanEnumInterfaces(handle, None, ctypes.byref(interfaces)):
        # Two 32 bit numbers, then one entry of 532 bytes per adapter that starts with its 16 byte id
        for i in range(ctypes.c_ulong.from_address(interfaces.value).value):
            wlan.WlanScan(handle, ctypes.c_void_p(interfaces.value + 8 + 532 * i), None, None, None)
        wlan.WlanFreeMemory(interfaces)
    wlan.WlanCloseHandle(handle, None)


def join(ssid: str, timeout: float) -> bool:
    end = time.perf_counter() + timeout
    while time.perf_counter() < end:
        netsh("connect", f"name={ssid}")
        for _ in range(8):
            time.sleep(0.5)
            if current_network() == ssid:
                return True
    return False


def send_packets(address: tuple[str, int]) -> list[float]:
    """Sends numbered packets at a fixed rate. Returns the time there and back in ms of each one that came back."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setblocking(False)

        def listen(until: float, seen: dict):
            while (left := until - time.perf_counter()) > 0:
                if not select.select([sock], [], [], left)[0]:
                    continue
                try:
                    data = sock.recv(2048)
                except ConnectionResetError:  # Windows reports that an earlier packet found nobody
                    continue
                seen.setdefault(int(data[:8]), time.perf_counter())

        # The network is up before the address is: wait for the first answer
        end, hello = time.perf_counter() + 10, {}
        while not hello and time.perf_counter() < end:
            try:
                sock.sendto(b"%08d" % 99999999, address)
            except OSError:
                pass
            time.sleep(0.01)
            listen(time.perf_counter() + 0.25, hello)
        if not hello:
            return []

        sent, back, start = {}, {}, time.perf_counter()
        for i in range(PACKETS):
            listen(start + i / PACKET_HZ, back)
            sent[i] = time.perf_counter()
            sock.sendto((b"%08d" % i).ljust(PACKET_BYTES, b"."), address)
        listen(time.perf_counter() + 1, back)
        return [(back[i] - sent[i]) * 1000 for i in sent if i in back]


def check_wifi(board: Board) -> dict:
    home = current_network()
    network = fields(board.ask("wifi on", "wifi ", timeout=10))
    if "password" not in network:
        return {"wifi": "no network"}
    ssid = network["ssid"]
    try:
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "profile.xml"
            file.write_text(PROFILE.format(**network), "utf-8")
            netsh("add", "profile", f"filename={file}", "user=current")
        scan()
        time.sleep(4)  # Windows allows a scan 4 s. Still online until here
        print("Leaving your Wi-Fi for about 30 s")
        if not join(ssid, 15):
            return {"wifi": "not found"}
        board.ask("status")  # forget the steps from before
        trips = send_packets((network["ip"], int(network["port"])))
        status = fields(board.ask("status"))
        return {"wifi": "connects", "signal_dbm": int(status["signal"]), "wifi_lost": 1 - len(trips) / PACKETS, "wifi_ms": trips,
                "wifi_worst_ms": int(status["worst_us"]) / 1000}
    finally:
        # Whatever happened above, this PC goes back and forgets the board's network
        netsh("delete", "profile", f"name={ssid}")
        if home:
            back = join(home, 40)
            print("Back on your Wi-Fi" if back else "NOT back on your Wi-Fi. Pick it by hand in the Windows network list")
        board.ask("wifi off")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("module", help="a name for this module, such as 1 or 2")
    parser.add_argument("--no-wifi", action="store_true")
    args = parser.parse_args()
    board = Board(find_port())
    result = check_usb(board)
    if not args.no_wifi:
        result |= check_wifi(board)
    rows = judge(result)
    text = f"Module {args.module}\n{table(rows)}"
    print(text)
    OUT.mkdir(exist_ok=True)
    (OUT / f"usb_test_{args.module}.txt").write_text(text + "\n", "utf-8")
    sys.exit(not all(ok for *_, ok in rows))


if __name__ == "__main__":
    main()
