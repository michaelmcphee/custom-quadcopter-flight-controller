"""Feeds firmware/usb_test/check.py with made-up logs and results. It has to find every fault. Needs no ESP32."""
import re
import sys
from pathlib import Path

import numpy as np
import pytest

FOLDER = Path(__file__).parents[1] / "firmware" / "usb_test"
sys.path.append(str(FOLDER))
import check  # noqa: E402

N = check.LOG_LINES


def make_log(late_us=0, clock=1.0, start_us=1_000_000):
    """A clean log. `late_us` delays line 3000, `clock` is how fast the board's clock runs against the PC's."""
    rng = np.random.default_rng(0)
    lines = []
    for k in range(N):
        us = (start_us + 2000 * k + (late_us if k == 3000 else 0)) % 2**32
        arrival = 50 + 0.002 * k / clock + rng.uniform(0, 0.005)  # USB and Windows add a few ms, never the same
        lines.append((arrival, ",".join(map(str, ["D", k, us, *check.numbers(k)]))))
    return lines


def good_result(**changes):
    result = {"flash": 8 * 2**20, "psram": 8 * 2**20, **check.read_log(make_log(), N), "usb_ms": [1.0] * 200, "wifi": "connects",
              "signal_dbm": -40, "wifi_lost": 0.0, "wifi_ms": [4.0] * 500, "wifi_worst_ms": 2.1}
    return result | changes


def failed(result):
    return [name for name, _, _, ok in check.judge(result) if not ok]


def test_clean_log_passes_everything():
    result = good_result()
    assert (result["lost"], result["damaged"], result["worst_ms"]) == (0, 0, 2.0)
    assert result["rate_hz"] == pytest.approx(500, abs=0.05)
    assert len(check.judge(result)) == 12 and not failed(result)


def test_lost_line_is_found_and_is_not_a_late_step():
    log = make_log()
    del log[1234]
    result = check.read_log(log, N)
    assert (result["lost"], result["damaged"], result["worst_ms"]) == (1, 0, 2.0)
    assert failed(good_result(**result)) == ["Log lines lost"]


@pytest.mark.parametrize("damage", [
    lambda text: text[:-1],  # last digit gone
    lambda text: text[:20],  # half a line
    lambda text: text.replace("D,", "", 1),
    lambda text: text + text,  # two lines in one
    lambda text: text.replace(",", ";"),
    lambda text: ""])
def test_damaged_line_is_found(damage):
    log = make_log()
    log[77] = log[77][0], damage(log[77][1])
    result = check.read_log(log, N)
    assert (result["lost"], result["damaged"]) == (1, 1)


def test_late_step_is_found():
    result = check.read_log(make_log(late_us=700), N)
    assert result["worst_ms"] == pytest.approx(2.7)
    assert failed(good_result(**result)) == ["Longest 2 ms step, Wi-Fi off"]


@pytest.mark.parametrize("clock, ok", [(1.0005, True), (0.9995, True), (1.002, False), (0.998, False)])
def test_rate_is_judged_on_the_clock_of_the_pc(clock, ok):
    result = check.read_log(make_log(clock=clock), N)
    assert result["rate_hz"] == pytest.approx(500 * clock, abs=0.05)
    assert (not failed(good_result(**result))) == ok


def test_board_clock_may_start_again_at_zero():
    assert check.read_log(make_log(start_us=2**32 - 3_000_000), N)["worst_ms"] == 2.0


def test_empty_log_fails():
    result = check.read_log([], N)
    assert failed(good_result(**result)) == ["Log lines lost", "Log rate, PC's clock", "Longest 2 ms step, Wi-Fi off"]


@pytest.mark.parametrize("changes, names", [
    ({"psram": 0}, ["PSRAM"]),
    ({"usb_ms": [1.0] * 90 + [9.0] * 110}, ["USB there and back, median"]),
    ({"wifi_lost": 5 / 500}, []),
    ({"wifi_lost": 6 / 500}, ["Wi-Fi packets lost"]),
    ({"wifi_ms": [4.0] * 470 + [30.0] * 30}, ["Wi-Fi there and back, 95 %"]),
    ({"wifi_ms": [], "wifi_lost": 1.0}, ["Wi-Fi packets lost", "Wi-Fi there and back, 95 %"]),
    ({"signal_dbm": -75}, ["Wi-Fi signal at the board"]),
    ({"signal_dbm": 0}, ["Wi-Fi signal at the board"]),  # 0 means that nobody was connected
    ({"wifi_worst_ms": 4.0}, ["Longest 2 ms step, Wi-Fi on"]),
    ({"wifi": "not found"}, ["Wi-Fi"])])
def test_other_faults(changes, names):
    assert failed(good_result(**changes)) == names


def test_both_sides_agree():
    """The program for the ESP32 and the check on the PC each have their own copy of these."""
    code = (FOLDER / "usb_test.ino").read_text("utf-8")
    pattern = re.search(r"PATTERN\[6\] = \{(.+?)\}", code)[1]
    assert [int(x) for x in pattern.split(",")] == list(check.PATTERN)
    assert 1e6 / int(re.search(r"STEP_US = (\d+);", code)[1]) == check.LOG_HZ
