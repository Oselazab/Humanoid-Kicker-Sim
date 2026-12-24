"""Recheck the servo defaults and test every joint over the range the robot's moves ask for.

    python servo_check.py             check all ten servos, one at a time
    python servo_check.py 1 6         only these (1-5 = J_SRV0-4 left, 6-10 = J_SRV6-10 right)
    python servo_check.py --plan      only print what the moves need, no robot required
    python servo_check.py --hip 80    after turning the hip servos round (as built: 17 degrees)
    python servo_check.py --robot IP  skip the search

The ESP32 must run humanoid_servo_zero. Nothing is uploaded: this uses the sketch's own commands,
so its slow ramp (30 deg/s) and its automatic switch-off stay active. It works beside
zero_server.py or alone, on the same Wi-Fi as the board. Needs Python 3.10+ and no packages.

Per joint: straight at the saved zero, direction, wiper, then the range in 10 degree steps.
The wiper shows whether the servo follows. Without a wiper signal you confirm each step by eye.
Only one servo is on at a time. Robot on a stand, feet off the ground. Ctrl+C = all servos off.

Not tested: speed, and holding the robot's weight. Results of earlier runs are kept in
servo_check_results.json, so single joints can be repeated; the report is servo_check_report.txt.
"""
from __future__ import annotations

import argparse
import http.client
import json
import math
import re
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from zero_server import Board

HERE = Path(__file__).resolve().parent
MAIN_FW = HERE.parent.parent / "humanoid_kicker_esp32"
RESULTS = HERE / "servo_check_results.json"
REPORT = HERE / "servo_check_report.txt"

US_PER_DEG = 2000 / 180                 # as in the sketch
STEP_DEG = 10.0
SETTLE_S = 0.4
SAMPLES = 8                             # wiper readings averaged per step
STALL_RATIO = 0.35                      # less wiper change than this share of the expected: not following
RETURN_TOL_DEG = 5.0
RANGE_TOL_DEG = 2.0
SCALE_TOL = 0.10
VIN_MIN, VIN_MAX = 9.9, 13.2            # 12 V supply or 3S pack
KEEPALIVE_S = 180                       # no answer for this long: let the board switch the servo off
MOVE_TIMEOUT_S = 12

# Joint order of the firmware: hip, knee, ankle, shoulder, elbow, each left then right.
JOINTS = [f"{side} {part}" for part in ("hip", "knee", "ankle", "shoulder", "elbow") for side in ("left", "right")]
JOINT_CH = [0, 6, 1, 7, 2, 8, 3, 9, 4, 10]
BY_NUMBER = [0, 2, 4, 6, 8, 1, 3, 5, 7, 9]      # servo 1..10 in board header order
STRAIGHT = ["thigh in line with the body", "shin in line with the thigh", "sole square to the shin",
            "arm straight down", "forearm in line with the upper arm"]
POSITIVE = ["the leg swing BACKWARD", "the knee bend, shin going BACKWARD", "the toes point DOWN",
            "the arm swing BACKWARD", "the elbow bend, forearm going FORWARD"]   # what "probe" shows
# Free travel in the CAD (docs/SELF_COLLISION.md), degrees. The forward hip limit comes from --hip.
CAD_LIMIT = [(-17, 20), (0, 90), (-32, 32), (-90, 90), (-90, 10)]
WIPER_SLOPE = [10.7, 7.2] + [10.7] * 8  # expected mV per degree, estimate from the first measurements


class CheckError(Exception):
    """The board or the servo is not in a state to go on."""


# ---------- what the moves ask for ----------
def arrays(text: str, name: str) -> list[int]:
    m = re.search(rf"\b{name}\s*\[[^\]]*\]\s*=\s*\{{([^}}]*)\}}", text)
    if not m:
        raise CheckError(f"{name} not found")
    return [int(v) for v in m.group(1).split(",")]


def load_moves(path: Path) -> dict[str, list[tuple[float, float]]]:
    """Per command, the lowest and highest angle of each joint in degrees.

    Plays the keyframes like the main firmware: limited to the servo speed, then cut at Q_MIN/Q_MAX.
    Many keyframes overshoot on purpose, so their raw numbers are not the angles really commanded.
    """
    text = path.read_text(encoding="utf-8")
    lo, hi = arrays(text, "Q_MIN_MRAD"), arrays(text, "Q_MAX_MRAD")
    speed = float(re.search(r"SERVO_SPEED_RAD_S\s+([\d.]+)", text).group(1)) * 1000
    keys = {name: [(int(t), [int(v) for v in q.split(",")]) for t, q in re.findall(r"\{(\d+),\s*\{([^}]*)\}\}", body)]
            for name, body in re.findall(r"static const Key (\w+)\[\]\s*=\s*\{(.*?)\n\};", text, re.S)}
    out: dict[str, list[tuple[float, float]]] = {}
    for cmd, table in re.findall(r'\{"(\w+)",\s*\d+,\s*\d+,\s*(\w+)\}', text):
        k = keys[table]
        q = list(k[0][1])
        seen = [[v, v] for v in q]
        i = 0
        for t in range(0, k[-1][0] + 1, 5):
            while i + 1 < len(k) - 1 and k[i + 1][0] <= t:
                i += 1
            (t0, a), (t1, b) = k[i], k[i + 1]
            w = min(1.0, (t - t0) / (t1 - t0))
            for j in range(10):
                e = a[j] + w * (b[j] - a[j]) - q[j]
                q[j] += max(-speed * 0.005, min(speed * 0.005, e))
                c = max(lo[j], min(hi[j], q[j]))
                seen[j] = [min(seen[j][0], c), max(seen[j][1], c)]
        now = [(math.degrees(a / 1000), math.degrees(b / 1000)) for a, b in seen]
        out[cmd] = [(min(a, c), max(b, d)) for (a, b), (c, d) in zip(now, out.get(cmd, now))]   # all step counts
    if not out:
        raise CheckError(f"no moves found in {path}")
    return out


@dataclass
class Need:
    lo: float
    hi: float


def total_need(moves: dict[str, list[tuple[float, float]]]) -> list[Need]:
    return [Need(min(0.0, *(m[j][0] for m in moves.values())), max(0.0, *(m[j][1] for m in moves.values())))
            for j in range(10)]


def limits(j: int, hip: float) -> tuple[float, float]:
    lo, hi = CAD_LIMIT[j // 2]
    return (-hip, hi) if j < 2 else (lo, hi)


def pulse_range(centre: int, direction: int) -> tuple[float, float]:
    """Joint angles that the 500..2500 us pulses can reach."""
    a, b = (direction * (us - centre) / US_PER_DEG for us in (500, 2500))
    return min(a, b), max(a, b)


def overlap(need: Need, *ranges: tuple[float, float]) -> tuple[float, float]:
    return max(need.lo, *(r[0] for r in ranges)), min(need.hi, *(r[1] for r in ranges))


# ---------- board ----------
class Robot:
    def __init__(self, address: str) -> None:
        self.address = address
        self.touched = time.monotonic()
        self.stop = threading.Event()
        self.vmin = math.inf

    def call(self, method: str, path: str, tries: int = 4) -> str:
        for n in range(tries):
            con = http.client.HTTPConnection(self.address, timeout=2)
            try:
                con.request(method, path)
                r = con.getresponse()
                body = r.read().decode("utf-8", "replace")
                if r.status == 200:
                    return body
                error = f"HTTP {r.status} {body[:120]}"
            except (OSError, http.client.HTTPException) as e:
                error = str(e) or type(e).__name__
            finally:
                con.close()
            # A lost answer may still have been carried out, so these two must not be repeated.
            if "c=nudge" in path or "c=flip" in path:
                break
            time.sleep(0.2 * (n + 1))
        raise CheckError(f"No answer from {self.address}: {error}")

    def state(self) -> dict:
        s = json.loads(self.call("GET", "/state"))
        if s["vbat"] > 2:
            self.vmin = min(self.vmin, s["vbat"])
        return s

    def cmd(self, c: str, j: int = -1, v: int = 0) -> dict:
        self.touched = time.monotonic()
        return json.loads(self.call("POST", f"/cmd?c={c}&j={j}&v={v}"))

    def keepalive(self) -> None:
        """The board stops 2 s and switches off 30 s after the last request. Bridge the questions."""
        while not self.stop.wait(0.5):
            if time.monotonic() - self.touched < KEEPALIVE_S:
                try:
                    self.call("GET", "/state", tries=1)
                except CheckError:
                    pass

    def wait(self, j: int) -> dict:
        """Until joint j has arrived and no test is running."""
        end = time.monotonic() + MOVE_TIMEOUT_S
        while time.monotonic() < end:
            self.touched = time.monotonic()
            s = self.state()
            if not s["j"][j]["on"]:
                raise CheckError(f"The board switched the servo off: {s['msg']}")
            if not s["j"][j]["move"] and s["job"] < 0:
                return s
            time.sleep(0.05)
        raise CheckError("The move did not finish in time")

    def wiper(self, j: int) -> float | None:
        """Mean wiper millivolts, or None without a usable signal."""
        mv = []
        for _ in range(SAMPLES):
            mv.append(self.state()["j"][j]["mv"])
            time.sleep(0.03)
        good = [v for v in mv if v >= 0]
        return sum(good) / len(good) if len(good) == SAMPLES else None

    def goto(self, j: int, joint_deg: float) -> float | None:
        s = self.state()["j"][j]
        servo = 90 + (s["c"] - 1500) / s.get("ud", US_PER_DEG) + s["dir"] * joint_deg
        self.cmd("goto", j, max(0, min(1800, round(servo * 10))))
        self.wait(j)
        time.sleep(SETTLE_S)
        return self.wiper(j)


def ask(robot: Robot, text: str, allowed: str) -> str:
    """One letter out of allowed; the first one is taken for a plain Enter."""
    while True:
        robot.touched = time.monotonic()
        a = input(f"  {text} [{'/'.join(allowed)}] ").strip().lower()[:1] or allowed[0]
        robot.touched = time.monotonic()
        if a in allowed:
            return a


def ask_number(robot: Robot, text: str) -> float | None:
    while True:
        robot.touched = time.monotonic()
        a = input(f"  {text} ").strip().replace(",", ".")
        robot.touched = time.monotonic()
        if not a:
            return None
        try:
            v = float(a)
            if math.isfinite(v):
                return v
        except ValueError:
            pass
        print("  Enter a number, or just Enter.")


def check_supply(s: dict) -> None:
    if not s["pca"]:
        raise CheckError("The PCA9685 servo driver is not answering. Check its control wires and 3V3.")
    v = s["vbat"]
    if v > VIN_MAX:
        raise CheckError(f"The board reads {v:.1f} V at its input; a 12 V supply must read about 12 V. Switch the supply "
                         "off and repair the voltage divider first: it can overload the ESP32 pin, falsify the wiper "
                         "readings, and it disables the low-voltage switch-off.")
    if v < VIN_MIN:
        raise CheckError(f"The board reads {v:.1f} V at its input. Switch the 12 V supply on.")


# ---------- one joint ----------
def set_zero(robot: Robot, j: int) -> None:
    s = robot.state()["j"][j]
    robot.goto(j, 0)
    print(f"  At {'its saved zero' if s['done'] & 1 else 'the default zero'}, {s['c']} us. Straight means: {STRAIGHT[j // 2]}.")
    if ask(robot, "Is it straight?", "ny") == "y":
        if not s["done"] & 1:
            robot.cmd("save", j)
        return
    while (d := ask_number(robot, "Turn by how many degrees (+ or -, up to 20)? Enter = it is straight now, save:")) is not None:
        if abs(d) > 20:
            print("  Use steps of at most 20.")
            continue
        s = robot.cmd("nudge", j, round(d * 10))
        if "end of the pulse range" in s["msg"]:
            print("  " + s["msg"])
        robot.wait(j)
    s = robot.cmd("save", j)
    print("  " + s["msg"])
    if not s["j"][j]["done"] & 1:
        raise CheckError("The zero was not saved")


def set_direction(robot: Robot, j: int) -> None:
    for _ in range(2):
        robot.cmd("probe", j)
        robot.wait(j)
        a = ask(robot, f"Did {POSITIVE[j // 2]}?  y = yes, n = other way, x = did not move", "xyn")
        if a == "x":
            robot.cmd("zero", j)
            robot.wait(j)
            raise CheckError("The servo did not move: check its plug, signal jumper and 6 V, and whether the horn slips")
        print("  " + robot.cmd("dirok" if a == "y" else "flip", j)["msg"])
        robot.wait(j)
        if a == "y":
            return
    raise CheckError("The direction is unclear after reversing it once. Run this joint again")


def sweep(robot: Robot, j: int, end: float, mv0: float | None) -> tuple[float, str | None, list[tuple[float, float]]]:
    """Step from zero to end. Returns the last angle that was reached, a problem, and (angle, mV) points."""
    points = [(0.0, mv0)] if mv0 is not None else []
    n = max(1, math.ceil(abs(end) / STEP_DEG))
    reached, last, sign = 0.0, mv0, 0
    for i in range(1, n + 1):
        q = end * i / n
        mv = robot.goto(j, q)
        if last is not None and mv is not None:
            expect = WIPER_SLOPE[j] * abs(q - reached)
            for retry in range(2):
                step = mv - last
                ok = abs(step) >= STALL_RATIO * expect and (sign == 0 or step * sign > 0)
                if ok or retry:
                    break
                time.sleep(0.5)                     # slow or noisy: look once more
                again = robot.wiper(j)
                mv = mv if again is None else again
            if not ok:
                return reached, f"stopped following between {reached:.0f} and {q:.0f} deg", points
            sign = 1 if step > 0 else -1
            points.append((q, mv))
        elif ask(robot, f"Commanded {q:.0f} deg, no wiper signal here. Did it move freely to there?  y, or n = stopped",
                 "ny") == "n":
            return reached, f"did not get from {reached:.0f} to {q:.0f} deg (seen by eye)", points
        reached, last = q, mv
    return reached, None, points


def slope(points: list[tuple[float, float]]) -> float | None:
    if len(points) < 3:
        return None
    mx, my = (sum(p[k] for p in points) / len(points) for k in (0, 1))
    var = sum((x - mx) ** 2 for x, _ in points)
    return sum((x - mx) * (y - my) for x, y in points) / var if var else None


def check_joint(robot: Robot, j: int, need: Need, hip: float) -> dict:
    s = robot.state()
    check_supply(s)
    start = s["j"][j]
    problems: list[str] = []
    notes: list[str] = []
    result = {"time": datetime.now().isoformat(timespec="minutes"), "lo": 0.0, "hi": 0.0, "problems": problems, "notes": notes,
              "centre": start["c"], "dir": start["dir"], "mv_per_deg": None}
    if start["mv"] < 0:
        print("  No wiper signal: the servo may jump when it turns on.")
        if ask(robot, "Is the joint free, hands away?", "ny") == "n":
            problems.append("not checked")
            return result
    try:
        s = robot.cmd("on", j, 1)
        if not s["j"][j]["on"]:
            raise CheckError(s["msg"])
        set_zero(robot, j)
        set_direction(robot, j)
        if robot.wiper(j) is not None:
            robot.cmd("wiper", j)
            s = robot.wait(j)
            print("  " + s["msg"])
            if not s["j"][j]["done"] & 4:
                notes.append("wiper not calibrated")
        s = robot.state()["j"][j]
        result.update(centre=s["c"], dir=s["dir"])

        cad, pulses = limits(j, hip), pulse_range(s["c"], s["dir"])
        a, b = s.get("lim") or (None, None)      # limits saved on the board; its commands stop there
        saved = (-math.inf if a is None else a, math.inf if b is None else b)
        lo, hi = overlap(need, cad, pulses, saved)
        for want, got, limit in ((need.lo, lo, saved[0]), (need.hi, hi, saved[1])):
            if got == limit and abs(want - got) > RANGE_TOL_DEG:
                notes.append(f"saved limit {limit:.0f} deg, the moves ask for {want:.0f}")
        for side, want, got in (("low", max(need.lo, cad[0], saved[0]), lo), ("high", min(need.hi, cad[1], saved[1]), hi)):
            if abs(want - got) > RANGE_TOL_DEG:
                problems.append(f"pulse range ends at {got:.0f} deg, {want:.0f} needed: move the horn on its spline")
        print(f"  Range test {lo:.0f} to {hi:.0f} deg. Keep the joint free. Ctrl+C = off.")
        mv0 = robot.goto(j, 0)
        if mv0 is None:
            notes.append("no wiper signal, checked by eye; the main firmware refuses to move without it")
        points: list[tuple[float, float]] = []
        ends = {"lo": min(0.0, lo), "hi": max(0.0, hi)}
        for side, end in ends.items():
            if abs(end) < 1:
                continue
            reached, problem, pts = sweep(robot, j, end, mv0)
            result[side] = reached
            points += pts
            if problem:
                problems.append(problem)
            elif abs(end) == max(abs(e) for e in ends.values()):
                real = ask_number(robot, f"Now commanded {end:.0f} deg. Real joint angle by phone level or protractor "
                                         "(Enter = skip):")
                if real is not None and abs(abs(real) - abs(end)) > max(4, SCALE_TOL * abs(end)):
                    problems.append(f"real angle {abs(real):.0f} instead of {abs(end):.0f} deg: wrong servo type, "
                                    "SERVO_US_PER_RAD or a slipping horn")
            back = robot.goto(j, 0)
            if mv0 is not None and back is not None and not problem:
                off = abs(back - mv0) / WIPER_SLOPE[j]
                if off > RETURN_TOL_DEG:
                    problems.append(f"came back about {off:.0f} deg away from zero")
        result["mv_per_deg"] = slope(points)
    except CheckError as e:
        problems.append(str(e))
        print(f"  Stopped: {e}")
    finally:
        robot.cmd("offone", j)
    return result


# ---------- report ----------
def plan_text(moves: dict[str, list[tuple[float, float]]], hip: float) -> str:
    need = total_need(moves)
    out = [f"{'servo':<21}{'moves ask for':>16}{'free travel':>14}{'tested range':>15}"]
    for n, j in enumerate(BY_NUMBER, 1):
        lim = limits(j, hip)
        lo, hi = overlap(need[j], lim)
        short = need[j].lo < lim[0] - RANGE_TOL_DEG or need[j].hi > lim[1] + RANGE_TOL_DEG
        out.append(f"{n:>2} {JOINTS[j]:<18}{need[j].lo:>8.0f} to{need[j].hi:>4.0f}{lim[0]:>8.0f} to{lim[1]:>3.0f}"
                   f"{lo:>9.0f} to{hi:>3.0f}{'  parts collide beyond this (CAD)' if short else ''}")
    return "\n".join(out)


def defaults_text(board_config: str, results: dict[str, dict]) -> str:
    """config.h of the main firmware against the values saved on the board."""
    try:
        text = (MAIN_FW / "config.h").read_text(encoding="utf-8")
        names = (("SERVO_CENTER_US", 5), ("SERVO_DIR", 0), ("WIPER_MV_AT_0", 60), ("WIPER_MV_AT_HALF", 60))
        old = {n: arrays(text, n) for n, _ in names}
        new = {n: arrays(board_config, n) for n, _ in names}
    except (OSError, CheckError) as e:
        return f"Could not compare with config.h: {e}"
    rows = [f"{JOINTS[j]}: {n} {old[n][j]} -> {new[n][j]}" for j in BY_NUMBER for n, tol in names
            if JOINTS[j] in results and abs(old[n][j] - new[n][j]) > tol]
    if not rows:
        return "config.h of the main firmware matches the board for the checked joints."
    return ("config.h of the main firmware differs from the board. Paste the lines below into it.\n"
            "Lines under NOT SET YET are still defaults, not measurements.\n  " + "\n  ".join(rows))


def move_verdict(ranges: list[tuple[float, float]], results: dict[str, dict]) -> str:
    fail, untested = [], []
    for j, (lo, hi) in enumerate(ranges):
        r = results.get(JOINTS[j])
        if r is None or "not checked" in r["problems"]:
            untested.append(JOINTS[j])
        elif r["problems"]:
            fail.append(f"{JOINTS[j]} has a problem")
        elif r["lo"] > min(0.0, lo) + RANGE_TOL_DEG or r["hi"] < max(0.0, hi) - RANGE_TOL_DEG:
            fail.append(f"{JOINTS[j]} needs {lo:.0f} to {hi:.0f} deg, only {r['lo']:.0f} to {r['hi']:.0f} is free")
    left = f"{len(untested)} of 10 joints not checked" if untested else ""
    if fail:
        return "NO, " + "; ".join(fail + ([left] if left else []))
    return left or "yes"


def report_text(moves: dict[str, list[tuple[float, float]]], results: dict[str, dict], hip: float,
                board_config: str) -> str:
    out = [f"Servo check, {datetime.now():%Y-%m-%d %H:%M}. Hip forward limit {hip:.0f} deg.", "",
           f"{'servo':<21}{'reached':>12}{'zero us':>9}{'dir':>5}{'mV/deg':>8}  result"]
    for n, j in enumerate(BY_NUMBER, 1):
        r = results.get(JOINTS[j])
        if r is None:
            out.append(f"{n:>2} {JOINTS[j]:<18}{'-':>12}{'':>22}  not checked")
            continue
        k = f"{r['mv_per_deg']:.1f}" if r["mv_per_deg"] is not None else "-"
        out.append(f"{n:>2} {JOINTS[j]:<18}{r['lo']:>5.0f} to{r['hi']:>4.0f}{r['centre']:>9}{r['dir']:>5}{k:>8}  "
                   + "; ".join((r["problems"] or ["OK"]) + r["notes"]))
    out += ["", "Can every joint reach the angles of this move? (slowly and unloaded; speed is not tested)"]
    out += [f"  {name:<11}{move_verdict(m, results)}" for name, m in moves.items()]
    out += ["", "What the moves need:", plan_text(moves, hip), "", defaults_text(board_config, results), "", board_config.strip()]
    return "\n".join(out) + "\n"


def load_results(board: list[dict]) -> dict[str, dict]:
    """Earlier results, without those from before a zero or direction was changed."""
    try:
        old = json.loads(RESULTS.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return {k: r for k, r in old.items() if k in JOINTS and
            (r["centre"], r["dir"]) == (board[JOINTS.index(k)]["c"], board[JOINTS.index(k)]["dir"])}


def connect(fixed: str | None) -> Robot:
    if fixed:
        candidates = [fixed]
    else:
        candidates = ["127.0.0.1:8080"]             # zero_server.py, if it is running
        print("Looking for the board ...")
        for _ in range(5):
            if ip := Board.search_once():
                candidates.insert(0, ip)
                break
    for address in candidates:
        robot = Robot(address)
        try:
            robot.state()
            print(f"Connected to {address}")
            return robot
        except (CheckError, ValueError, KeyError):
            continue
    raise CheckError("Board not found. Is it powered, and is this PC on the same Wi-Fi?")


def main() -> int:
    ap = argparse.ArgumentParser(description="Recheck servo defaults and range")
    ap.add_argument("servo", nargs="*", type=int, metavar="1..10")
    ap.add_argument("--plan", action="store_true", help="only print what the moves need")
    ap.add_argument("--hip", type=float, default=17, help="free forward hip travel in degrees (default 17, as built)")
    ap.add_argument("--robot", help="board address")
    args = ap.parse_args()
    if any(not 1 <= n <= 10 for n in args.servo):
        ap.error("servo numbers are 1 to 10")
    if not 5 <= args.hip <= 90:
        ap.error("--hip must be 5 to 90")

    robot: Robot | None = None
    try:
        moves = load_moves(MAIN_FW / "moves.h")
        print(plan_text(moves, args.hip) + "\n")
        if args.plan:
            return 0
        robot = connect(args.robot)
        state = robot.state()
        check_supply(state)
        print(f"Input {state['vbat']:.1f} V. Robot on its stand, feet off the ground, joints free.\n")
        if any(x["on"] for x in state["j"]) and ask(robot, "Servos are on. Switch them all off first?", "ny") == "n":
            return 1
        robot.cmd("off")
        results = load_results(state["j"])
        need = total_need(moves)
        threading.Thread(target=robot.keepalive, daemon=True).start()
        for n in args.servo or range(1, 11):
            j = BY_NUMBER[n - 1]
            print(f"\nServo {n}: {JOINTS[j]} (J_SRV{state['j'][j].get('ch', JOINT_CH[j])})")
            if not state["j"][j].get("use", 1):
                print("  Disabled on the board, skipped.")
                continue
            if ask(robot, "Check it now?  y, or n = skip", "yn") == "n":
                continue
            r = results[JOINTS[j]] = check_joint(robot, j, need[j], args.hip)
            RESULTS.write_text(json.dumps(results, indent=1), encoding="utf-8")
            print(f"  Result: {'; '.join((r['problems'] or ['OK']) + r['notes'])}")
        text = report_text(moves, results, args.hip, robot.call("GET", "/config"))
        if robot.vmin < math.inf:
            text += f"\nLowest input voltage seen: {robot.vmin:.1f} V\n"
        REPORT.write_text(text, encoding="utf-8")
        print("\n" + text + f"\nSaved in {REPORT.name}")
        return 0
    except (CheckError, OSError) as e:
        print(f"\n{e}")
        return 1
    except (KeyboardInterrupt, EOFError):
        print("\nStopped.")
        return 1
    finally:
        if robot is not None:
            robot.stop.set()
            try:
                robot.cmd("off")
                print("All servos off.")
            except CheckError as e:
                print(f"Could not switch the servos off ({e}). Switch the supply off; the board does it itself after 30 s.")


if __name__ == "__main__":
    sys.exit(main())
