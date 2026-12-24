"""Turn ../sim_moves.h (written by mujoco/tools/export_leg_moves.py) into move files for the Moves page.

    python import_sim_moves.py [--force]     --force overwrites move files that already exist

So a retuned simulation reaches the robot without uploading a sketch.
"""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def read_moves(text: str) -> list[dict]:
    keys: dict[str, list[list[float]]] = {}
    for name, body in re.findall(r"SimKey (\w+)\[\] = \{(.*?)\n\};", text, re.S):
        rows = [[int(n) for n in re.findall(r"-?\d+", line)] for line in body.strip().splitlines()]
        # 0.1 mm and mrad in the header, mm and degrees in the file
        keys[name] = [[r[0]] + [round(math.degrees(v / 1000), 2) if i % 3 == 2 else v / 10 for i, v in enumerate(r[1:])] for r in rows]
    out = []
    for name, table, _, hip, scale, dx, dh in re.findall(
            r'\{"(\w+)", (\w+), (\d+), ([\d.]+)f, ([\d.]+)f, (-?[\d.]+), (-?[\d.]+)\}', text):
        out.append({"name": name, "kind": "foot", "scale": float(scale), "dx": float(dx), "dh": float(dh),
                    "hip": float(hip), "one": name == "fixkick", "keys": keys[table]})
    return out


def main() -> int:
    moves = read_moves((HERE.parent / "sim_moves.h").read_text(encoding="utf-8"))
    (HERE / "moves").mkdir(exist_ok=True)
    for m in moves:
        f = HERE / "moves" / f"{m['name']}.json"
        if f.exists() and "--force" not in sys.argv[1:]:
            print(f"{f.name}: exists, left alone")
            continue
        rows = ",\n  ".join(json.dumps(k) for k in m.pop("keys"))
        f.write_text(json.dumps(m)[:-1] + ', "keys": [\n  ' + rows + "\n]}\n", encoding="utf-8")
        print(f"{f.name}: written")
    return 0 if moves else 1


if __name__ == "__main__":
    sys.exit(main())
