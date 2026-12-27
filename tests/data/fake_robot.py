"""A stand-in for an external simulator in the identification tests: a two-wheeled robot in closed form.

Wheel speed follows its command with a lag tau; radius r and track b turn it into motion of the body. It
answers the protocol of docs/IDENTIFY_FORMAT.md. "idle" is a value without any effect. With --input ql
--input qr it takes the wheel angles as they were measured and only turns them into motion of the body.
"""
import csv
import json
import os
import sys
import time
import zlib

import numpy as np

DEFAULT = {"wheel.radius": 0.033, "wheel.track": 0.288, "motor.tau": 0.1, "motor.gain": 1.0, "idle.friction": 0.001}
UNITS = {"wheel.radius": "m", "wheel.track": "m", "motor.tau": "s"}


def simulate(p, t, left, right, slip=0.0, weak=1.0):
    """Wheel angles, distance and heading for wheel-speed commands given at the times t.
    weak: the wheels turn this much less while the robot turns on the spot (the model does not know)."""
    left, right = np.array(left, float), np.array(right, float)
    turning = left * right < 0
    left[turning] *= weak
    right[turning] *= weak
    dt = np.diff(t, prepend=t[0])
    w = np.zeros((2, len(t)))
    for i in range(1, len(t)):
        a = np.exp(-dt[i] / p["motor.tau"])
        w[:, i] = a * w[:, i - 1] + (1 - a) * p["motor.gain"] * np.array([left[i - 1], right[i - 1]])
    return body(p, np.cumsum(0.5 * (w + np.roll(w, 1, axis=1)) * dt, axis=1), slip)


def body(p, q, slip=0.0):
    return {"ql": q[0], "qr": q[1], "s": p["wheel.radius"] * (q[0] + q[1]) / 2,
            "yaw": p["wheel.radius"] * (q[1] - q[0]) / p["wheel.track"] * (1 - slip)}


def main(argv):
    files = [argv[i + 1] for i, a in enumerate(argv) if a == "--measurement"]
    mode = argv[0] if argv and not argv[0].startswith("--") else ""
    given = [argv[i + 1] for i, a in enumerate(argv) if a == "--input"]
    if given not in ([], ["ql", "qr"]):
        sys.exit(f"cannot take these columns as inputs: {given}")
    segments, wheels = {}, {}
    for f in files:
        doc = json.load(open(f, encoding="utf-8"))
        folder = os.path.dirname(os.path.abspath(f))
        command = next(s for s in doc["series"] if s.get("role") == "input")
        with open(os.path.join(folder, command["file"]), encoding="utf-8") as fh:
            rows = np.array([[float(x) for x in r] for r in list(csv.reader(fh))[1:]])
        for s in doc["segments"]:
            k = (rows[:, 0] >= s["t0"]) & (rows[:, 0] <= s["t1"])
            segments[s["name"]] = segments[doc["name"] + "/" + s["name"]] = rows[k]
            seen = np.genfromtxt(os.path.join(folder, next(x for x in doc["series"] if x.get("role") != "input")["file"]), delimiter=",", names=True)
            wheels[s["name"]] = wheels[doc["name"] + "/" + s["name"]] = np.array([np.interp(rows[k][:, 0], seen["t"], seen[c]) for c in ("ql", "qr")])
    print(json.dumps({"ready": True, "unsupported_columns": []}), flush=True)
    for line in sys.stdin:
        q = json.loads(line)
        if q.get("op") == "describe":
            print(json.dumps({"id": q["id"], "ok": True, "parameters": [
                {"path": k, "value": v, "unit": UNITS.get(k, "")} for k, v in DEFAULT.items()]}), flush=True)
            continue
        p = {**DEFAULT, **q["parameters"]}
        if mode == "fragile" and p["motor.gain"] > 1.5:
            os._exit(3)                                  # the simulator crashes with these values
        if mode == "slow":
            time.sleep(0.02)
        if p["wheel.track"] < 0.15:
            print(json.dumps({"id": q["id"], "ok": False, "error": "바퀴가 겹칩니다"}), flush=True)
            continue
        out = {}
        for name in q["segments"]:
            t, left, right = segments[name].T
            r = body(p, wheels[name]) if given else simulate(p, t, left, right)
            if mode == "jumpy":                              # a contact that sticks and slips a little differently every time
                rng = np.random.default_rng(zlib.crc32(repr((name, sorted(p.items()))).encode()))
                r = {k: x + 0.002 * np.interp(t, np.linspace(t[0], t[-1], 12), rng.normal(size=12)) for k, x in r.items()}
            path = os.path.join(q["out_dir"], name.replace("/", "_") + ".csv")
            np.savetxt(path, np.column_stack([t, *r.values()]), delimiter=",", header=",".join(["t", *r]), comments="", fmt="%.12g")
            out[name] = path
        print(json.dumps({"id": q["id"], "ok": True, "series": out}), flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
