#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Runs one system with inputs by hand: replay.py SYSTEM [BUILD] T:Message.Signal=V ... END

Shows each change of the output of the controller (not of its reference).
`Message.tx_enable=0` stops a message. END is in seconds."""
import json
import sys
import tempfile
from pathlib import Path

import hilspy

HERE = Path(__file__).resolve().parent


def main() -> None:
    sys.path.insert(0, str(HERE))
    from generate import MESSAGES

    name, build, *changes, end = sys.argv[1:]
    system = json.loads((HERE / name).read_text())
    system["ecus"]["SI"]["command"][0] = str(HERE / build / "si_sil")
    system["buses"]["can0"] = {"url": "mem://replay", "codec": f"dbc:{HERE / 'safety_island.dbc'}"}
    del system["compare"]
    todo = []
    for c in changes:
        t, _, rest = c.partition(":")
        what, _, value = rest.partition("=")
        todo.append((round(float(t) * 100), *what.split("."), float(value)))
    unused = {"vp": ("Trajectory", "Reference"), "trajectory": ("Command", "Reference", "Heartbeat"),
              "reference": ("Command", "Trajectory", "Heartbeat")}[name.split(".")[0]]
    sent = {m: dict.fromkeys(v[3], 0.0) for m, v in MESSAGES.items() if v[2] == "HOST" and m not in unused}
    due = dict.fromkeys(sent, 0)
    clock = hilspy.Clock()
    last = None
    with tempfile.NamedTemporaryFile("w", suffix=".json") as f:
        json.dump(system, f)
        f.flush()
        with hilspy.open(f"ecu://{f.name}", "json", clock=clock) as ecus, hilspy.open(
            "mem://replay", f"dbc:{HERE / 'safety_island.dbc'}", clock=clock, strict=False
        ) as bus:
            for step in range(round(float(end) * 100)):
                for at, m, s, v in todo:
                    if at == step and s == "tx_enable":
                        due[m] = step if v else 1 << 60
                    elif at == step:
                        sent[m][s] = v
                for m, signals in sent.items():
                    if due[m] <= step:
                        bus.send(m, signals)
                        due[m] += MESSAGES[m][1] // 10
                clock.advance(0.01)
                while (got := bus.recv(timeout=0)) is not None:
                    if got.name not in ("Approved", "Never"):
                        continue
                    now = {k: got[k] for k in MESSAGES[got.name][3] if k != "Sequence"}
                    if now != last:
                        print(f"{(step + 1) / 100:6.2f} s", " ".join(f"{k}={v}" for k, v in now.items()))
                    last = now
                while (got := ecus.recv(timeout=0)) is not None:
                    if got.name == "ecu.error":
                        print(f"{(step + 1) / 100:6.2f} s ERROR", got["message"])
                        return


if __name__ == "__main__":
    main()
