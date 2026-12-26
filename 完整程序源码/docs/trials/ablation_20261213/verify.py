"""Recompute the 8 group summaries from runs.csv using only the Python standard library."""
import csv
import math
from pathlib import Path
from statistics import mean, median

HERE = Path(__file__).resolve().parent


def rows(name):
    with (HERE / name).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def verify():
    runs = rows("runs.csv")
    assert [r["id"] for r in runs] == [f"F{i:03}" for i in range(1, 84)]
    audit = rows("audit.csv")
    assert [r["id"] for r in audit] == [r["id"] for r in runs]
    assert all(r["payload_verified"] == "1" and r["grid_differences"] == "0" for r in audit)
    formal = [r for r in runs if r["phase"] == "factorial"]
    assert len(formal) == 72
    summary = rows("summary.csv")
    assert [int(r["group"]) for r in summary] == list(range(15, 23))
    for group in summary:
        blocks = [[r for r in formal if r["group"] == group["group"] and r["route"] == route]
                  for route in ("B1", "B2", "B3")]
        assert all(sorted(int(r["seed"]) for r in b) == [5489, 5490, 5491] for b in blocks)
        for key in group.keys() - {"group", "modules"}:
            value = mean(median(float(r[key]) for r in b) for b in blocks)
            if not math.isclose(value, float(group[key]), abs_tol=1e-10):
                raise ValueError((group["group"], key, value, group[key]))
        print(group["group"], *(f"{float(group[k]):.4f}" for k in ("f_zpp", "g_xy", "g_xyz", "p95")))


if __name__ == "__main__":
    verify()
