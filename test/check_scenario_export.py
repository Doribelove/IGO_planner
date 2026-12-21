"""Check the standalone simulator's JSON Lines and CSV exports."""

import csv
import json
import math
from pathlib import Path
import sys


def check(results, directory):
    reports = [json.loads(line) for line in results.read_text().splitlines()]
    assert reports[-1] == {"tests": "passed", "hardware_motion": False}
    cases = {row["case"]: row for row in reports[:-1]}
    assert len(cases) == len(reports) - 1 == 8
    for gear in (1, -1):
        stop = cases.pop(f"delayed_stop_{gear}")
        assert stop["settled"] and stop["wrong_gear"] == 0, stop

    assert set(cases) == {
        "straight_forward", "straight_reverse", "forward_radius_2m",
        "reverse_radius_2m", "automatic_reverse", "local_obstacle_detour",
    }
    headers = {"trace": "time,x,y,yaw,v,omega", "reference": "x,y,yaw", "obstacles": "x,y,cost"}
    assert len(list(directory.glob("*.csv"))) == len(cases) * len(headers)
    for name, result in cases.items():
        assert result["reached"] and result["steps"] > 0, name
        for kind, header in headers.items():
            path = directory / f"{name}_{kind}.csv"
            with path.open(newline="") as stream:
                reader = csv.reader(stream)
                columns = header.split(",")
                assert next(reader) == columns, path
                rows = list(reader)
            for row in rows:
                assert len(row) == len(columns) and all(math.isfinite(float(x)) for x in row), path
            if kind == "trace":
                assert len(rows) == result["steps"] + 1, path
                assert [float(x) for x in rows[-1][1:4]] == [result[k] for k in ("x", "y", "yaw")], path
            elif kind == "reference" or name == "local_obstacle_detour":
                assert rows, path


if __name__ == "__main__":
    check(Path(sys.argv[1]), Path(sys.argv[2]))
    print("Verified two delayed stops, six driving scenarios and 18 CSV exports.")
