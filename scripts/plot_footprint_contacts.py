"""Rebuild the two IGO cores and illustrate their cell-contact decisions."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle

ROOT = Path(__file__).resolve().parents[1]
REVISIONS = {
    "before": "232f8f56f733f0882ba33a81cc4d2f29bf98c136",
    "after": "91a26244382ae967da0c62bbb0b5db149481ca5b",
}
INK, MUTED = "#182d33", "#455f67"
TEAL, MINT = "#006d6b", "#c9ede5"
RUST, PEACH = "#9c4f2c", "#f6e0c9"
MARK = "#9f2354"
TITLES = {"edge": "边接触", "corner": "角接触", "gap": "正间隙"}


def probe(revision, build):
    for path in ("include/igo_local_planner/core.h", "src/core.cpp"):
        source = subprocess.check_output(["git", "show", f"{revision}:{path}"], cwd=ROOT)
        target = build / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(source)
    binary = build / "contact-probe"
    subprocess.run(["c++", "-std=c++14", "-O2", "-I", str(build / "include"),
                    str(build / "src/core.cpp"), str(ROOT / "test/footprint_contact_probe.cpp"),
                    "-o", str(binary)], check=True)
    rows = csv.reader(subprocess.check_output([str(binary)], text=True).splitlines())
    cases = {}
    for row in rows:
        if row[0] == "matrix":
            total, missed, spurious = map(int, row[1:])
            matrix = {"total": total, "missed": missed, "spurious": spurious,
                      "mismatches": missed + spurious}
        else:
            cases[row[0]] = {"cell": list(map(int, row[1:3])),
                             "occupied": list(map(float, row[3:7])),
                             "footprint": list(map(float, row[7:11])),
                             "expected_collision": bool(int(row[11])),
                             "actual_collision": bool(int(row[12]))}
    return {"revision": revision, "cases": cases, "matrix": matrix}


def verify(before, after):
    for key, contact in (("edge", True), ("corner", True), ("gap", False)):
        a, b = before["cases"][key], after["cases"][key]
        for field in ("cell", "occupied", "footprint", "expected_collision"):
            if a[field] != b[field]:
                raise ValueError(f"{key} differs across revisions: {field}")
        if a["actual_collision"] or b["actual_collision"] != contact or b["expected_collision"] != contact:
            raise ValueError(f"{key}: unexpected collision decisions: {a}, {b}")
    for entry, mismatches in ((before, 721), (after, 0)):
        if (entry["matrix"]["total"], entry["matrix"]["mismatches"]) != (3888, mismatches):
            raise ValueError(f"Matrix disagrees with the original evidence: {entry['matrix']}")


def rectangle(ax, bounds, face, edge, hatch=None):
    x0, y0, x1, y1 = bounds
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=face,
                           edgecolor=edge, lw=1.45, hatch=hatch, zorder=2))


def gap_detail(ax, left, right, cut_y):
    # A 1D cross-section of the same two rectangles, with x expressed in mm.
    left, right = left * 1000, right * 1000
    gap = right - left
    inset = ax.inset_axes([.10, .095, .80, .24], zorder=5)
    inset.set_xlim(left - gap, right + gap)
    inset.set_ylim(0, 1)
    inset.set_facecolor("#ffffff")
    inset.axvspan(left - gap, left, color=PEACH)
    inset.axvspan(right, right + gap, color=MINT)
    inset.axvline(left, color=RUST, lw=1.3)
    inset.axvline(right, color=TEAL, lw=1.3)
    inset.annotate("", (right, .27), (left, .27),
                   arrowprops={"arrowstyle": "<->", "color": INK, "lw": 1.1, "shrinkA": 0, "shrinkB": 0})
    inset.text((left + right) / 2, .67, f"{gap:.0f} mm", ha="center", va="center",
               color=INK, fontsize=10)
    inset.set_title(f"横向放大  ·  y = {cut_y:.2f} m", fontsize=8.6, color=MUTED, pad=2)
    inset.set(xticks=[], yticks=[])
    for spine in inset.spines.values():
        spine.set_color("#879b9d")
        spine.set_linewidth(.6)


def draw_panel(ax, case, key):
    obstacle, vehicle = case["occupied"], case["footprint"]
    ax.set(xlim=(-1.16, 1.16), ylim=(-1.16, 1.16), xticks=[-1, 0, 1], yticks=[-1, 0, 1],
           aspect="equal", xlabel="x / m")
    ax.grid(color="#d7e1e1", lw=.75, zorder=0)
    ax.tick_params(length=0, labelsize=9, pad=3, colors=MUTED)
    for spine in ax.spines.values():
        spine.set_color("#b8c7c8")
    rectangle(ax, obstacle, PEACH, RUST, "///")
    rectangle(ax, vehicle, MINT, TEAL)
    if key == "edge":
        x = vehicle[0]
        ax.plot([x, x], [max(obstacle[1], vehicle[1]), min(obstacle[3], vehicle[3])],
                lw=3.1, color=MARK, solid_capstyle="butt", zorder=4)
    elif key == "corner":
        ax.scatter([vehicle[0]], [vehicle[1]], s=58, c=MARK, edgecolors="white", lw=.9, zorder=4)
    else:
        gap_detail(ax, obstacle[2], vehicle[0], (vehicle[1] + vehicle[3]) / 2)


def render(result, dest):
    # Prefer an installed Chinese font. Fail clearly if the text cannot be rendered.
    for name in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Source Han Sans SC",
                 "WenQuanYi Zen Hei", "Microsoft YaHei", "PingFang SC"):
        try:
            font_manager.findfont(name, fallback_to_default=False)
            break
        except ValueError:
            continue
    else:
        raise RuntimeError("Install a Chinese font such as Noto Sans CJK or Source Han Sans SC.")
    plt.rcParams.update({"font.family": name, "axes.labelcolor": MUTED, "text.color": INK,
                         "svg.fonttype": "path", "svg.hashsalt": "igo-footprint-3"})
    before, after = result["before"], result["after"]
    fig = plt.figure(figsize=(11.6, 6.45), facecolor="white")
    fig.text(.055, .902, "IGO 如何判定车体外廓与障碍格的接触", size=23, weight="bold")
    fig.text(.055, .842, "三组原生回归用例  ·  地图分辨率 1 m  ·  车体中心 (0.5, 0.5) m，航向 0°",
             size=11, color=MUTED)
    legend = [Patch(facecolor=MINT, edgecolor=TEAL, label="车体外廓"),
              Patch(facecolor=PEACH, edgecolor=RUST, hatch="///", label="占用栅格"),
              Line2D([], [], color=MARK, lw=3, marker="o", ms=4, label="共享边或顶点")]
    fig.legend(handles=legend, loc="upper left", bbox_to_anchor=(.051, .818), frameon=False,
               ncol=3, borderaxespad=0, columnspacing=1.65, handlelength=1.8, fontsize=10)
    positions = [.070, .385, .700]
    width = .233
    labels = {"edge": "共用 1 m 边线", "corner": "共用一个顶点", "gap": "两者最近相距 10 mm"}
    for i, (key, title) in enumerate(TITLES.items()):
        case = after["cases"][key]
        ax = fig.add_axes([positions[i], .227, width, width * 11.6 / 6.45])
        draw_panel(ax, case, key)
        if not i:
            ax.set_ylabel("y / m", fontsize=10)
        left = positions[i]
        fig.text(left, .706, title, fontsize=16, weight="bold")
        fig.text(left, .665, labels[key], fontsize=10.3, color=MUTED)
        old_result = "碰撞" if before["cases"][key]["actual_collision"] else "无碰撞"
        new_result = "碰撞" if case["actual_collision"] else "无碰撞"
        fig.text(left, .140, f"修复前 {old_result}   →   修复后 {new_result}",
                 fontsize=10.8, color=INK, weight="bold")
    m0, m1 = before["matrix"], after["matrix"]
    fig.add_artist(Line2D([.055, .945], [.104, .104], transform=fig.transFigure, lw=.9, color="#cfdddd"))
    fig.text(.055, .050, f"扩展验证    {m1['total']:,} 组矩形与栅格的闭区间相交对照",
             fontsize=12, weight="bold")
    fig.text(.54, .050, f"修复前 {m0['mismatches']} 处不一致   →   修复后 {m1['mismatches']} 处",
             fontsize=12, color=TEAL, weight="bold")
    fig.savefig(dest / "footprint-contacts.png", dpi=300)
    fig.savefig(dest / "footprint-contacts.svg", metadata={"Date": None})
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    dest = parser.parse_args().output_dir
    with tempfile.TemporaryDirectory() as directory:
        result = {stage: probe(ref, Path(directory) / stage) for stage, ref in REVISIONS.items()}
    verify(result["before"], result["after"])
    result["source"] = "https://github.com/Doribelove/IGO_planner/pull/3"
    result["bounds_order"] = ["x_min_m", "y_min_m", "x_max_m", "y_max_m"]
    dest.mkdir(parents=True, exist_ok=True)
    render(result, dest)
    (dest / "footprint-contacts.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
