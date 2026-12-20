"""Figures for the 2026 YOLOv8 reproduction, built from the files in docs/results_2026/.

    python -m training.plot_results

writes docs/figures/training_curves_2026_repro.png and docs/figures/per_class_recall_2026_repro.png.
"""

from __future__ import annotations

import csv
from pathlib import Path

ROOT = Path(__file__).parents[1]
RESULTS = ROOT / "docs/results_2026"
FIGURES = ROOT / "docs/figures"

BLUE, ORANGE = "#257de0", "#f47230"  # categorical slots 1-2 (validated default palette)
TEXT, TEXT_2, GRID = "#191919", "#666666", "#e6e6e6"

# Final-epoch values of the 2024 run, read off the training-curve figure in the report (±0.01).
MAP50_2024, MAP50_95_2024 = 0.94, 0.83


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf8") as f:
        return [{k.strip(): v.strip() for k, v in row.items()} for row in csv.DictReader(f)]


def _style(ax) -> None:
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)
    for spine in ("left", "bottom"):
        ax.spines[spine].set_color(TEXT_2)
    ax.tick_params(colors=TEXT_2, labelsize=9)
    ax.set_axisbelow(True)


def plot_training_curves(plt) -> Path:
    log = read_csv(RESULTS / "training_log_2026_repro.csv")
    epoch = [int(r["epoch"]) for r in log]
    map50 = [float(r["metrics/mAP50(B)"]) for r in log]
    map5095 = [float(r["metrics/mAP50-95(B)"]) for r in log]

    fig, ax = plt.subplots(figsize=(8, 4.2), dpi=150)
    _style(ax)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.plot(epoch, map50, color=BLUE, linewidth=2, label="mAP@0.5")
    ax.plot(epoch, map5095, color=ORANGE, linewidth=2, label="mAP@0.5:0.95")
    for value, color in ((MAP50_2024, BLUE), (MAP50_95_2024, ORANGE)):
        ax.plot([100], [value], marker="D", markersize=8, color=color, markeredgecolor="white", zorder=3)
    ax.text(101.5, map50[-1], "mAP@0.5", va="center", fontsize=9, color=TEXT)
    ax.text(101.5, map5095[-1], "mAP@0.5:0.95", va="center", fontsize=9, color=TEXT)
    ax.set_xlim(0, 118)
    ax.set_ylim(0.3, 1.0)
    ax.set_xlabel("epoch", color=TEXT, fontsize=10)
    ax.set_ylabel("validation score", color=TEXT, fontsize=10)
    ax.set_title(
        "YOLOv8s training, 2026 reproduction (lines) vs 2024 run (◆)", loc="left", fontsize=11, color=TEXT
    )
    fig.text(
        0.01,
        0.01,
        "2024 values read from the report's training-curve figure (±0.01). Validation split, 801 images.",
        fontsize=7.5,
        color=TEXT_2,
    )
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    out = FIGURES / "training_curves_2026_repro.png"
    fig.savefig(out)
    plt.close(fig)
    return out


def plot_per_class_recall(plt) -> Path:
    rows = read_csv(RESULTS / "per_class_2026_repro.csv")
    recall = {(r["split"], r["class"]): float(r["recall"]) for r in rows}
    classes = sorted(
        {c for _, c in recall}, key=lambda c: min(recall.get((s, c), 1.0) for s in ("val", "test"))
    )

    fig, ax = plt.subplots(figsize=(8, 6), dpi=150)
    _style(ax)
    ax.grid(axis="x", color=GRID, linewidth=0.8)
    ys = range(len(classes))
    for split, color, offset in (("val", BLUE, 0.15), ("test", ORANGE, -0.15)):
        xs = [recall.get((split, c)) for c in classes]
        pts = [(x, y + offset) for x, y in zip(xs, ys, strict=True) if x is not None]
        ax.scatter(
            [p[0] for p in pts],
            [p[1] for p in pts],
            s=48,
            color=color,
            edgecolor="white",
            linewidth=1.5,
            zorder=3,
            label=f"{split} split",
        )
    ax.set_yticks(list(ys), classes, fontsize=9, color=TEXT)
    ax.set_xlim(0.6, 1.02)
    ax.invert_yaxis()  # weakest class first, at the top
    ax.set_xlabel("recall", color=TEXT, fontsize=10)
    ax.legend(loc="center left", frameon=False, fontsize=9, labelcolor=TEXT)
    ax.set_title(
        "Per-class recall, 2026 reproduction — weakest classes on top", loc="left", fontsize=11, color=TEXT
    )
    fig.text(
        0.01, 0.01, "Speed Limit 10 has no instances in the validation split.", fontsize=7.5, color=TEXT_2
    )
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    out = FIGURES / "per_class_recall_2026_repro.png"
    fig.savefig(out)
    plt.close(fig)
    return out


def main() -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    for out in (plot_training_curves(plt), plot_per_class_recall(plt)):
        print(f"wrote {out}")


if __name__ == "__main__":
    main()
