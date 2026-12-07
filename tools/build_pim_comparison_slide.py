import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from matplotlib.ticker import MultipleLocator, PercentFormatter


ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"
SOURCE = RESULTS / "pim-slide-cases.csv"
OUTPUT = RESULTS / "pim-predication-comparison-slide.png"

ORDER = [
    "moderate_skew",
    "heavy_skew",
    "uniform_1ch",
    "uniform_64ch",
    "uniform_rows",
    "uneven_rows",
]
LABELS = {
    "moderate_skew": "Moderate skew · 16 ch",
    "heavy_skew": "Heavy skew · 16 ch",
    "uniform_1ch": "Uniform sparsity · 1 channel",
    "uniform_64ch": "Uniform sparsity · 64 channels",
    "uniform_rows": "Uniform row lengths · 16 ch",
    "uneven_rows": "Uneven row lengths · road proxy",
}
INK = "#172b3a"
MUTED = "#617487"
ACCENT = "#c85b13"
BLUE = "#2777bf"
PALE = "#f3f6f9"
GRID = "#d8e0e7"


def load_results():
    cases = {}
    with SOURCE.open(newline="", encoding="utf-8") as source:
        for row in csv.DictReader(source):
            cases.setdefault(row["group"], {})[row["mode"]] = row

    if set(cases) != set(ORDER):
        raise ValueError(f"Expected six categories, found {sorted(cases)}")

    for group, modes in cases.items():
        if set(modes) != {"baseline", "predicated"}:
            raise ValueError(f"Missing comparison mode: {group}")
        if modes["baseline"]["cycles"] != modes["predicated"]["cycles"]:
            raise ValueError(f"Cycle mismatch: {group}")
        if int(modes["baseline"]["executed_mac"]) == 0:
            raise ValueError(f"Invalid baseline MAC count: {group}")
    return cases


def add_card(figure, left, width, value, caption, highlight=False):
    bottom = 0.700
    card = FancyBboxPatch(
        (left, bottom), width, 0.125,
        boxstyle="round,pad=0.012,rounding_size=0.012",
        transform=figure.transFigure,
        facecolor="#fff6ef" if highlight else PALE,
        edgecolor="#f0d8c8" if highlight else "#e4eaf0",
        linewidth=0.8,
        zorder=-1,
    )
    figure.patches.append(card)
    figure.text(left + 0.018, bottom + 0.066, value, fontsize=23, fontweight="bold",
                color=ACCENT if highlight else INK, ha="left", va="center")
    figure.text(left + 0.018, bottom + 0.027, caption, fontsize=10.5,
                color=MUTED, ha="left", va="center")


def build_slide():
    cases = load_results()
    skipped = []
    energy_reduction = []
    for group in ORDER:
        baseline = cases[group]["baseline"]
        predicated = cases[group]["predicated"]
        baseline_mac = int(baseline["executed_mac"])
        predicated_mac = int(predicated["executed_mac"])
        baseline_energy = float(baseline["estimated_energy_units"])
        predicated_energy = float(predicated["estimated_energy_units"])
        skipped.append((baseline_mac - predicated_mac) / baseline_mac * 100.0)
        energy_reduction.append((baseline_energy - predicated_energy) / baseline_energy * 100.0)

    figure = plt.figure(figsize=(13.333, 7.5), facecolor="white")
    figure.text(0.055, 0.955, "PIM LANE PREDICATION", fontsize=9, fontweight="bold",
                color=BLUE, ha="left", va="top")
    figure.text(0.055, 0.915, "Predication cuts MAC work, not simulated cycles",
                fontsize=22, fontweight="bold", color=INK, ha="left", va="top")
    figure.text(0.055, 0.875,
                "Same CSR-generated input per pair · Baseline PIM vs. PIM + lane predication",
                fontsize=11, color=MUTED, ha="left", va="top")

    card_width = 0.282
    card_gap = 0.023
    add_card(figure, 0.055, card_width, "6 / 6", "cases with identical baseline/predicated cycles")
    add_card(figure, 0.055 + card_width + card_gap, card_width,
             f"{sum(skipped) / len(skipped):.1f}%", "mean executed MACs skipped", True)
    add_card(figure, 0.055 + 2 * (card_width + card_gap), card_width,
             f"{sum(energy_reduction) / len(energy_reduction):.1f}%",
             "mean estimated compute-energy reduction")

    axis_bottom = 0.24
    axis_height = 0.38
    axis = figure.add_axes([0.315, axis_bottom, 0.515, axis_height])
    axis.set_facecolor("white")
    positions = list(range(len(ORDER)))
    bars = axis.barh(positions, skipped, height=0.48, color=ACCENT, edgecolor="none", zorder=3)
    axis.set_yticks(positions, [LABELS[group] for group in ORDER], color=INK, fontsize=10.5)
    axis.invert_yaxis()
    axis.set_xlim(95, 100)
    axis.xaxis.set_major_locator(MultipleLocator(1))
    axis.xaxis.set_major_formatter(PercentFormatter(xmax=100, decimals=0))
    axis.set_xlabel("Executed MACs skipped vs. baseline (zoomed to 95–100%)",
                    fontsize=10.5, color=MUTED, labelpad=10)
    axis.set_title("SELECTED WORKLOADS", loc="left", fontsize=10, fontweight="bold",
                   color=MUTED, pad=15)
    axis.grid(axis="x", color=GRID, linewidth=0.8, zorder=0)
    axis.spines[["top", "right", "left"]].set_visible(False)
    axis.spines["bottom"].set_color(GRID)
    axis.tick_params(axis="y", length=0, pad=12)
    axis.tick_params(axis="x", colors=MUTED, labelsize=9.5)

    right_x = 0.865
    figure.text(right_x, 0.655, "EST. ENERGY\nCHANGE", fontsize=9, fontweight="bold",
                color=MUTED, ha="left", va="top", linespacing=1.2)
    for y, group, bar, reduction in zip(positions, ORDER, bars, energy_reduction):
        bar_width = bar.get_width()
        if skipped[y] >= 99.4:
            axis.text(bar_width - 0.08, y, f"{skipped[y]:.2f}%", va="center", ha="right",
                      fontsize=9.5, fontweight="bold", color="white")
        else:
            axis.text(bar_width + 0.08, y, f"{skipped[y]:.2f}%", va="center", ha="left",
                      fontsize=10, fontweight="bold", color=ACCENT)
        row_y = axis_bottom + axis_height * (1 - (y + 0.5) / len(ORDER))
        figure.text(right_x, row_y, f"−{reduction:.1f}%", fontsize=12,
                    color=BLUE, ha="left", va="center", fontweight="bold")

    figure.text(0.055, 0.067,
                "Cycles are identical within every pair: lane skipping is not modeled as a latency reduction.",
                fontsize=10, color=INK, ha="left", va="center", fontweight="bold")
    figure.text(0.055, 0.035,
                "Energy is an estimate (1.0 unit/MAC + 0.1/check), not measured power. CSR is expanded to FP16 tiles; counts include padding.",
                fontsize=8.5, color=MUTED, ha="left", va="center")
    figure.savefig(OUTPUT, dpi=180, facecolor="white")
    plt.close(figure)
    print(f"Created {OUTPUT}")


if __name__ == "__main__":
    build_slide()