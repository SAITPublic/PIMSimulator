import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter


ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"
SOURCE = RESULTS / "pim-slide-cases.csv"
ORDER = [
    "moderate_skew",
    "heavy_skew",
    "uniform_1ch",
    "uniform_64ch",
    "uniform_rows",
    "uneven_rows",
]
LABELS = {
    "moderate_skew": "Moderate skew",
    "heavy_skew": "Heavy skew",
    "uniform_1ch": "Uniform sparsity · 1 channel",
    "uniform_64ch": "Uniform sparsity · 64 channels",
    "uniform_rows": "Uniform row lengths",
    "uneven_rows": "Uneven row lengths · road proxy",
}
COLORS = {"baseline": "#bf4b40", "predicated": "#237a91"}


def load_cases():
    cases = {}
    with SOURCE.open(newline="", encoding="utf-8") as source:
        for row in csv.DictReader(source):
            cases.setdefault(row["group"], {})[row["mode"]] = row

    if set(cases) != set(ORDER):
        raise ValueError(f"Expected six slide categories; found {sorted(cases)}")
    for group, modes in cases.items():
        if set(modes) != {"baseline", "predicated"}:
            raise ValueError(f"Missing comparison mode for {group}")
        if modes["baseline"]["cycles"] != modes["predicated"]["cycles"]:
            raise ValueError(f"Baseline/predicated cycle mismatch in {group}")
    return cases


def compact(value):
    value = float(value)
    if value >= 1_000_000:
        return f"{value / 1_000_000:.0f}M"
    if value >= 1_000:
        return f"{value / 1_000:.0f}k"
    return f"{value:.0f}"


def plot_metric(cases, metric, title, subtitle, x_label, filename):
    figure, axis = plt.subplots(figsize=(13.33, 7.5))
    figure.subplots_adjust(left=0.30, right=0.97, top=0.78, bottom=0.15)
    figure.patch.set_facecolor("#ffffff")
    axis.set_facecolor("#f5f7f8")
    y_positions = list(range(len(ORDER)))
    offsets = {"baseline": -0.13, "predicated": 0.13}
    y_labels = []

    for y, group in zip(y_positions, ORDER):
        baseline = float(cases[group]["baseline"][metric])
        predicated = float(cases[group]["predicated"][metric])
        cycles = int(cases[group]["baseline"]["cycles"])
        y_labels.append(f"{LABELS[group]}  ·  {cycles:,} cycles")
        axis.plot([baseline, predicated], [y, y], color="#a8b1b8", linewidth=1.6, zorder=1)

        for mode, value in (("baseline", baseline), ("predicated", predicated)):
            point_y = y + offsets[mode]
            axis.scatter(value, point_y, s=90, color=COLORS[mode], zorder=3,
                         label={"baseline": "Baseline PIM", "predicated": "PIM + lane predication"}[mode]
                         if y == 0 else None)
            axis.annotate(compact(value), (value, point_y), xytext=(7, 0),
                          textcoords="offset points", va="center", fontsize=9,
                          color=COLORS[mode], fontweight="bold")

    axis.set_xscale("log")
    axis.set_xlim(300, max(float(row[metric]) for modes in cases.values()
                            for row in modes.values()) * 3)
    axis.set_xticks([1_000, 10_000, 100_000, 1_000_000, 10_000_000])
    axis.xaxis.set_major_formatter(FuncFormatter(lambda value, _: compact(value)))
    axis.set_yticks(y_positions, y_labels)
    axis.invert_yaxis()
    axis.set_xlabel(x_label, fontsize=11, labelpad=12)
    figure.text(0.06, 0.955, title, ha="left", va="top", fontsize=21,
                fontweight="bold", color="#172b3a")
    figure.text(0.06, 0.905, subtitle, ha="left", va="top", fontsize=10.5,
                color="#52616b")
    axis.grid(axis="x", which="major", alpha=0.25)
    axis.grid(axis="x", which="minor", alpha=0.1)
    axis.spines[["top", "right", "left"]].set_visible(False)
    axis.tick_params(axis="y", length=0, pad=12, labelsize=10)
    axis.tick_params(axis="x", labelsize=10)
    handles, legend_labels = axis.get_legend_handles_labels()
    figure.legend(handles, legend_labels, frameon=False, loc="upper right",
                  bbox_to_anchor=(0.96, 0.88), ncol=2, fontsize=10)
    figure.savefig(RESULTS / filename, dpi=180, facecolor=figure.get_facecolor())
    plt.close(figure)


def main():
    cases = load_cases()
    padding_note = "CSR expanded to FP16 dense tiles; MAC and energy counts include padding."
    plot_metric(cases, "executed_mac", "Executed MAC operations",
                f"Lane predication skips zero-valued lanes · {padding_note}",
                "Executed MACs (log scale)", "slide-six-cases-executed-macs.png")
    plot_metric(cases, "estimated_energy_units", "Estimated compute energy",
                "1.0 unit per executed MAC + 0.1 per lane check · estimate, not measured power",
                "Estimated energy (arbitrary units, log scale)",
                "slide-six-cases-estimated-energy.png")
    print(f"Created slide graphs from {len(cases)} categories in {RESULTS}")


if __name__ == "__main__":
    main()