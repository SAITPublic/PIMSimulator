import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter


ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"
SOURCE = RESULTS / "pim-density-size-pattern-sweep.csv"


def load_density_cases():
    cases = {}
    with SOURCE.open(newline="", encoding="utf-8") as source:
        for row in csv.DictReader(source):
            if row["group"] != "density":
                continue
            case = cases.setdefault(row["name"], {})
            case[row["mode"]] = row

    for name, modes in cases.items():
        if set(modes) != {"baseline", "predicated"}:
            raise ValueError(f"Missing or unexpected mode for {name}")
        for key in ("rows", "cols", "nnz", "padded_rows", "padded_cols"):
            if modes["baseline"][key] != modes["predicated"][key]:
                raise ValueError(f"Mismatched {key} for {name}")

    return sorted(
        cases.values(),
        key=lambda case: int(case["baseline"]["nnz"])
        / (int(case["baseline"]["rows"]) * int(case["baseline"]["cols"])),
    )


def plot_metric(cases, metric, ylabel, title, filename, logarithmic=False):
    positions = [
        100 * int(case["baseline"]["nnz"])
        / (int(case["baseline"]["rows"]) * int(case["baseline"]["cols"]))
        for case in cases
    ]
    labels = [f"{density:.3f}%" for density in positions]
    figure, axis = plt.subplots(figsize=(11, 6), layout="constrained")

    for mode, label, color in (
        ("baseline", "Baseline PIM", "#205d81"),
        ("predicated", "PIM + lane predication", "#d2673f"),
    ):
        values = [float(case[mode][metric]) for case in cases]
        axis.plot(positions, values, marker="o", linewidth=2.5, markersize=7,
                  label=label, color=color)

    if logarithmic:
        axis.set_yscale("log")
        axis.yaxis.set_major_formatter(FuncFormatter(lambda value, _: f"{value:,.0f}"))
        axis.set_ylim(top=max(float(case["baseline"][metric]) for case in cases) * 3)
    else:
        axis.set_ylim(bottom=0, top=max(float(case["baseline"][metric]) for case in cases) * 1.35)
        axis.yaxis.set_major_formatter(FuncFormatter(lambda value, _: f"{value / 1e6:g}M"))

    axis.set_xscale("log")
    axis.set_xticks(positions, labels)
    axis.set_xlabel("Matrix density (nonzero entries / original matrix elements; log scale)\n"
                    "1024 x 1024 CSR expanded to FP16; padded to 4096 x 1024; seed 570")
    axis.set_ylabel(ylabel)
    axis.set_title(title, fontsize=15, fontweight="bold", loc="left", pad=15)
    axis.grid(axis="y", alpha=0.25)
    axis.spines[["top", "right"]].set_visible(False)
    axis.legend(frameon=False, loc="upper left")
    figure.savefig(RESULTS / filename, dpi=180, bbox_inches="tight")
    plt.close(figure)


def main():
    cases = load_density_cases()
    if not cases:
        raise ValueError("No density cases in benchmark CSV")
    plot_metric(cases, "executed_mac", "Executed MAC operations (log scale)",
                "Executed MACs by matrix density", "density-executed-macs.png", True)
    plot_metric(cases, "estimated_energy_units", "Estimated compute energy (arbitrary units)",
                "Estimated compute energy by matrix density", "density-compute-energy.png")
    print(f"Created two graphs from {len(cases)} density cases in {RESULTS}")


if __name__ == "__main__":
    main()