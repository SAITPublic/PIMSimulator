import csv
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator, PercentFormatter


ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"
SOURCE = RESULTS / "eric-main-lane-baseline.csv"
MODEL_CSV = RESULTS / "hbm-30case-energy-model.csv"
SLIDE_PNG = RESULTS / "hbm-30case-estimated-energy-slide.png"

PRESENTATION_GROUPS = [
    "moderate_skew",
    "heavy_skew",
    "uniform_1ch",
    "uniform_64ch",
    "uniform_rows",
    "uneven_rows",
]
PRESENTATION_LABELS = {
    "moderate_skew": "Moderate skew",
    "heavy_skew": "Heavy skew",
    "uniform_1ch": "Uniform sparsity · 1 channel",
    "uniform_64ch": "Uniform sparsity · 64 channels",
    "uniform_rows": "Uniform row lengths",
    "uneven_rows": "Uneven row lengths · road proxy",
}
BASELINE = "#bf4b40"
PREDICATED = "#237a91"
INK = "#172b3a"
MUTED = "#617487"
GRID = "#d8e0e7"


def channel_count(config_path):
    config_file = ROOT / config_path
    if config_file.is_file():
        with config_file.open(encoding="utf-8") as source:
            for line in source:
                match = re.match(r"\s*NUM_CHANS\s*=\s*(\d+)", line)
                if match:
                    return int(match.group(1))
    match = re.search(r"(\d+)ch", config_path)
    if match:
        return int(match.group(1))
    raise ValueError(f"Cannot determine NUM_CHANS from {config_path}")


def load_and_model_cases():
    rows = []
    with SOURCE.open(newline="", encoding="utf-8") as source:
        for case in csv.DictReader(source):
            channels = channel_count(case["system_config"])
            matrix_rows = int(case["rows"])
            matrix_cols = int(case["cols"])
            nnz = int(case["nnz"])

            # Eight PIM blocks each expose eight output GRF rows; GRF_A has
            # eight 16-lane FP16 bursts per input tile.
            output_tile_rows = channels * 8 * 8
            input_tile_cols = 8 * 16
            padded_rows = ((matrix_rows + output_tile_rows - 1) // output_tile_rows) * output_tile_rows
            padded_cols = ((matrix_cols + input_tile_cols - 1) // input_tile_cols) * input_tile_cols
            dense_candidate_macs = padded_rows * padded_cols
            if nnz > dense_candidate_macs:
                raise ValueError(f"nnz exceeds padded dense MACs for {case['name']}")

            baseline_energy = float(dense_candidate_macs)
            predicated_energy = float(nnz) + dense_candidate_macs * 0.1
            if case["name"] in {"moderate_skew", "format_csr", "format_coo", "format_ell"}:
                presentation_group = "moderate_skew"
            elif case["name"] in {"heavy_skew", "social_network_proxy"}:
                presentation_group = "heavy_skew"
            elif case["name"] == "channels_1":
                presentation_group = "uniform_1ch"
            elif case["name"] == "channels_64":
                presentation_group = "uniform_64ch"
            elif case["name"] == "road_network_proxy":
                presentation_group = "uneven_rows"
            else:
                presentation_group = "uniform_rows"
            row = {
                "group": case["group"],
                "presentation_group": presentation_group,
                "name": case["name"],
                "pattern": case["pattern"],
                "system_config": case["system_config"],
                "rows": matrix_rows,
                "cols": matrix_cols,
                "nnz": nnz,
                "density": nnz / (matrix_rows * matrix_cols),
                "hbm_cycles": int(case["cycles"]),
                "channels": channels,
                "padded_rows": padded_rows,
                "padded_cols": padded_cols,
                "baseline_candidate_macs": dense_candidate_macs,
                "predicated_useful_macs": nnz,
                "skipped_macs": dense_candidate_macs - nnz,
                "baseline_estimated_energy": baseline_energy,
                "predicated_estimated_energy": predicated_energy,
                "predicated_energy_pct_of_baseline": predicated_energy / baseline_energy * 100.0,
            }
            rows.append(row)

    if len(rows) != 30:
        raise ValueError(f"Expected 30 HBM cases; found {len(rows)}")
    assigned = {row["presentation_group"] for row in rows}
    if assigned != set(PRESENTATION_GROUPS):
        raise ValueError(f"Expected the six requested groups; found {sorted(assigned)}")
    return sorted(rows, key=lambda row: (PRESENTATION_GROUPS.index(row["presentation_group"]), row["name"]))


def write_model_csv(rows):
    columns = list(rows[0])
    with MODEL_CSV.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def compact(value):
    value = float(value)
    if value >= 1_000_000:
        return f"{value / 1_000_000:.1f}M"
    if value >= 1_000:
        return f"{value / 1_000:.0f}k"
    return f"{value:.0f}"


def aggregate_groups(rows):
    groups = []
    for presentation_group in PRESENTATION_GROUPS:
        members = [row for row in rows if row["presentation_group"] == presentation_group]
        if not members:
            raise ValueError(f"No HBM cases assigned to {presentation_group}")
        groups.append({
            "group": presentation_group,
            "count": len(members),
            "baseline_energy_pct": 100.0,
            "predicated_energy_pct": sum(
                row["predicated_energy_pct_of_baseline"]
                if "predicated_energy_pct_of_baseline" in row
                else row["predicated_estimated_energy"] / row["baseline_estimated_energy"] * 100.0
                for row in members
            ) / len(members),
            "mean_skipped_macs": sum(row["skipped_macs"] for row in members) / len(members),
        })
    return groups


def write_group_csv(groups):
    path = RESULTS / "hbm-30case-six-group-summary.csv"
    with path.open("w", newline="", encoding="utf-8") as output:
        columns = ["group", "case_count", "baseline_energy_pct", "predicated_energy_pct",
                   "mean_skipped_macs_per_case"]
        writer = csv.DictWriter(output, fieldnames=columns)
        writer.writeheader()
        for group in groups:
            writer.writerow({
                "group": group["group"],
                "case_count": group["count"],
                "baseline_energy_pct": group["baseline_energy_pct"],
                "predicated_energy_pct": group["predicated_energy_pct"],
                "mean_skipped_macs_per_case": group["mean_skipped_macs"],
            })


def build_slide(groups):
    figure, axis = plt.subplots(figsize=(13.333, 7.5))
    figure.patch.set_facecolor("white")
    axis.set_facecolor("#f5f7f8")
    figure.subplots_adjust(left=0.30, right=0.72, top=0.82, bottom=0.12)

    figure.text(0.045, 0.962, "HBM WORKLOADS  /  30 CASES  /  6 GROUPS", fontsize=9,
                fontweight="bold", color="#2777bf", ha="left", va="top")
    figure.text(0.045, 0.925, "Estimated compute energy by workload group", fontsize=21,
                fontweight="bold", color=INK, ha="left", va="top")
    figure.text(0.045, 0.886,
                "Baseline dense MAC vs. lane predication · mean per-case energy, baseline = 100%",
                fontsize=10, color=MUTED, ha="left", va="top")

    y_positions = list(range(len(groups)))
    offsets = {"baseline": -0.15, "predicated": 0.15}
    for y, group in zip(y_positions, groups):
        axis.barh(y + offsets["baseline"], group["baseline_energy_pct"], height=0.20, left=0,
                  color=BASELINE, edgecolor="none", zorder=2,
                  label="Baseline dense-MAC model" if y == 0 else None)
        axis.barh(y + offsets["predicated"], group["predicated_energy_pct"],
                  height=0.20, left=0, color=PREDICATED, edgecolor="none", zorder=3,
                  label="Predicated model" if y == 0 else None)

    axis.set_xlim(0, 112)
    axis.set_ylim(len(groups) - 0.5, -0.5)
    axis.xaxis.set_major_locator(MultipleLocator(20))
    axis.xaxis.set_major_formatter(PercentFormatter(xmax=100, decimals=0))
    axis.set_yticks(y_positions, [f"{PRESENTATION_LABELS[group['group']]}  (n={group['count']})"
                                  for group in groups])
    axis.set_xlabel("Estimated compute energy (% of same-case baseline)", fontsize=9.5,
                    color=MUTED, labelpad=8)
    axis.grid(axis="x", color=GRID, linewidth=0.7, zorder=0)
    axis.spines[["top", "right", "left"]].set_visible(False)
    axis.spines["bottom"].set_color(GRID)
    axis.tick_params(axis="y", length=0, pad=5, labelsize=6.9, colors=INK)
    axis.tick_params(axis="x", labelsize=8, colors=MUTED)

    legend_handles, legend_labels = axis.get_legend_handles_labels()
    figure.legend(legend_handles, legend_labels, frameon=False, loc="upper right",
                  bbox_to_anchor=(0.72, 0.89), ncol=1, fontsize=8.5)
    figure.text(0.86, 0.84, "AVG MACs SKIPPED / CASE", fontsize=7.5, fontweight="bold", color=MUTED,
                ha="left", va="center")
    for y, group in zip(y_positions, groups):
        row_y = 0.12 + 0.70 * (1 - (y + 0.5) / len(groups))
        figure.text(0.86, row_y, compact(group["mean_skipped_macs"]), fontsize=9,
                    color=PREDICATED, fontweight="bold", ha="left", va="center")

    figure.text(0.045, 0.048,
                "All 30 source cases are HBM traffic benchmarks, not 30 PIM executions; the source CSV has no measured power.",
                fontsize=8, color=INK, fontweight="bold", ha="left", va="center")
    figure.text(0.045, 0.025,
                "Model: baseline = padded dense MACs; predicated = nnz + 0.1 × candidate lane checks. Assumes each nnz is useful; skipped MACs are estimates.",
                fontsize=7.2, color=MUTED, ha="left", va="center")
    figure.savefig(SLIDE_PNG, dpi=180, facecolor="white")
    plt.close(figure)


def main():
    rows = load_and_model_cases()
    write_model_csv(rows)
    groups = aggregate_groups(rows)
    write_group_csv(groups)
    build_slide(groups)
    print(f"Created a six-group summary of all {len(rows)} HBM cases: {SLIDE_PNG}")


if __name__ == "__main__":
    main()
