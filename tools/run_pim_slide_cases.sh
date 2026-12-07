#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
result_file="${1:-${repo_root}/results/pim-slide-cases.csv}"
mkdir -p "$(dirname "${result_file}")"

cd "${repo_root}"
scons

printf '%s\n' \
  'group,name,pattern,seed,rows,cols,nnz,density,padded_rows,padded_cols,channels,mode,cycles,useful_mac,wasted_mac,executed_mac,predication_checks,estimated_energy_units' \
  > "${result_file}"

while IFS=, read -r group name rows cols nnz pattern config seed; do
    [[ -z "${group}" ]] && continue
    echo "Running ${group}/${name}" >&2
    run_output="$(
        SPMV_GROUP="${group}" \
        SPMV_NAME="${name}" \
        SPMV_ROWS="${rows}" \
        SPMV_COLS="${cols}" \
        SPMV_NNZ_PER_ROW="${nnz}" \
        SPMV_PATTERN="${pattern}" \
        SPMV_FORMAT=csr \
        SPMV_SYSTEM_CONFIG="${config}" \
        SPMV_SEED="${seed}" \
        ./sim --gtest_filter=SparseMatrixPIM.csr_gemv_baseline_and_predication
    )"
    result_lines="$(printf '%s\n' "${run_output}" | sed -n 's/^SPMV_PIM_RESULT,//p')"
    line_count="$(printf '%s\n' "${result_lines}" | sed '/^$/d' | wc -l | tr -d ' ')"
    if [[ "${line_count}" != 2 ]]; then
        printf '%s\n' "${run_output}" >&2
        echo "Expected baseline and predicated rows for ${name}; got ${line_count}" >&2
        exit 1
    fi
    while IFS= read -r result_line; do
        printf '%s\n' "${result_line}" >> "${result_file}"
    done <<< "${result_lines}"
done <<'CASES'
moderate_skew,moderate_skew,1024,1024,16,moderate_skew,system_hbm.ini,570
heavy_skew,heavy_skew,1024,1024,8,heavy_skew,system_hbm.ini,570
uniform_1ch,channels_1,2048,2048,16,uniform,system_hbm_1ch.ini,570
uniform_64ch,channels_64,2048,2048,16,uniform,system_hbm_64ch.ini,570
uniform_rows,uniform_rows,1024,1024,16,uniform,system_hbm.ini,570
uneven_rows,road_network_proxy,2048,2048,4,road_proxy,system_hbm.ini,570
CASES

echo "Wrote six-category PIM results to ${result_file}"