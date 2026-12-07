# Draft: Per-Lane Mask Predication for the Initial PIM Simulator

## Purpose

This draft describes the per-lane MAC predication added to the initial PIM
simulator, what the current implementation models, and a conservative next-step
architecture for making lane validity explicit. The feature targets FP16 vector
MAC operations: each 256-bit burst contains sixteen 16-bit lanes, and inactive
lanes should leave their destination accumulator unchanged.

## Design Goals

- Preserve the existing PIM instruction stream and memory-transaction schedule.
- Allow an FP16 MAC to suppress work independently for each of its sixteen lanes.
- Produce exactly the same results as dense MAC for supported finite inputs.
- Keep simulated cycle counts unchanged until lane-level timing is modeled.
- Report executed MACs and mask-check overhead separately from DRAM timing.

## Current Simulator Architecture

The feature is attached to the existing MAC execution path, not to the DRAM
command interface or PIM ISA. `PIMRank` reads the MAC operands and calls
`PIMBlock::mac`. With predication enabled, the default MAC overload builds a
16-bit lane mask by marking a lane inactive when either multiplicand is zero,
then delegates to the lane-mask overload.

```text
DRAM command / CRF instruction
              |
              v
PIMRank reads src0, src1, destination burst
              |
              v
PIMBlock::mac
  - baseline: execute all 16 FP16 lanes
  - predicated: form mask from zero-valued multiplicands
              |
              v
For each active lane: dst[i] = src0[i] * src1[i] + dst[i]
For each inactive lane: retain dst[i]
```

The setting is controlled by `PIM_LANE_PREDICATION` when `PIMKernel` is
constructed (`1` enables it; unset or `0` disables it). Tests may also toggle
the `PIMBlock` setting directly. Predication currently applies to the FP16 MAC
implementation; it does not add predication to ADD, MUL, or MAD.

`LaneMask` is a `uint16_t`, with one bit per FP16 lane. An explicit-mask MAC
overload exists for tests and future integrations, but the main `PIMRank` path
uses the default overload, which infers activity from operand values.

## Sparse-Workload Integration and Current Limits

`NumpyBurstType` can store a lane mask alongside each burst, and its sparsity
helper clears selected values and mask bits. That metadata is not currently
propagated through the memory/CRF execution path to `PIMBlock`. In the CSR GEMV
prototype, the matrix is expanded into a dense, padded FP16 tile; the MAC path
detects zeros in the operands instead. Consequently, this is not compressed-CSR
execution inside PIM, and counts include padded lanes.

The comparison preserves results for the tested finite inputs and keeps the
same DRAM transactions and simulated cycles in both modes. The timing model
does not represent per-lane arithmetic latency, multiplier gating, or reduced
array occupancy, so fewer executed MACs do not currently imply fewer cycles.
The reported compute-energy estimate is an accounting model: 1.0 unit per
executed MAC plus 0.1 unit per lane check. It is not measured power and excludes
DRAM energy, leakage, clock-gating effects, and mask-distribution hardware.

## Proposed Explicit-Mask Data Path

For a fuller sparse-PIM architecture, carry validity metadata with each operand
burst rather than rediscovering sparsity from values at every MAC. A frontend
or sparse loader supplies a 16-bit validity mask for each packed operand. At
issue, the MAC combines operand validity masks lane-wise:

```text
active_mask = src0_valid_mask AND src1_valid_mask
```

The MAC uses each bit as a lane enable: an active lane multiplies and
accumulates; an inactive lane holds its destination. The mask is associated
with the same burst/register index as its operand and remains aligned through
preload, register movement, and CRF execution. A dense operand can use the
all-ones mask. If the simulator keeps value-based zero detection as a fallback,
it should be treated as a distinct mask-source policy, not conflated with
semantic validity metadata.

The first implementation step should preserve current cycle timing and add
tests that feed explicit masks through the real execution path. A later timing
model can represent mask generation/distribution and lane enable effects, with
clearly stated assumptions about whether lane-level gating changes latency,
throughput, or only energy.

## Correctness and Modeling Assumptions

- An inactive lane must not modify its destination accumulator.
- A mask generated from values assumes that a zero multiplicand makes the MAC
  contribution safely skippable. This is not equivalent to IEEE floating-point
  behavior for cases such as zero multiplied by NaN or infinity; workloads using
  those values need an explicit validity mask or a defined relaxed-arithmetic
  contract.
- Explicit validity should describe whether a lane contains a meaningful
  operand, not whether its current numeric value happens to be zero. A valid
  numeric zero is still a zero contribution to ordinary finite MAC, but may
  matter under other operations or floating-point exception semantics.
- Functional counters and energy estimates must not be presented as measured
  timing or physical power.

## Validation Criteria

1. Baseline and predicated outputs match for finite sparse GEMV workloads,
   including nonzero initial accumulators.
2. Explicit masks skip exactly the disabled lanes and preserve their prior
   destination values.
3. Executed-MAC, useful-MAC, wasted-MAC, and mask-check counters are internally
   consistent for both modes.
4. Until a lane timing model is added, baseline and predicated runs retain equal
   simulated cycles and transaction schedules.
5. Tests cover all-active, all-inactive, mixed masks, padded rows/columns, and
   the documented numeric assumptions.

## Relevant Implementation Surfaces

- `src/Burst.h`: FP16 lane count, lane-mask type, and host-side burst mask
  storage/helpers.
- `src/PIMBlock.cpp` and `src/PIMBlock.h`: predication control, mask application,
  MAC behavior, and counters.
- `src/PIMRank.cpp`: CRF MAC dispatch into the PIM block.
- `src/tests/SparseMatrixTestCases.cpp`: baseline/predicated CSR GEMV comparison.
- `README.md`: current run instructions and timing/energy caveats.