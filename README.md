# PIMSimulator

## Contents

  [1. Overview](#1-overview)  
  [2. HW Description](#2-hw-description)  
  [3. Setup](#3-setup)  
  [4. Programming Guide](#4-programming-guide)

## 1. Overview

PIMSimulator is a cycle accurate model that Single Instruction, Multiple Data (SIMD) execution units
that uses the bank-level parallelism in PIM Block to boost performance that would have otherwise used
multiple times of bandwidth from simultaneous access of all bank.
The simulator include memory and have embedded within it a PIM block, which consist of programmable
command registers, general purpose register files and execution units.

Based on https://github.com/umd-memsys/DRAMSim2, the simulator includes

* PIM Block:
  * Register files including CRF (for command), GRF (for vector value), SRF (for scalar value)
  * ALU (ADD, MUL, MAC, MAD, MOVE, FILL, NOP, JUMP, EXIT)
* PIM Kernel:
  * Generate a set of memory transactions for enabling PIM operation
* HBM2 support (refer to `ini/HBM2_samsung_2M_16B_x64.ini`)

## 2. HW description

PIM is a HBM stack that is pin compatible with HBM2 and have embedded within it a PIM block

### 2.1 Base Architecture

```C
|--------------|          |--------------|          |--------------|
|              |    (A)   |              |   (B)    |              |
|    HOST      |----------| Controller   |----------|    Memory    |
|              |          |              |          |              |
|--------------|          |--------------|          |--------------|
```

* Each channel is logically independent memory, so it has a dedicated independent controller.
* (A): Read [Addr], Write [Addr]
* (B): Activate, Read, Write, Precharge, Refresh, Activate_pim, ALU_pim, Precharge_pim, READ_pim

#### HBM2

* System Specification: system_hbm.ini
* HBM Specification: ini/HBM2_samsung_2M_16B_x64.ini
  * 1 PIM block per 2 banks, 4 Bank per Bankgroup, 4 Bank group per pseudo channel, 4 pseudo channel per die, 4 die per stack.
  * Prefetch size : 256bit
  * burst length: 4n
  * Pin speed: 2Gbps
  * The simulator supports the pseudo-channel mode only, and we assume that each pseudo-channel is totally independent.

### 2.2 Address mapping

* The address mapping is used when the memory controller decodes the address from host.
* Use Scheme8 addressing mode for PIM functionality.

```C
|<-rank->|<-row->|<-col high->|<-bg->|<-bank->|<-chan->|<-col low->|<-offset ->|
```
* the length of col_low is log(BL * JEDEC_DATA_BUS_BUTS/8), which are 5b both for HBM2
* You can also change the current addressing mode dynamically (Not recommended, though)

```C
// Static Setting in system_*.ini
ADDRESS_MAPPING_SCHEME=Scheme8
```
### 2.3 PIM Block Placement

* BANKS_PER_PIM_BLOCK = NUM_BANKS / NUM_PIM_BLOCKS

#### HBM2 case
```C
|--------|  |--------|
|        |  |        |
| BANK_0 |  | BANK_2 |
|        |  |        |
|--------|  |--------|
|  PB_0  |  |  PB_1  |
|--------|  |--------|
|        |  |        |
| BANK_1 |  | BANK_3 |
|        |  |        |
|--------|  |--------|
```
* A PIM Block (PB) is located per banks.
  * NUM_BANKS = 16, NUM_PIM_BLOCKS = 8


### 2.3 PIM Instruction-Set Architecture
|Type|Command|Description|Result (DST)|Operand (SRC0)|Operand (SRC1)|
|---|---|---|---|---|---|
|Arithmetic|ADD|addition |GRF|GRF, BANK, SRF|GRF, BANK, SRF|
|Arithmetic|MUL|multiplication |GRF|GRF, BANK|GRF, BANK, SRF|
|Arithmetic|MAC|multiply-accumulate |GRF_B|GRF, BANK|GRF, BANK, SRF|
|Arithmetic|MAD|multiply-and-add |GRF|GRF, BANK|GRF, BANK, SRF|
|Data|MOV|load or store data from register to bank|GRF, SRF|GRF, BANK||
|Data|FILL|copy data from bank to register|GRF, BANK|GRF, BANK||
|Control|NOP|do nothing||||
|Control|JUMP|jump instruction||||
|Control|EXIT|exit instruction||||

* Supports RISC-style 32-bit instructions
* Three instructions types
  * 4 Arithmetic: ADD, MUL, MAC, MAD
  * 2 Data transfer: MOV, FILL
  * 3 Control flows: NOP, JUMP, EXIT
* JUMP instruction
  * Zero-cycle static branch: supports only a pre-programmed numbers of iterations
* Operand type:
  * Vector Register (GRF_A, GRF_B)
  * Scalar Register (SRF)
  * Bank Row Buffer
* PIM instructions are stored in the Command Register File (CRF), and memory command triggers a CRF to perform a target instruction
  * each memory command increments the CRF PC
* DRAM commands decide where to retrieve data from DRAM for PIM arithmetic operations

### 2.4 Movement of Data
|Mode|Transaction|PIM Instruction|Operation|
|---|---|---|---|
|SB|Read|-|Normal Memory Read|
|SB|Write|-|Normal Memory Write|
|HAB|Write|-| PIM Write (Host to PIM Register)|
|PIM|-|MOV|read or write from bank to PIM Register|
|PIM|-|FILL|write from bank to PIM Registers|

* SB mode: standard DRAM operation
* HAB mode: Allowing concurrent accesses to multiple banks with a single DRAM command
* PIM mode: Triggers the execution of PIM instructions on the CRF by DRAM Command


## 3. Setup

### 3.1 Prerequisites
* `Scons` tool for compiling PIMSimulator:
```bash
sudo apt install scons
```
* `gtest` for running test cases:
```bash
sudo apt install libgtest-dev
```

### 3.2 Installing
* To Install PIMSimulator:
```bash
# compile
scons
```

### 3.3 Launch a Test Run
* Show a list of test cases
```bash
./sim --gtest_list_tests

# Example
PIMKernelFixture.
  gemv_tree
  gemv
  mul
  add
  relu
MemBandwidthFixture.
  hbm_read_bandwidth
  hbm_write_bandwidth
PIMBenchFixture.
  gemv
  mul
  add
  relu
```

* Test Running
```bash
# Running: functionality test (GEMV)
./sim --gtest_filter=PIMKernelFixture.gemv

# Running: functionality test (MUL)
./sim --gtest_filter=PIMKernelFixture.mul

# Running: performance test (GEMV)
./sim --gtest_filter=PIMBenchFixture.gemv

# Running: performance test (ADD)
./sim --gtest_filter=PIMBenchFixture.add
```

If you want to functionality test for other dimensions, generate a new dimension in `./data`
and add generated dimension to the source of `src/tests/KernelTestCases.cpp`.
Use the gen script in `./data` to generate data of the dimension to be changed.

### 3.4 Configuration

#### Turning on/off verbose mode
* You can select what kinds of log you want to see by modifying system_*.ini

#### Turning on/off data mode
* Data mode
  * build without -DNO_STORAGE option
* No-data mode
  * build with -DNO_STORAGE option
```bash
# build to No-data mode
scons NO_STORAGE=1
```

#### Lane predication timing

Lane predication can be compared with the baseline using the same GEMV benchmark:

```bash
./sim --gtest_filter=PIMBenchFixture.gemv
PIM_LANE_PREDICATION=1 ./sim --gtest_filter=PIMBenchFixture.gemv
```

On the current baseline configuration, both modes produced 13,166 PIM cycles and
the same 2.74054x speed-up. Baseline executed 16,777,216 zero-valued MAC lanes;
predication skipped those lanes, but cycles did not improve because the current
timing model charges DRAM transaction timing and does not model per-lane arithmetic
latency. This is an expected architecture result, not a forced speed-up.

The simple compute-energy estimate uses 1.0 unit per executed MAC and 0.1 unit per
predication check. It is an accounting model only; it does not model circuit-level
power, DRAM energy, leakage, or clock-gating effects.

The single-burst experiment uses contiguous zero lanes, not a random pattern.
Its printed cycle value is a constant and is not a simulator measurement. The
row labeled 90% in the test masks 14 of 16 lanes, or 87.5%:

| Actual sparsity | Mode | Useful MACs | Wasted MACs | Estimated energy |
|---:|:---|---:|---:|---:|
| 0% | Baseline | 16 | 0 | 16.0 |
| 0% | Predicated | 16 | 0 | 17.6 |
| 25% | Baseline | 12 | 4 | 16.0 |
| 25% | Predicated | 12 | 0 | 13.6 |
| 50% | Baseline | 8 | 8 | 16.0 |
| 50% | Predicated | 8 | 0 | 9.6 |
| 75% | Baseline | 4 | 12 | 16.0 |
| 75% | Predicated | 4 | 0 | 5.6 |
| 87.5% | Baseline | 2 | 14 | 16.0 |
| 87.5% | Predicated | 2 | 0 | 3.6 |

#### Sparse CSR input on PIM

The sparse PIM test reuses the deterministic CSR generator from `eric/main` and
runs the same matrix and vector in baseline and predicated modes:

```bash
./sim --gtest_filter=SparseMatrixPIM.csr_gemv_baseline_and_predication
SPMV_NAME=uniform_random SPMV_ROWS=1024 SPMV_COLS=1024 SPMV_NNZ_PER_ROW=16 \
  SPMV_PATTERN=uniform ./sim --gtest_filter=SparseMatrixPIM.csr_gemv_baseline_and_predication
```

The test converts the CSR matrix to dense FP16 weights and pads to the 64-channel
GEMV tile size. It uses `system_hbm_64ch.ini` regardless of `SPMV_SYSTEM_CONFIG`;
`SPMV_FORMAT` must be `csr`. Reported cycles include preload, PIM execution, and
result reads. MAC counters and energy include padded lanes. Predication derives
lane activity from operand values; the separate workload mask is not yet carried
through DRAM into the PIM block. This is not a compressed-CSR PIM implementation.

#### Single-row CSR host-gather prototype

```bash
./sim --gtest_filter=SparseMatrixPIM.host_gathered_csr_single_row
```

This one-channel, one-row test stores the CSR row pointer, indices, FP16 values,
and FP16 input vector in simulated HBM. It reads the CSR data and then issues a
vector burst read for each nonzero, without caching or coalescing repeated reads.
The host decodes indices, gathers and packs values into a padded GEMV tile; the
existing PIM MAC computes the result and the host reduces it. The test compares
the result to the FP16-input CSR reference and checks the actual controller read
count and every gathered value.

The output reports initialization writes, CSR/gather reads, and PIM preload,
execution and readback as separate cycle counts. Host decoding, packing and
reduction time are not simulated. The padded GEMV tile still executes PIM lane
checks, so this is not native compressed-CSR execution inside PIM and is not an
end-to-end CPU-versus-PIM speedup measurement.

#### Six workload categories for presentation

Run the selected teammate workloads in both baseline and predicated PIM modes:

```bash
GTEST_ROOT=/opt/homebrew/opt/googletest bash tools/run_pim_slide_cases.sh
python tools/plot_pim_slide_cases.py
```

The runner records moderate skew, heavy skew, uniform sparsity at 1 and 64
channels, uniform row lengths, and the road-network proxy for uneven row lengths
in `results/pim-slide-cases.csv`. The two slide-ready graphs are
`results/slide-six-cases-executed-macs.png` and
`results/slide-six-cases-estimated-energy.png`.

Build the single-page summary in the same visual style as the team presentation:

```bash
python tools/build_pim_comparison_slide.py
```

This writes `results/pim-predication-comparison-slide.png`.

Predication reduces executed MACs, but cycles stay equal within each baseline /
predicated pair because the timing model still schedules the same memory
transactions and does not model per-lane arithmetic latency. Estimated compute
energy falls under the simple 1.0-unit-per-MAC plus 0.1-unit-per-lane-check
assumption; this is not measured power. Counts include dense-tile row padding,
and the 1-channel and 64-channel cases therefore have different padded MAC
totals.

## 4 Programming Guide
Highly recommend you to refer to `src/tests/*` (especially, `src/tests/PIMKernel.cpp` and `src/tests/PIMBenchTestCases.cpp`)
To attach to host simulator, refer to `src/tests/PIMKernel.cpp`.
You can see commands that request memory transactions to the memory controller for GEMV or Eltwise operations on PIM.
It include a basic PIM procedure for GEMV operation in the `PIMKernel::executeGemv()`,
and also for Eltwise operation (add, mul, relu) in the `PIMKernel::executeEltwise()`

### 4.1 Primitive Function

```C
mem->addTransaction(is_read, address, tag, buffer);
```
* is_read: memory request types between READ('false') and WRITE('true')
* address: address used for memory / PIM transaction
* tag: Used for log or set to barrier. If not used, only three parameters are available,
        as `addTransaction(is_read, address, buffer)`
* buffer : used to verify pim functionality using data. Here, the buffer is at least 256-bit sized container.
If you do not want to use the data buffer, you can use it as below:
    ```C
    BurstType nullBst
    mem->addTransaction(isWrite, addr, &nullBst);
    ```

#### Memory transaction

* read
    ```C
    mem->addTransaction(false, addr, tag, buffer);
    ```
* write
    ```C
    mem->addTransaction(true, addr, tag, buffer);
    ```
Here, the buffer must be at least 256bit size container.

#### PIM transaction

* alu_pim (dataflow is similar to normal write)
    ```C
    mem->addTransaction(true, addr, tag, buffer);
    ```
  * Highly recommend you to refer to simple PIM operations using PIM ISA (`src/tests/PIMCmdGen.h`) and procedures using them(`src/tests/PIMKernel.cpp`)
  * The buffer must contain data to be broadcasted to all pim blocks of a specific channel.
  * In GEMV cacse, the corresponding weight is supplied from specific row, a specific col of multiple banks of a specific memory channel.
    * If each bank in a channel has unique ID, and bank addr in the transaction is BA, the banks satisfying (ID % BANKS_PER_PIM_BLOCK == BA) supply the weight to PIM blocks.
      * if BANKS_PER_PIM_BLOCK == 2, and BA = 0, bank 0,2,4,6,... supply the weight to pim-block 0,1,2,3,..., respectively.
      * if BANKS_PER_PIM_BLOCK == 2, and BA = 1, bank 1,3,5,7,... supply the weight to pim-block 0,1,2,3,..., respectively.
    * As a result, data broadcasted and data from multiple banks of a specific channel are multiplied and accumulated.

* read_pim (dataflow is similar to normal read)
    ```C
    mem->addTransaction(false, addr, tag, buffer);
    ```
   * Read the accumulated partial sum in the pim block. Then reset the buffer.
      * If each pim block in a channel has unique ID, and bank addr in the transaction is BA, the PIM block satisfying (ID == BA) supply partial sums to DQ.
   * Highly recommend to use the address that alu_pim command used at the last

### 4.2 PIM High-level Steps
* The following shows the high level steps of a generic PIM operation.
   * Place data in DRAM
   * Switch to HAB mode
   * Program CRF
   * Enable PIM
   * Execute PIM
   * Disable PIM
   * Switch to SB mode

* A similar procedure at the source level can be found in `src/tests/PIMKernel.cpp`.
```C
    /* Example Code - PIMKernel::executeELtwise() */

    parkIn();
    changePIMMode(dramMode::SB, dramMode::HAB);      // Switch to HAB
    programCrf(pim_cmds);                            // Program CRF
    changePIMMode(dramMode::HAB, dramMode::HAB_PIM); // Enable PIM

    if (ktype == KernelType::ADD || ktype == KernelType::MUL)
        computeAddOrMul(num_tile, input0_row, result_row, input1_row); // Execute PIM
    else if (ktype == KernelType::RELU)
        computeRelu(num_tile, input0_row, result_row);

    changePIMMode(dramMode::HAB_PIM, dramMode::HAB); // Disable PIM
    changePIMMode(dramMode::HAB, dramMode::SB);      // Switch to SB mode
    parkOut();

```

* The other basic operation flow on PIM for GEMV(Matrix Vector multiplication), Element-wise operation are described in the `src/tests/PIMKernel.cpp`.

### Contact
* Shin-haeng Kang (s-h.kang@samsung.com)
* Sanghoon Cha (s.h.cha@samsung.com)
* Seungwoo Seo (sgwoo.seo@samsung.com)
* Jin-seong kim (jseong82.kim@samsung.com)
