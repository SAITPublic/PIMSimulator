/***************************************************************************************************
 * Reproducible host-side sparse matrix/vector multiplication benchmarks.
 *
 * These tests use the existing HBM path only.  They establish a pre-PIM memory-system baseline;
 * PIMSimulator does not model host CPU instructions or caches, so cycles reported here are memory
 * service cycles rather than complete CPU execution time.
 **************************************************************************************************/

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "MultiChannelMemorySystem.h"
#include "gtest/gtest.h"
#include "tests/PIMKernel.h"

using namespace DRAMSim;

namespace
{

struct CsrMatrix
{
    uint32_t rows;
    uint32_t cols;
    std::vector<uint32_t> row_ptr;
    std::vector<uint32_t> col_idx;
    std::vector<float> values;
};

struct BenchmarkSpec
{
    std::string group;
    std::string name;
    uint32_t rows;
    uint32_t cols;
    std::string pattern;
    uint32_t nnz_per_row;
    std::string format;
    std::string system_config;
    uint32_t block_size;
    uint32_t seed;
};

struct TrafficPlan
{
    std::vector<uint64_t> packed_stream_bytes;
    std::vector<uint32_t> input_columns;
    uint64_t stored_entries = 0;
};

struct BenchmarkResult
{
    uint64_t cycles = 0;
    uint64_t reads = 0;
    uint64_t writes = 0;
    uint64_t active_channels = 0;
    uint64_t max_channel_transactions = 0;
    double average_channel_transactions = 0.0;
    double channel_imbalance = 0.0;
    uint64_t energy = 0;
    uint64_t stored_entries = 0;
};

uint64_t hash64(uint64_t value)
{
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31);
}

uint32_t envUnsigned(const char* name, uint32_t default_value)
{
    const char* value = std::getenv(name);
    return value == nullptr ? default_value : static_cast<uint32_t>(std::stoul(value));
}

std::string envString(const char* name, const std::string& default_value)
{
    const char* value = std::getenv(name);
    return value == nullptr ? default_value : value;
}

BenchmarkSpec specFromEnvironment()
{
    return {envString("SPMV_GROUP", "smoke"),
            envString("SPMV_NAME", "default"),
            envUnsigned("SPMV_ROWS", 256),
            envUnsigned("SPMV_COLS", 256),
            envString("SPMV_PATTERN", "uniform"),
            envUnsigned("SPMV_NNZ_PER_ROW", 8),
            envString("SPMV_FORMAT", "csr"),
            envString("SPMV_SYSTEM_CONFIG", "system_hbm.ini"),
            envUnsigned("SPMV_BLOCK_SIZE", 4),
            envUnsigned("SPMV_SEED", 570)};
}

uint32_t entriesInRow(const BenchmarkSpec& spec, uint32_t row)
{
    if (spec.pattern == "moderate_skew")
    {
        const uint32_t limit = std::max(2U, 2 * spec.nnz_per_row);
        return 1 + hash64(spec.seed + row) % limit;
    }
    if (spec.pattern == "heavy_skew" || spec.pattern == "social_proxy")
    {
        return row % 32 == 0 ? std::min(spec.cols, 16 * spec.nnz_per_row)
                             : std::max(1U, spec.nnz_per_row / 2);
    }
    if (spec.pattern == "road_proxy")
    {
        return 2 + hash64(spec.seed + row) % std::max(1U, spec.nnz_per_row - 1);
    }
    return std::min(spec.cols, spec.nnz_per_row);
}

uint32_t candidateColumn(const BenchmarkSpec& spec, uint32_t row, uint32_t entry,
                         uint32_t attempt, uint32_t row_entries)
{
    if (spec.pattern == "banded" || spec.pattern == "sequential" ||
        spec.pattern == "road_proxy")
    {
        const int64_t offset = static_cast<int64_t>(entry) - row_entries / 2;
        return static_cast<uint32_t>((static_cast<int64_t>(row) + offset + spec.cols) % spec.cols);
    }
    if (spec.pattern == "block" || spec.pattern == "circuit_proxy")
    {
        constexpr uint32_t locality_block = 32;
        const uint32_t block_start = (row / locality_block) * locality_block;
        if (spec.pattern == "circuit_proxy" && entry % 5 == 0)
        {
            return hash64(spec.seed + row * 131ULL + entry + attempt) % spec.cols;
        }
        return (block_start + entry + attempt) % spec.cols;
    }
    if (spec.pattern == "hotset" || spec.pattern == "social_proxy")
    {
        const uint32_t hot_columns = std::min(spec.cols, std::max(16U, spec.cols / 16));
        return hash64(spec.seed + row * 131ULL + entry * 17ULL + attempt) % hot_columns;
    }
    return hash64(spec.seed + row * 0x10001ULL + entry * 131ULL + attempt) % spec.cols;
}

CsrMatrix makeMatrix(const BenchmarkSpec& spec)
{
    CsrMatrix matrix{spec.rows, spec.cols, {0}, {}, {}};
    for (uint32_t row = 0; row < spec.rows; ++row)
    {
        const uint32_t row_entries = std::min(spec.cols, entriesInRow(spec, row));
        std::vector<uint32_t> columns;
        columns.reserve(row_entries);
        for (uint32_t entry = 0; entry < row_entries; ++entry)
        {
            uint32_t attempt = 0;
            uint32_t column = 0;
            do
            {
                column = candidateColumn(spec, row, entry, attempt++, row_entries);
            } while (std::find(columns.begin(), columns.end(), column) != columns.end());
            columns.push_back(column);
        }

        for (uint32_t entry = 0; entry < columns.size(); ++entry)
        {
            matrix.col_idx.push_back(columns[entry]);
            matrix.values.push_back(static_cast<float>((row + entry + spec.seed) % 17 + 1) / 17.0F);
        }
        matrix.row_ptr.push_back(static_cast<uint32_t>(matrix.col_idx.size()));
    }
    return matrix;
}

std::vector<float> spmvCsr(const CsrMatrix& matrix, const std::vector<float>& input)
{
    std::vector<float> output(matrix.rows, 0.0F);
    for (uint32_t row = 0; row < matrix.rows; ++row)
    {
        for (uint32_t index = matrix.row_ptr[row]; index < matrix.row_ptr[row + 1]; ++index)
        {
            output[row] += matrix.values[index] * input[matrix.col_idx[index]];
        }
    }
    return output;
}

std::vector<float> spmvDenseReference(const CsrMatrix& matrix, const std::vector<float>& input)
{
    std::vector<float> dense(static_cast<size_t>(matrix.rows) * matrix.cols, 0.0F);
    for (uint32_t row = 0; row < matrix.rows; ++row)
    {
        for (uint32_t index = matrix.row_ptr[row]; index < matrix.row_ptr[row + 1]; ++index)
        {
            dense[static_cast<size_t>(row) * matrix.cols + matrix.col_idx[index]] =
                matrix.values[index];
        }
    }

    std::vector<float> output(matrix.rows, 0.0F);
    for (uint32_t row = 0; row < matrix.rows; ++row)
    {
        for (uint32_t col = 0; col < matrix.cols; ++col)
        {
            output[row] += dense[static_cast<size_t>(row) * matrix.cols + col] * input[col];
        }
    }
    return output;
}

TrafficPlan makeTrafficPlan(const CsrMatrix& matrix, const BenchmarkSpec& spec)
{
    TrafficPlan plan;
    const uint64_t nnz = matrix.values.size();

    if (spec.format == "csr")
    {
        plan.packed_stream_bytes = {(matrix.rows + 1ULL) * sizeof(uint32_t),
                                    nnz * sizeof(uint32_t), nnz * sizeof(float)};
        plan.input_columns = matrix.col_idx;
        plan.stored_entries = nnz;
    }
    else if (spec.format == "coo")
    {
        plan.packed_stream_bytes = {nnz * sizeof(uint32_t), nnz * sizeof(uint32_t),
                                    nnz * sizeof(float)};
        plan.input_columns = matrix.col_idx;
        plan.stored_entries = nnz;
    }
    else if (spec.format == "ell")
    {
        uint64_t max_row_entries = 0;
        for (uint32_t row = 0; row < matrix.rows; ++row)
        {
            max_row_entries = std::max<uint64_t>(
                max_row_entries, matrix.row_ptr[row + 1] - matrix.row_ptr[row]);
        }
        plan.stored_entries = matrix.rows * max_row_entries;
        plan.packed_stream_bytes = {plan.stored_entries * sizeof(uint32_t),
                                    plan.stored_entries * sizeof(float)};
        for (uint32_t row = 0; row < matrix.rows; ++row)
        {
            const uint32_t begin = matrix.row_ptr[row];
            const uint32_t end = matrix.row_ptr[row + 1];
            for (uint64_t slot = 0; slot < max_row_entries; ++slot)
            {
                plan.input_columns.push_back(slot < end - begin ? matrix.col_idx[begin + slot] : 0);
            }
        }
    }
    else if (spec.format == "bcsr")
    {
        const uint32_t block = std::max(1U, spec.block_size);
        const uint32_t block_rows = (matrix.rows + block - 1) / block;
        uint64_t blocks = 0;
        for (uint32_t block_row = 0; block_row < block_rows; ++block_row)
        {
            std::set<uint32_t> block_columns;
            const uint32_t row_end = std::min(matrix.rows, (block_row + 1) * block);
            for (uint32_t row = block_row * block; row < row_end; ++row)
            {
                for (uint32_t index = matrix.row_ptr[row]; index < matrix.row_ptr[row + 1]; ++index)
                {
                    block_columns.insert(matrix.col_idx[index] / block);
                }
            }
            blocks += block_columns.size();
            for (uint32_t block_col : block_columns)
            {
                for (uint32_t row_in_block = 0; row_in_block < block; ++row_in_block)
                {
                    for (uint32_t col_in_block = 0; col_in_block < block; ++col_in_block)
                    {
                        plan.input_columns.push_back(
                            std::min(matrix.cols - 1, block_col * block + col_in_block));
                    }
                }
            }
        }
        plan.stored_entries = blocks * block * block;
        plan.packed_stream_bytes = {(block_rows + 1ULL) * sizeof(uint32_t),
                                    blocks * sizeof(uint32_t),
                                    plan.stored_entries * sizeof(float)};
    }
    else
    {
        throw std::invalid_argument("Unsupported sparse format: " + spec.format);
    }
    return plan;
}

uint64_t alignUp(uint64_t address, uint64_t alignment)
{
    return ((address + alignment - 1) / alignment) * alignment;
}

void addPackedTraffic(const std::shared_ptr<MultiChannelMemorySystem>& memory, bool is_write,
                      uint64_t base_address, uint64_t size_in_bytes, uint64_t burst_bytes,
                      BurstType* data)
{
    for (uint64_t offset = 0; offset < size_in_bytes; offset += burst_bytes)
    {
        ASSERT_TRUE(memory->addTransaction(is_write, base_address + offset, data));
    }
}

BenchmarkResult runMemoryBenchmark(const CsrMatrix& matrix, const BenchmarkSpec& spec)
{
    const TrafficPlan plan = makeTrafficPlan(matrix, spec);
    auto memory = std::make_shared<MultiChannelMemorySystem>(
        "ini/HBM2_samsung_2M_16B_x64.ini", spec.system_config, ".", spec.name, 256 * 64);
    const uint64_t burst_bytes =
        getConfigParam(UINT, "JEDEC_DATA_BUS_BITS") * getConfigParam(UINT, "BL") / 8;

    BurstType data;
    uint64_t next_base = 0;
    for (uint64_t stream_bytes : plan.packed_stream_bytes)
    {
        next_base = alignUp(next_base, burst_bytes);
        addPackedTraffic(memory, false, next_base, stream_bytes, burst_bytes, &data);
        next_base += stream_bytes;
    }

    const uint64_t input_base = alignUp(next_base, burst_bytes);
    for (uint32_t col : plan.input_columns)
    {
        const uint64_t input_offset = static_cast<uint64_t>(col) * sizeof(float);
        const uint64_t input_burst = (input_offset / burst_bytes) * burst_bytes;
        EXPECT_TRUE(memory->addTransaction(false, input_base + input_burst, &data));
    }

    const uint64_t output_base = alignUp(input_base + matrix.cols * sizeof(float), burst_bytes);
    addPackedTraffic(memory, true, output_base, matrix.rows * sizeof(float), burst_bytes, &data);

    BenchmarkResult result;
    result.stored_entries = plan.stored_entries;
    while (memory->hasPendingTransactions())
    {
        memory->update();
        ++result.cycles;
    }

    for (auto* channel : memory->channels)
    {
        const uint64_t channel_reads = channel->memoryController->totalReads;
        const uint64_t channel_writes = channel->memoryController->totalWrites;
        const uint64_t channel_transactions = channel_reads + channel_writes;
        result.reads += channel_reads;
        result.writes += channel_writes;
        result.active_channels += channel_transactions > 0;
        result.max_channel_transactions =
            std::max(result.max_channel_transactions, channel_transactions);
        for (uint64_t value : channel->memoryController->burstEnergy)
        {
            result.energy += value;
        }
        for (uint64_t value : channel->memoryController->actpreEnergy)
        {
            result.energy += value;
        }
    }
    result.average_channel_transactions =
        static_cast<double>(result.reads + result.writes) / memory->channels.size();
    result.channel_imbalance = result.average_channel_transactions == 0.0
                                   ? 0.0
                                   : result.max_channel_transactions /
                                         result.average_channel_transactions;
    return result;
}

void printResult(const CsrMatrix& matrix, const BenchmarkSpec& spec,
                 const BenchmarkResult& result)
{
    const double density = static_cast<double>(matrix.values.size()) /
                           (static_cast<double>(matrix.rows) * matrix.cols);
    std::cout << "SPMV_RESULT,"
              << spec.group << ',' << spec.name << ',' << spec.pattern << ',' << spec.format << ','
              << spec.system_config << ',' << matrix.rows << ',' << matrix.cols << ','
              << matrix.values.size() << ',' << density << ',' << result.stored_entries << ','
              << result.cycles << ',' << result.reads << ',' << result.writes << ','
              << result.active_channels << ',' << result.max_channel_transactions << ','
              << result.average_channel_transactions << ',' << result.channel_imbalance << ','
              << result.energy << std::endl;
}

TEST(SparseMatrixBaseline, csr_spmv_correctness)
{
    const BenchmarkSpec spec{"smoke", "csr_correctness", 256, 256, "uniform", 8,
                             "csr", "system_hbm.ini", 4, 570};
    const CsrMatrix matrix = makeMatrix(spec);
    std::vector<float> input(matrix.cols);
    for (uint32_t col = 0; col < matrix.cols; ++col)
    {
        input[col] = static_cast<float>(static_cast<int>(col % 13) - 6) / 7.0F;
    }

    const std::vector<float> expected = spmvDenseReference(matrix, input);
    const std::vector<float> actual = spmvCsr(matrix, input);
    ASSERT_EQ(actual.size(), expected.size());
    for (uint32_t row = 0; row < matrix.rows; ++row)
    {
        EXPECT_NEAR(actual[row], expected[row], 1.0e-5F);
    }

    const BenchmarkResult result = runMemoryBenchmark(matrix, spec);
    printResult(matrix, spec, result);
    EXPECT_GT(result.cycles, 0U);
    EXPECT_GT(result.reads, 0U);
    EXPECT_GT(result.writes, 0U);
}

TEST(SparseMatrixBenchmark, configured_case)
{
    const BenchmarkSpec spec = specFromEnvironment();
    ASSERT_GT(spec.rows, 0U);
    ASSERT_GT(spec.cols, 0U);
    ASSERT_GT(spec.nnz_per_row, 0U);

    const CsrMatrix matrix = makeMatrix(spec);
    ASSERT_EQ(matrix.row_ptr.size(), matrix.rows + 1ULL);
    ASSERT_EQ(matrix.col_idx.size(), matrix.values.size());
    ASSERT_LE(matrix.values.size(), static_cast<uint64_t>(matrix.rows) * matrix.cols);

    const BenchmarkResult result = runMemoryBenchmark(matrix, spec);
    printResult(matrix, spec, result);
    EXPECT_GT(result.cycles, 0U);
    EXPECT_GT(result.reads, 0U);
    EXPECT_GT(result.writes, 0U);
}

TEST(SparseMatrixPIM, host_gathered_csr_single_row)
{
    const BenchmarkSpec spec{"smoke", "host_gathered_csr", 1, 64, "uniform", 20,
                             "csr", "system_hbm_1ch.ini", 4, 570};
    CsrMatrix matrix = makeMatrix(spec);
    std::vector<float> input(matrix.cols);
    for (uint32_t col = 0; col < matrix.cols; ++col)
        input[col] = convertH2F(convertF2H(static_cast<float>(static_cast<int>(col % 13) - 6) / 7.0F));

    auto memory = std::make_shared<MultiChannelMemorySystem>(
        "ini/HBM2_samsung_2M_16B_x64.ini", "system_hbm_1ch.ini", ".", "example_app", 256);
    const uint64_t row_base = 0x100000;
    const uint64_t index_base = 0x100020;
    const uint64_t value_base = 0x100080;
    const uint64_t input_base = 0x100100;
    const uint64_t burst_bytes = 32;
    std::vector<BurstType> row_data(1);
    std::vector<BurstType> index_data((matrix.col_idx.size() + 7) / 8);
    std::vector<BurstType> value_data((matrix.values.size() + 15) / 16);
    std::vector<BurstType> input_data((input.size() + 15) / 16);
    row_data[0].u32Data_[0] = matrix.row_ptr[0];
    row_data[0].u32Data_[1] = matrix.row_ptr[1];
    for (size_t index = 0; index < matrix.col_idx.size(); ++index)
    {
        index_data[index / 8].u32Data_[index % 8] = matrix.col_idx[index];
        fp16 value = convertF2H(matrix.values[index]);
        matrix.values[index] = convertH2F(value);
        value_data[index / 16].fp16Data_[index % 16] = value;
    }
    for (size_t col = 0; col < input.size(); ++col)
        input_data[col / 16].fp16Data_[col % 16] = convertF2H(input[col]);

    auto transfer = [&](bool write, uint64_t base, std::vector<BurstType>& data) {
        for (size_t index = 0; index < data.size(); ++index)
            EXPECT_TRUE(memory->addTransaction(write, base + index * burst_bytes, &data[index]));
    };
    auto drain = [&]() {
        uint64_t cycles = 0;
        while (memory->hasPendingTransactions())
        {
            memory->update();
            ++cycles;
        }
        return cycles;
    };
    transfer(true, row_base, row_data);
    transfer(true, index_base, index_data);
    transfer(true, value_base, value_data);
    transfer(true, input_base, input_data);
    const uint64_t setup_cycles = drain();
    const uint64_t initial_reads = memory->channels[0]->memoryController->totalReads;

    std::vector<BurstType> row_read(1);
    transfer(false, row_base, row_read);
    uint64_t gather_cycles = drain();
    ASSERT_EQ(row_read[0].u32Data_[0], 0U);
    ASSERT_EQ(row_read[0].u32Data_[1], matrix.values.size());
    std::vector<BurstType> index_read(index_data.size());
    std::vector<BurstType> value_read(value_data.size());
    transfer(false, index_base, index_read);
    transfer(false, value_base, value_read);
    gather_cycles += drain();
    std::vector<BurstType> gathered_reads(matrix.values.size());
    for (size_t index = 0; index < matrix.values.size(); ++index)
    {
        uint32_t col = index_read[index / 8].u32Data_[index % 8];
        ASSERT_LT(col, input.size());
        EXPECT_TRUE(memory->addTransaction(false, input_base + (col / 16) * burst_bytes,
                                           &gathered_reads[index]));
    }
    gather_cycles += drain();
    const uint64_t gather_reads = memory->channels[0]->memoryController->totalReads - initial_reads;
    EXPECT_EQ(gather_reads, 1 + index_read.size() + value_read.size() + gathered_reads.size());

    NumpyBurstType weights;
    NumpyBurstType gathered_input;
    weights.bShape = {64, 16};
    weights.bData.resize(64 * 16);
    gathered_input.bShape = {1, 16};
    gathered_input.bData.resize(16);
    for (uint32_t index = matrix.row_ptr[0]; index < matrix.row_ptr[1]; ++index)
    {
        uint32_t col = index_read[index / 8].u32Data_[index % 8];
        EXPECT_EQ(col, matrix.col_idx[index]);
        EXPECT_FLOAT_EQ(convertH2F(value_read[index / 16].fp16Data_[index % 16]),
                        matrix.values[index]);
        EXPECT_FLOAT_EQ(convertH2F(gathered_reads[index].fp16Data_[col % 16]), input[col]);
        weights.bData[index / FP16_LANE_COUNT].fp16Data_[index % FP16_LANE_COUNT] =
            value_read[index / 16].fp16Data_[index % 16];
        gathered_input.bData[index / FP16_LANE_COUNT].fp16Data_[index % FP16_LANE_COUNT] =
            gathered_reads[index].fp16Data_[col % 16];
    }
    const float expected = spmvCsr(matrix, input)[0];

    PIMKernel kernel(memory, 1, 1);
    PIMBlock::setPredicationEnabled(true);
    std::vector<BurstType> results(64);
    kernel.preloadGemv(&weights);
    kernel.executeGemv(&weights, &gathered_input, false);
    unsigned result_col = kernel.getResultColGemv(weights.bShape[1], 64);
    kernel.readResult(results.data(), pimBankType::ODD_BANK, 64, 0, 0, result_col);
    kernel.runPIM();

    float actual = convertH2F(results[0].fp16ReduceSum());
    MacCounters counters = PIMBlock::getMacCounters();
    EXPECT_NEAR(actual, expected, 0.02F);
    EXPECT_GT(counters.useful_mac, 0U);
    EXPECT_EQ(counters.wasted_mac, 0U);
    std::cout << "CSR_HOST_GATHER_PIM_RESULT,nnz=" << matrix.values.size()
              << ",result=" << actual << ",reference=" << expected
              << ",setup_write_cycles=" << setup_cycles << ",csr_gather_cycles=" << gather_cycles
              << ",pim_cycles=" << kernel.getCycle()
              << ",csr_gather_reads=" << gather_reads
              << ",executed_mac=" << counters.total_mac
              << std::endl;
    PIMBlock::setPredicationEnabled(false);
}

TEST(SparseMatrixPIM, csr_gemv_baseline_and_predication)
{
    const BenchmarkSpec spec = specFromEnvironment();
    ASSERT_GT(spec.rows, 0U);
    ASSERT_GT(spec.cols, 0U);
    ASSERT_GT(spec.nnz_per_row, 0U);
    ASSERT_EQ(spec.format, "csr");
    std::ifstream system_config(spec.system_config);
    ASSERT_TRUE(system_config.is_open()) << spec.system_config;
    uint32_t num_channels = 0;
    std::string config_line;
    while (std::getline(system_config, config_line))
    {
        if (config_line.find("NUM_CHANS=") == 0)
        {
            num_channels = std::stoul(config_line.substr(config_line.find('=') + 1));
            break;
        }
    }
    ASSERT_GT(num_channels, 0U) << "NUM_CHANS missing from " << spec.system_config;

    CsrMatrix matrix = makeMatrix(spec);
    const uint32_t output_tile_rows = num_channels * 8 * 8;
    const uint32_t padded_rows = ((matrix.rows - 1) / output_tile_rows + 1) * output_tile_rows;
    const uint32_t padded_cols = ((matrix.cols - 1) / 256 + 1) * 256;
    NumpyBurstType weights;
    NumpyBurstType input_bursts;
    weights.bShape = {padded_rows, padded_cols / FP16_LANE_COUNT};
    weights.bData.resize(static_cast<size_t>(padded_rows) * (padded_cols / FP16_LANE_COUNT));
    input_bursts.bShape = {1, padded_cols / FP16_LANE_COUNT};
    input_bursts.bData.resize(padded_cols / FP16_LANE_COUNT);

    std::vector<float> input(matrix.cols);
    for (uint32_t col = 0; col < matrix.cols; ++col)
    {
        fp16 value = convertF2H(static_cast<float>(static_cast<int>(col % 13) - 6) / 7.0F);
        input[col] = convertH2F(value);
        input_bursts.bData[col / FP16_LANE_COUNT].fp16Data_[col % FP16_LANE_COUNT] = value;
    }
    for (uint32_t row = 0; row < matrix.rows; ++row)
    {
        for (uint32_t index = matrix.row_ptr[row]; index < matrix.row_ptr[row + 1]; ++index)
        {
            uint32_t col = matrix.col_idx[index];
            fp16 value = convertF2H(matrix.values[index]);
            matrix.values[index] = convertH2F(value);
            weights.bData[row * weights.bShape[1] + col / FP16_LANE_COUNT]
                .fp16Data_[col % FP16_LANE_COUNT] = value;
        }
    }
    const std::vector<float> expected = spmvCsr(matrix, input);
    std::vector<float> baseline(matrix.rows);
    uint64_t baseline_cycles = 0;
    MacCounters baseline_counters;

    for (bool predicated : {false, true})
    {
        auto memory = std::make_shared<MultiChannelMemorySystem>(
            "ini/HBM2_samsung_2M_16B_x64.ini", spec.system_config, ".", "example_app",
            256 * 64 * 2);
        PIMKernel kernel(memory, num_channels, 1);
        PIMBlock::setPredicationEnabled(predicated);
        std::vector<BurstType> results(padded_rows);
        kernel.preloadGemv(&weights);
        kernel.executeGemv(&weights, &input_bursts, false);
        unsigned result_col = kernel.getResultColGemv(weights.bShape[1], padded_rows);
        kernel.readResult(results.data(), pimBankType::ODD_BANK, padded_rows, 0, 0, result_col);
        kernel.runPIM();
        MacCounters counters = PIMBlock::getMacCounters();

        EXPECT_EQ(counters.useful_mac + counters.wasted_mac, counters.total_mac);
        EXPECT_GT(counters.useful_mac, 0U);
        for (uint32_t row = 0; row < matrix.rows; ++row)
        {
            float actual = convertH2F(results[row].fp16ReduceSum());
            EXPECT_NEAR(actual, expected[row], 0.02F) << "row " << row;
            if (predicated)
                EXPECT_FLOAT_EQ(actual, baseline[row]) << "row " << row;
            else
                baseline[row] = actual;
        }

         std::cout << "SPMV_PIM_RESULT," << spec.group << ',' << spec.name << ',' << spec.pattern
                << ',' << spec.seed << ',' << matrix.rows << ',' << matrix.cols << ','
                << matrix.values.size() << ','
                << static_cast<double>(matrix.values.size()) /
                    (static_cast<double>(matrix.rows) * matrix.cols)
                << ',' << padded_rows << ',' << padded_cols << ',' << num_channels << ','
                << (predicated ? "predicated" : "baseline") << ',' << kernel.getCycle() << ','
                << counters.useful_mac << ',' << counters.wasted_mac << ',' << counters.total_mac
                << ',' << counters.predication_checks << ','
                << static_cast<double>(counters.total_mac) +
                    static_cast<double>(counters.predication_checks) * 0.1
                << std::endl;

        if (predicated)
        {
            EXPECT_EQ(counters.useful_mac, baseline_counters.useful_mac);
            EXPECT_LT(counters.total_mac, baseline_counters.total_mac);
            EXPECT_EQ(counters.predication_checks, baseline_counters.total_mac);
            EXPECT_EQ(kernel.getCycle(), baseline_cycles);
            std::cout << "SPMV_PIM_CYCLES,baseline=" << baseline_cycles
                      << ",predicated=" << kernel.getCycle() << std::endl;
        }
        else
        {
            baseline_counters = counters;
            baseline_cycles = kernel.getCycle();
            EXPECT_GE(counters.wasted_mac, 0U);
        }
    }
    PIMBlock::setPredicationEnabled(false);
}

}  // namespace
