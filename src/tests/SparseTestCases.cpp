#include "gtest/gtest.h"

#include <iomanip>
#include <iostream>

#include "Burst.h"
#include "PIMBlock.h"

using namespace DRAMSim;

namespace
{
NumpyBurstType makeSparseInput()
{
    NumpyBurstType input;
    BurstType bursts[4];
    for (BurstType& burst : bursts)
    {
        for (int lane = 0; lane < FP16_LANE_COUNT; lane++)
            burst.fp16Data_[lane] = convertF2H(static_cast<float>(lane + 1));
    }
    input.copyBurst(bursts, 4);
    return input;
}
}

TEST(SparseWorkload, GeneratesExactRandomSparsity)
{
    const float sparsities[] = {0.0f, 0.25f, 0.5f, 0.75f, 0.9f};

    for (float sparsity : sparsities)
    {
        NumpyBurstType input = makeSparseInput();
        input.applyRandomSparsity(sparsity, 570);

        size_t total_lanes = input.bData.size() * FP16_LANE_COUNT;
        size_t expected_active = total_lanes - static_cast<size_t>(total_lanes * sparsity + 0.5f);
        EXPECT_EQ(input.countActiveLanes(), expected_active);

        for (size_t burst_index = 0; burst_index < input.bData.size(); burst_index++)
        {
            for (int lane = 0; lane < FP16_LANE_COUNT; lane++)
            {
                bool active = (input.laneMasks[burst_index] & (1u << lane)) != 0;
                EXPECT_EQ(active, input.bData[burst_index].fp16Data_[lane] != convertF2H(0.0f));
            }
        }
    }
}

TEST(SparseWorkload, UsesDeterministicSeed)
{
    NumpyBurstType first = makeSparseInput();
    NumpyBurstType second = makeSparseInput();

    first.applyRandomSparsity(0.5f, 570);
    second.applyRandomSparsity(0.5f, 570);

    EXPECT_EQ(first.laneMasks, second.laneMasks);
    for (size_t index = 0; index < first.bData.size(); index++)
        EXPECT_EQ(first.bData[index], second.bData[index]);
}

TEST(SparseWorkload, CountsUsefulAndWastedMacLanes)
{
    PIMBlock block(FP16);
    BurstType destination;
    BurstType source0;
    BurstType source1;
    for (int lane = 0; lane < FP16_LANE_COUNT; lane++)
    {
        source0.fp16Data_[lane] = convertF2H(lane < 4 ? 0.0f : 1.0f);
        source1.fp16Data_[lane] = convertF2H(1.0f);
    }

    PIMBlock::resetMacCounters();
    block.mac(destination, source0, source1);
    MacCounters counters = PIMBlock::getMacCounters();

    EXPECT_EQ(counters.total_mac, 16);
    EXPECT_EQ(counters.useful_mac, 12);
    EXPECT_EQ(counters.wasted_mac, 4);
    EXPECT_EQ(counters.active_lanes, 12);
    EXPECT_EQ(counters.inactive_lanes, 4);
    EXPECT_EQ(counters.useful_mac + counters.wasted_mac, counters.total_mac);
}

TEST(SparseWorkload, PredicatedMacPreservesResult)
{
    PIMBlock block(FP16);
    BurstType baseline;
    BurstType predicated;
    BurstType source0;
    BurstType source1;
    for (int lane = 0; lane < FP16_LANE_COUNT; lane++)
    {
        baseline.fp16Data_[lane] = convertF2H(10.0f);
        predicated.fp16Data_[lane] = convertF2H(10.0f);
        source0.fp16Data_[lane] = convertF2H(lane < 4 ? 0.0f : 2.0f);
        source1.fp16Data_[lane] = convertF2H(3.0f);
    }

    PIMBlock::setPredicationEnabled(false);
    block.mac(baseline, source0, source1);
    PIMBlock::setPredicationEnabled(true);
    block.mac(predicated, source0, source1);

    EXPECT_EQ(baseline, predicated);
    PIMBlock::setPredicationEnabled(false);
}

TEST(SparseWorkload, ExplicitMaskSkipsInactiveLanes)
{
    PIMBlock block(FP16);
    BurstType destination;
    BurstType source0;
    BurstType source1;
    for (int lane = 0; lane < FP16_LANE_COUNT; lane++)
    {
        destination.fp16Data_[lane] = convertF2H(10.0f);
        source0.fp16Data_[lane] = convertF2H(2.0f);
        source1.fp16Data_[lane] = convertF2H(3.0f);
    }

    PIMBlock::setPredicationEnabled(true);
    block.mac(destination, source0, source1, static_cast<LaneMask>(0xfff0));

    for (int lane = 0; lane < FP16_LANE_COUNT; lane++)
    {
        float expected = lane < 4 ? 10.0f : 16.0f;
        EXPECT_FLOAT_EQ(convertH2F(destination.fp16Data_[lane]), expected);
    }
    PIMBlock::setPredicationEnabled(false);
}

TEST(SparseWorkload, PrintsSparsityExperimentTable)
{
    constexpr double mac_energy = 1.0;
    constexpr double predication_energy = 0.1;
    const int sparsities[] = {0, 25, 50, 75, 90};
    BurstType source0;
    BurstType source1;
    PIMBlock block(FP16);

    for (int lane = 0; lane < FP16_LANE_COUNT; lane++)
    {
        source0.fp16Data_[lane] = convertF2H(1.0f);
        source1.fp16Data_[lane] = convertF2H(1.0f);
    }

    cout << endl << "Sparsity Experiment (lane-level timing model)" << endl;
    cout << "sparsity mode       useful_mac wasted_mac cycles estimated_energy" << endl;

    for (int sparsity : sparsities)
    {
        int inactive_lanes = static_cast<int>(FP16_LANE_COUNT * sparsity / 100.0f + 0.5f);
        LaneMask lane_mask = ALL_FP16_LANES;
        for (int lane = 0; lane < inactive_lanes; lane++)
        {
            lane_mask &= static_cast<LaneMask>(~(1u << lane));
            source0.fp16Data_[lane] = convertF2H(0.0f);
        }
        for (int lane = inactive_lanes; lane < FP16_LANE_COUNT; lane++)
            source0.fp16Data_[lane] = convertF2H(1.0f);

        for (bool predicated : {false, true})
        {
            BurstType destination;
            PIMBlock::resetMacCounters();
            PIMBlock::setPredicationEnabled(predicated);
            block.mac(destination, source0, source1, predicated ? lane_mask : ALL_FP16_LANES);
            MacCounters counters = PIMBlock::getMacCounters();

            double estimated_energy = static_cast<double>(counters.total_mac) * mac_energy +
                                      static_cast<double>(counters.predication_checks) *
                                          predication_energy;
            cout << setw(3) << sparsity << "% " << (predicated ? "predicated" : "baseline ")
                 << setw(13) << counters.useful_mac << setw(12) << counters.wasted_mac
                 << setw(7) << 1 << setw(17) << fixed << setprecision(1) << estimated_energy
                 << endl;
        }
    }
    PIMBlock::setPredicationEnabled(false);
}