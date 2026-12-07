/***************************************************************************************************
 * Copyright (C) 2021 Samsung Electronics Co. LTD
 *
 * This software is a property of Samsung Electronics.
 * No part of this software, either material or conceptual may be copied or distributed,
 * transmitted, transcribed, stored in a retrieval system, or translated into any human
 * or computer language in any form by any means,electronic, mechanical, manual or otherwise,
 * or disclosed to third parties without the express written permission of Samsung Electronics.
 * (Use of the Software is restricted to non-commercial, personal or academic, research purpose
 * only)
 **************************************************************************************************/

#ifndef __PIM_BLOCK_HPP__
#define __PIM_BLOCK_HPP__

#include <cmath>
#include <cstring>
#include <iostream>
#include <string>

#include "Burst.h"
#include "SystemConfiguration.h"

using namespace std;

namespace DRAMSim
{
struct MacCounters
{
    uint64_t total_mac = 0;
    uint64_t useful_mac = 0;
    uint64_t wasted_mac = 0;
    uint64_t active_lanes = 0;
    uint64_t inactive_lanes = 0;
    uint64_t predication_checks = 0;
};

class PIMBlock
{
  public:
    PIMBlock()
    {
        pimPrecision_ = PIMConfiguration::getPIMPrecision();
    }
    PIMBlock(const PIMPrecision& pimPrecision) : pimPrecision_(pimPrecision) {}

    static void resetMacCounters();
    static MacCounters getMacCounters();
    static void setPredicationEnabled(bool enabled);
    static bool isPredicationEnabled();

    BurstType srf;
    BurstType grfA[8];  // FIXME: hard coding shcha
    BurstType grfB[8];
    BurstType mOut;
    BurstType aOut;

    void add(BurstType& dstBst, BurstType& src0Bst, BurstType& src1Bst);
    void mac(BurstType& dstBst, BurstType& src0Bst, BurstType& src1Bst);
    void mac(BurstType& dstBst, BurstType& src0Bst, BurstType& src1Bst, LaneMask lane_mask);
    void mul(BurstType& dstBst, BurstType& src0Bst, BurstType& src1Bst);
    void mad(BurstType& dstBst, BurstType& src0Bst, BurstType& src1Bst, BurstType& src2Bst);

    std::string print();

  private:
    PIMPrecision pimPrecision_;
};

}  // namespace DRAMSim
#endif
