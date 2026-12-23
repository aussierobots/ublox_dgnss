// Copyright 2026 AORA Solutions
// SPDX-License-Identifier: Apache-2.0
#include <cstring>
#include <sstream>
#include "ublox_dgnss_node/ubx/nav/ubx_nav_status.hpp"

int main()
{
  // Exercise the wire payload, including every combination of reserved bits.
  ubx::ch_t bytes[16] = {};
  for (unsigned i = 0; i < 256; ++i) {
    bytes[6] = bytes[7] = i;
    const ubx::nav::status::NavStatusPayload p(bytes, sizeof(bytes));
    if (p.fixStat.diffCorr() != bool(i & 1) || p.fixStat.carrSolnValid() != bool(i & 2) ||
      p.fixStat.mapMatching() != i / 64 || p.flags2.psmState() != i % 4 ||
      p.flags2.spoofDetState() != (i / 8) % 4 || p.flags2.carrSoln() != i / 64)
    {
      return 1;
    }
  }
  return 0;
}
