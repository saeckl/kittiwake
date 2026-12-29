// SPDX-License-Identifier: GPL-2.0
// How many arms of the transmit path a stretch of time may see. ArmSession
// (AwdlTxOwner.hpp) keeps one Window and asks it for every arm.
//
// The bound keeps a loop of arm, fault and restart from asking the device without end.
// That needs a rate and not a total: a total for one load of the kext would leave the
// path unarmed until the reboot. So eight arms are counted over the ten minutes before
// now (CountPerStretch.hpp).
//
// Troubleshooting. The reader says "ARM CAP REACHED" with the time the next arm is
// taken at. Nothing needs to be done but wait; look at why eight arms ended within ten
// minutes (the restarts and the fault lines).
#ifndef ARM_WINDOW_HPP
#define ARM_WINDOW_HPP
#include "CountPerStretch.hpp"
namespace arm_window {
static constexpr unsigned MostArms = 8;
static constexpr uint64_t StretchUs = 600ull*1000000;
using Window = count_per_stretch::Counter<MostArms, StretchUs>;
}
#endif
