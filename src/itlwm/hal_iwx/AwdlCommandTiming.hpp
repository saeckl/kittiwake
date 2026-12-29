// SPDX-License-Identifier: GPL-2.0
// How long the firmware commands of the AWDL path take, kept without any address.
// Holds the list of command steps, the sample of one finished command, and CommandTiming:
// the step that runs now and its deadline of 100 ms, the last result, the first failure
// while arming and the last while closing, a count per step, the longest sleep per second
// and how long the command path was held busy. It is part of the coverage state in
// AwdlCoverage.hpp; AwdlTxOwner.hpp takes its hold limit from it.
#pragma once
#include <stdint.h>

namespace awdl_session {
enum CommandStep : unsigned {
    NoCommand, MacAdd, LinkAdd, LinkBind, LinkActivate, StationAdd, QueueAdd, SessionAdd,
    MacRemove, LinkRemove, LinkUnbind, LinkDeactivate, StationRemove, QueueRemove, SessionRemove,
    PsfTx, MifTx, DeclineTx, Flush, Drain, DataTx, PeerBa // AWDL peer station and BAID commands.
};
struct CommandSample {
    unsigned step = 0, id = 0, error = 0;
    uint64_t us = 0;
};
struct CommandTiming {
    static constexpr uint64_t limit = 100000000;
    unsigned step = 0, id = 0, busyStep = 0;
    uint64_t start = 0, deadline = 0, busyStart = 0, busyUs = 0, busyMax = 0;
    unsigned busyMaxStep = 0, busySkips = 0, commandSkips = 0;
    CommandSample last{}, failure{}, closeFailure{};
    uint64_t bucket = 0, longest = 0, previous = 0;
    uint64_t sleptNs = 0;
    unsigned counts[
        PeerBa+1
    ]{};
    struct Second { uint64_t second, maxUs; } seconds[128]{};
    CommandSample armFailure{};
    void fail(unsigned error, uint64_t now, bool closing) {
        failure = {step,id,error,(now-start)/1000};
        if (closing) closeFailure = failure;
        else if (!armFailure.error) armFailure = failure;
    }
    void begin(unsigned operation, unsigned opcode, uint64_t now, bool bounded) {
        sleptNs = 0;
        step = operation;
        id = opcode;
        start = now;
        deadline = bounded ? now+limit : 0;
    }
    void record(unsigned operation, unsigned opcode, unsigned error, uint64_t ns, uint64_t /* now */, bool closing) {
        last = {operation,opcode,error,ns/1000};
        ++counts[operation];
        if (error) {
            failure = last;
            if (closing) closeFailure = last;
            else if (!armFailure.error) armFailure = last;
        }
    }
    void recordSleep(uint64_t now) {
        const auto second = now/1000000000;
        if (bucket != second) {
            previous = bucket+1 == second ? longest : 0;
            bucket = second;
            longest = 0;
        }
        const uint64_t us = sleptNs/1000;
        if (us > longest) longest = us;
        seconds[second%128] = {second,longest};
    }
    int finish(int error, uint64_t now, bool closing, int timeout) {
        if (deadline && now >= deadline && !error) error = timeout;
        record(step,id,error,now-start,now,closing);
        recordSleep(now);
        step = NoCommand;
        deadline = 0;
        return error;
    }
    void hold(unsigned operation, uint64_t now) {
        if (busyStep && !operation) {
            busyUs = (now-busyStart)/1000;
            if (busyUs > busyMax) { busyMax = busyUs; busyMaxStep = busyStep; }
        }
        busyStart = now;
        busyStep = operation;
    }
};
}
