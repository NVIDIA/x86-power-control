#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# SPDX-FileCopyrightText: Copyright OpenBMC Authors

"""Run production VR admission and dispatch methods with hardware stubs.

Run: CXX=c++ python3 test/vr_shutdown_admission_test.py
Use --source-ref <ref> to check an unmodified baseline (expected to fail).
This checks control flow, not real GPIOs, timer scheduling or the full daemon.
"""

import argparse
import os
import subprocess
import tempfile
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument(
    "--source-ref", help="Git ref to exercise instead of worktree"
)
args = parser.parse_args()
repo = Path(__file__).resolve().parents[1]


def source(path):
    if args.source_ref:
        return subprocess.check_output(
            ["git", "show", args.source_ref + ":" + path], cwd=repo, text=True
        )
    return (repo / path).read_text()


def extract(text, signature):
    start = text.index(signature)
    end = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


header = source("src/power_control_base.hpp")
vr_header = source("src/vr_power_control.hpp")
vr = source("src/vr_power_control.cpp")
enums = "\n".join(
    extract(header, "enum class " + name) + ";"
    for name in ["Event", "PowerAction", "PowerState"]
)
# Use the actual declaration, including its default argument. Baseline code
# has the original one-argument signature, so it compiles without rewriting.
start = vr_header.index("    void handleShutdownRequest(")
declaration = vr_header[start : vr_header.index(";", start) + 1]
methods = "\n".join(
    extract(vr, "void VRPowerControl::" + name + "(")
    for name in [
        "handlePowerStateOn",
        "handleShutdownRequest",
        "handlePowerCycleWhenOff",
        "handleForceOffDuringGracefulCpuShutdownOkWait",
        "handleWaitForCPUShutdownOk",
        "abortGracefulWarmReboot",
    ]
)
code = r"""
#include <iostream>
#include <string>
#include <vector>
#include <utility>
namespace lg2 {
template<class... T> void info(T&&...) {}
template<class... T> void error(T&&...) {}
template<class... T> void warning(T&&...) {}
}
ENUMS
struct Line {
    int value = 1;
    explicit operator bool() const { return true; }
    int get_value() const { return value; }
};
struct Signal { Line gpioLine; int polarity = 1; };
struct VRPowerControl {
    PowerAction action = PowerAction::NONE;
    PowerState state = PowerState::on;
    int bootDone = 0, shutdowns = 0, errors = 0;
    int offTransitions = 0, cycleDelays = 0, powerOns = 0;
    int cpuShutdownOkWatchdogTimer = 0;
    bool railsOff = false, forcefulTimer = false;
    bool aborted = false, forcedDown = false;
    Signal signal;
    int getCPUBootDoneState() const { return bootDone; }
    bool isSystemPowerOff() const { return railsOff; }
    void logResourceEvent(const char*, std::vector<std::string>, const char*) {
        ++errors;
    }
    void initiateCPUShutdown(bool forceful) {
        ++shutdowns;
        forcefulTimer = forceful;
        state = PowerState::waitForCPUShutdownOk;
    }
    void setPowerState(PowerState s) { state = s; }
    void setGPIOsForHostStateOn() { aborted = true; }
    void cancelTimer(const char*, int&) {}
    void initiateWaitForHostRebootShutdownOk() {}
    void handleHostInitiatedShutdown() {}
    void transitionToPowerCycleDelay() { ++cycleDelays; }
    void transitionToOffState() { ++offTransitions; }
    void initiateForceWarmReboot() {}
    bool areAllRequiredBoardsShutdownOk() const { return false; }
    void transitionToCPUResetAssertState() {}
    std::string getEventName(Event) const { return "test"; }
    Signal* getSignal(const char*) { return &signal; }
    void handlePowerOnRequest() { ++powerOns; }
    void handleForceWarmRebootDuringGracefulCpuShutdownOkWait() {}
    void handleCPUShutdownOkWatchdogExpiry_ForceOff() { forcedDown = true; }
    void handleCPUShutdownOkWatchdogExpiry_ForceWarmReboot() {}
    void handleCPUShutdownOkWatchdogExpiry_GraceOff() {}
    void handlePowerStateOn(Event);
    DECLARATION
    void handlePowerCycleWhenOff(Event);
    void handleWaitForCPUShutdownOk(Event);
    void handleForceOffDuringGracefulCpuShutdownOkWait();
    void abortGracefulWarmReboot();
};
METHODS
int main() {
    int checks = 0, failures = 0;
    auto check = [&](bool ok, const std::string& name) {
        ++checks;
        if (!ok) { ++failures; std::cout << "FAIL: " << name << '\n'; }
    };
    const std::vector<Event> graceful = {
        Event::gracefulResetRequest, Event::gracefulPowerCycleRequest,
        Event::gracefulPowerOffRequest
    };
    for (int readiness : {0, -1}) {
        for (auto event : graceful) {
            for (auto previous : {PowerAction::NONE,
                                  PowerAction::HOST_INITIATED_REBOOT}) {
                VRPowerControl pc;
                pc.bootDone = readiness; pc.action = previous;
                pc.handlePowerStateOn(event);
                check(pc.action == previous, "rejection preserves prior action");
                check(pc.state == PowerState::on && pc.shutdowns == 0 &&
                      pc.errors == 1, "rejection starts no shutdown");
                pc.handlePowerStateOn(Event::powerOffRequest);
                check(pc.action == PowerAction::FORCE_OFF && pc.forcefulTimer,
                      "force-off after rejected graceful request owns action");
                pc.handleWaitForCPUShutdownOk(
                    Event::cpuShutdownOkWatchdogTimerExpired);
                check(pc.forcedDown && !pc.aborted,
                      "forceful timeout after rejection must not abort reboot");
            }
        }
        VRPowerControl off;
        off.state = PowerState::off; off.bootDone = readiness;
        off.handlePowerCycleWhenOff(Event::gracefulPowerCycleRequest);
        check(off.action == PowerAction::NONE && off.shutdowns == 0 &&
              off.errors == 1, "off-state cycle fallback does not leak action");
    }
    for (const auto& [event, expected] :
         std::vector<std::pair<Event, PowerAction>>{
             {Event::powerOffRequest, PowerAction::FORCE_OFF},
             {Event::gracefulPowerOffRequest, PowerAction::GRACE_OFF},
             {Event::powerCycleRequest, PowerAction::POWER_CYCLE},
             {Event::gracefulPowerCycleRequest, PowerAction::GRACEFUL_POWER_CYCLE},
             {Event::resetRequest, PowerAction::FORCE_WARM_REBOOT},
             {Event::gracefulResetRequest, PowerAction::GRACEFUL_WARM_REBOOT}}) {
        VRPowerControl pc; pc.bootDone = 1;
        pc.handlePowerStateOn(event);
        bool forceful = event == Event::powerOffRequest ||
                        event == Event::powerCycleRequest ||
                        event == Event::resetRequest;
        check(pc.action == expected && pc.shutdowns == 1 && pc.errors == 0,
              "accepted request commits its own action");
        check(pc.forcefulTimer == forceful &&
              pc.state == PowerState::waitForCPUShutdownOk,
              "accepted request keeps shutdown type");
        if (!forceful) {
            pc.handleWaitForCPUShutdownOk(Event::powerOffRequest);
            check(pc.action == PowerAction::FORCE_OFF && pc.forcefulTimer,
                  "accepted graceful wait upgrades to force-off");
            pc.handleWaitForCPUShutdownOk(
                Event::cpuShutdownOkWatchdogTimerExpired);
            check(pc.forcedDown && !pc.aborted,
                  "accepted graceful takeover keeps force-off dispatch");
        }
    }
    for (auto stale : {PowerAction::POWER_CYCLE, PowerAction::GRACEFUL_POWER_CYCLE,
                       PowerAction::FORCE_WARM_REBOOT,
                       PowerAction::GRACEFUL_WARM_REBOOT}) {
        VRPowerControl pc; pc.action = stale;
        pc.handlePowerStateOn(Event::powerOffRequest);
        check(pc.action == PowerAction::FORCE_OFF,
              "direct force-off replaces unrelated composite action");
        pc.handleWaitForCPUShutdownOk(Event::cpuShutdownOkWatchdogTimerExpired);
        check(pc.forcedDown && !pc.aborted,
              "direct force-off timeout uses force-off dispatch");
        VRPowerControl gracefulOff; gracefulOff.bootDone = 1;
        gracefulOff.action = stale;
        gracefulOff.handlePowerStateOn(Event::gracefulPowerOffRequest);
        check(gracefulOff.action == PowerAction::GRACE_OFF,
              "direct graceful off replaces unrelated composite action");
    }
    for (bool forceful : {false, true}) {
        auto event = forceful ? Event::powerCycleRequest
                              : Event::gracefulPowerCycleRequest;
        auto expected = forceful ? PowerAction::POWER_CYCLE
                                 : PowerAction::GRACEFUL_POWER_CYCLE;
        VRPowerControl fallback; fallback.bootDone = 1;
        fallback.state = PowerState::off;
        fallback.handlePowerCycleWhenOff(event);
        check(fallback.action == expected && fallback.shutdowns == 1 &&
              fallback.forcefulTimer == forceful,
              "off-state cycle fallback preserves explicit operation");
        VRPowerControl alreadyOff; alreadyOff.signal.gpioLine.value = 0;
        alreadyOff.state = PowerState::off;
        alreadyOff.handlePowerCycleWhenOff(event);
        check(alreadyOff.action == expected && alreadyOff.powerOns == 1 &&
              alreadyOff.shutdowns == 0, "off-state cycle powers on normally");
        VRPowerControl missedOff; missedOff.bootDone = 1;
        missedOff.railsOff = true;
        missedOff.handlePowerStateOn(event);
        check(missedOff.action == expected && missedOff.cycleDelays == 1 &&
              missedOff.shutdowns == 0,
              "already-off rails retain power-cycle delay behavior");
    }
    std::cout << checks << " checks, " << failures << " failures\n";
    return failures ? 1 : 0;
}
"""
code = code.replace("ENUMS", enums).replace("DECLARATION", declaration)
code = code.replace("METHODS", methods)
with tempfile.TemporaryDirectory(prefix="vr-shutdown-admission-") as tmp:
    out = Path(tmp)
    cpp = out / "admission.cpp"
    cpp.write_text(code)
    subprocess.run(
        [
            os.environ.get("CXX", "c++"),
            "-std=c++23",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-fsanitize=undefined",
            "-g",
            str(cpp),
            "-o",
            str(out / "admission"),
        ],
        check=True,
    )
    result = subprocess.run([str(out / "admission")]).returncode
raise SystemExit(result)
