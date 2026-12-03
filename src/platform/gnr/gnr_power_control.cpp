/*
 * SPDX-License-Identifier: Apache-2.0
 * GNR platform: minimal power control (PowerOk, PowerOut, G3Soft sequence).
 */

#include "gnr_power_control.hpp"
#include "../../mctp_send.hpp"

#include <endian.h>

#include <nlohmann/json.hpp>
#include <phosphor-logging/lg2.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <variant>

namespace power_control
{
using Event = PowerControl::Event;

/** NVIDIA vendor-defined MCTP request header (architecture doc 3.1.1). */
struct __attribute__((__packed__)) GlacierVdmHeader
{
    uint8_t iana[4] = {0x00, 0x00, 0x16, 0x47}; // NVIDIA IANA 0x1647
    uint8_t request = 0x80;                     // Rq=1, D=0, instance ID 0
    uint8_t msgType = 0x01;                     // Glacier message family
    uint8_t commandCode;
    uint8_t msgVersion;
};

/** Boot Complete v2 (Glacier FW design doc 4.3.1.3). */
struct __attribute__((__packed__)) BootCompleteV2
{
    GlacierVdmHeader header{.commandCode = 0x02, .msgVersion = 0x02};
    // SLOT_REPORTING_VALID (bit 2) plus BOOT_SLOT (bits 1:0).
    uint8_t bootSlot;
    uint8_t rsvd[2] = {0x00, 0x00};
};

/** Query Boot Status v1 (Glacier FW design doc 4.3.1.6). */
struct __attribute__((__packed__)) QueryBootStatus
{
    GlacierVdmHeader header{.commandCode = 0x05, .msgVersion = 0x01};
};

constexpr std::size_t completionCodeOffset = sizeof(GlacierVdmHeader);
constexpr std::size_t bootStatusSize = 8;
constexpr std::size_t bootStatusOffset = completionCodeOffset + 1;
constexpr std::size_t releaseSlotByteOffset = bootStatusOffset + 1;
constexpr uint8_t releaseSlotMask = 0x03;
constexpr uint8_t releaseSlot0 = 0x01;
constexpr uint8_t releaseSlot1 = 0x02;
constexpr uint8_t slotReportingValid = 0x04;
constexpr uint8_t completionSuccess = 0x00;

/**
 * Add External Timestamp (Glacier FW design doc 4.3.1.18).
 *
 * Lets the erot log parser convert its boot-relative timestamps to wall clock.
 * The erot rejects any message version other than 1, and throttles callers to
 * 10 requests per 10 minutes.
 */
struct __attribute__((__packed__)) AddExternalTimestamp
{
    GlacierVdmHeader header{.commandCode = 0x13, .msgVersion = 0x01};
    uint64_t epochMicroseconds; // big endian
};

/** Restart (state change) Notification v2 (architecture doc 7.3). */
struct __attribute__((__packed__)) RestartNotificationV2
{
    GlacierVdmHeader header{.commandCode = 0x0a, .msgVersion = 0x02};
    uint8_t apState; // 0: restarting, 1: sleep (S3/S5), 2: G3Soft (DC cycle)
};
constexpr uint8_t apStateG3Soft = 0x02;

/** Copy a VDM struct into the caller's buffer for mctpSendAsync(). */
template <typename T>
void packVdm(const T& msg, std::array<uint8_t, sizeof(T)>& bytes)
{
    static_assert(std::is_trivially_copyable_v<T>,
                  "VDM message must be trivially copyable");
    static_assert(sizeof(bytes) == sizeof(T),
                  "VDM buffer must be exactly the size of the message");
    std::memcpy(bytes.data(), &msg, sizeof(T));
}

std::optional<uint8_t> GNRPowerControl::loadMctpEid()
{
    std::ifstream configFile(configFilePath.c_str());
    if (!configFile.is_open())
    {
        lg2::error("GNR: cannot open config path '{PATH}' to read mctp_eid",
                   "PATH", configFilePath);
        throw std::runtime_error(
            "Failed to open config file: " + configFilePath);
    }

    auto jsonData = nlohmann::json::parse(configFile, nullptr, true, true);
    auto it = jsonData.find("mctp_eid");
    if (it == jsonData.end())
    {
        return std::nullopt;
    }

    if (!it->is_number_integer())
    {
        lg2::error("GNR: 'mctp_eid' must be an integer");
        throw std::runtime_error("Invalid 'mctp_eid' in config file");
    }

    auto eid = it->get<int>();
    if (eid < mctpMinEid || eid > mctpMaxEid)
    {
        lg2::error("GNR: 'mctp_eid' {EID} outside assignable range {MIN}-{MAX}",
                   "EID", eid, "MIN", mctpMinEid, "MAX", mctpMaxEid);
        throw std::runtime_error("Invalid 'mctp_eid' in config file");
    }

    lg2::info("GNR: using MCTP destination eid {EID}", "EID", eid);
    return static_cast<uint8_t>(eid);
}

void GNRPowerControl::sendVdm(std::span<const uint8_t> packet,
                              const std::string& what,
                              std::function<void(MctpResult)> onComplete)
{
    if (!mctpEid)
    {
        lg2::error("GNR: no mctp_eid configured, not sending {WHAT} VDM",
                   "WHAT", what);
        if (onComplete)
        {
            onComplete(std::unexpected(
                std::make_error_code(std::errc::no_such_device_or_address)));
        }
        return;
    }

    lg2::info("GNR: sending {WHAT} VDM to eid {EID} ({LEN} bytes)", "WHAT",
              what, "EID", *mctpEid, "LEN", packet.size());
    mctpSendAsync(ioContext, *mctpEid, 0x7f, packet,
                  [what, onComplete = std::move(onComplete)](
                      MctpResult result) {
        if (!result)
            lg2::error("GNR: {WHAT} VDM failed: {ERR}", "WHAT", what, "ERR",
                       result.error().message());
        else
            lg2::info("GNR: {WHAT} VDM acknowledged ({LEN} bytes)", "WHAT",
                      what, "LEN", result->size());
        // mctpSendAsync always reports, either a response or its own 1s
        // timeout, so the power-on sequence cannot stall waiting here.
        if (onComplete)
        {
            onComplete(result);
        }
    });
}

void GNRPowerControl::cancelBootStatusQuery()
{
    // Any reply or retry already queued sees a stale generation and drops out.
    ++bootGeneration;
    bootStatusRetryTimer.cancel();
}

void GNRPowerControl::sendBootComplete()
{
    cancelBootStatusQuery();
    queryBootStatus(1, bootGeneration);
}

void GNRPowerControl::queryBootStatus(unsigned attempt,
                                      std::size_t generation)
{
    std::array<uint8_t, sizeof(QueryBootStatus)> queryPacket;
    packVdm(QueryBootStatus{}, queryPacket);
    sendVdm(queryPacket, "query-boot-status",
            [this, attempt, generation](MctpResult result) {
        // Same gate as the PostComplete handler: the host may have started
        // leaving this boot (power off, reset) before the generation moves on
        // in completePowerDown().
        if (generation != bootGeneration || powerState != PowerState::on)
        {
            lg2::info(
                "GNR: dropping query boot status reply, host left that boot ({STATE})",
                "STATE", getPowerStateName());
            return;
        }

        if (!result)
        {
            // No EID is a config problem, not a transient one.
            if (!mctpEid || attempt >= maxBootStatusAttempts)
            {
                lg2::error(
                    "GNR: query boot status failed after {N} attempt(s); boot complete not sent",
                    "N", attempt);
                return;
            }
            lg2::warning(
                "GNR: query boot status attempt {N}/{MAX} failed, retrying in {S}s",
                "N", attempt, "MAX", maxBootStatusAttempts, "S",
                bootStatusRetryDelay.count());
            bootStatusRetryTimer.expires_after(bootStatusRetryDelay);
            bootStatusRetryTimer.async_wait(
                [this, attempt,
                 generation](const boost::system::error_code& ec) {
                if (ec || generation != bootGeneration ||
                    powerState != PowerState::on)
                {
                    return;
                }
                queryBootStatus(attempt + 1, generation);
            });
            return;
        }

        const auto response = *result;
        if (response.size() < bootStatusOffset + bootStatusSize)
        {
            lg2::error(
                "GNR: query boot status response too short ({LEN} bytes)",
                "LEN", response.size());
            return;
        }
        if (response[completionCodeOffset] != completionSuccess)
        {
            lg2::error("GNR: query boot status completion code {CODE}", "CODE",
                       response[completionCodeOffset]);
            return;
        }

        const uint8_t releaseSlot =
            response[releaseSlotByteOffset] & releaseSlotMask;
        uint8_t bootSlot;
        if (releaseSlot == releaseSlot0)
        {
            bootSlot = 0;
        }
        else if (releaseSlot == releaseSlot1)
        {
            bootSlot = 1;
        }
        else
        {
            lg2::error(
                "GNR: AP0_RELEASE_SLOT is invalid ({SLOT}); boot complete not sent",
                "SLOT", releaseSlot);
            return;
        }

        std::array<uint8_t, sizeof(BootCompleteV2)> bootCompletePacket;
        packVdm(BootCompleteV2{.bootSlot = static_cast<uint8_t>(
                                   slotReportingValid | bootSlot)},
                bootCompletePacket);
        sendVdm(bootCompletePacket, "boot-complete");
    });
}

std::chrono::milliseconds GNRPowerControl::getTimeoutWithDefault(
    const std::string& key, std::chrono::milliseconds default_t)
{
    auto it = TimerMap.find(key);
    if (it != TimerMap.end())
    {
        return std::chrono::milliseconds(it->second);
    }
    return default_t;
}

GNRPowerControl::GNRPowerControl(
    boost::asio::io_context& ioContext,
    std::shared_ptr<sdbusplus::asio::connection> conn,
    const std::string& configFilePath, const std::string& node,
    PersistentState& appState) :
    PowerControl(ioContext, conn, node, appState, configFilePath),
    gnrPowerOnTimer(ioContext), sbiosResetSettleTimer(ioContext),
    g3SoftMinAssertTimer(ioContext), bootStatusRetryTimer(ioContext)
{
    using namespace std::chrono_literals;
    // Only require PowerOk and PowerOut; G3Soft GPIOs are optional in JSON
    addRequiredSignal("PowerOk", 0, GPIODirection::IN,
                      [this](bool state) { powerOKHandler(state); });
    addRequiredSignal("PowerOut", 0, GPIODirection::OUT);

    // PostComplete is optional — not all GNR boards have this GPIO.
    // Registration failure must not take down power control (PowerOk/PowerOut).
    if (powerSignalMap.count("PostComplete"))
    {
        addRequiredSignal(
            "PostComplete", 0, GPIODirection::IN,
            [this](bool state) {
                auto it = powerSignalMap.find("PostComplete");
                if (it == powerSignalMap.end())
                    return;
                bool asserted = (state == it->second->polarity);
                if (asserted && powerState != PowerState::on)
                {
                    lg2::info(
                        "GNR: ignoring PostComplete assertion while host power state is {STATE}",
                        "STATE", getPowerStateName());
                    return;
                }
                setOperatingSystemState(
                    asserted ? OperatingSystemStateStage::Standby
                             : OperatingSystemStateStage::Inactive);
                // Deliberately not sending postComplete*Assert
                // events: the base handlePowerStateOn() treats a
                // POST Complete de-assert as a platform reset and
                // moves to checkForWarmReset, which is an empty
                // stub and therefore a dead-end state. On GNR this
                // signal only reports OS state and gates the erot
                // boot-complete notification.
                if (asserted)
                {
                    sendBootComplete();
                }
                else
                {
                    // That boot is over; don't keep querying on its behalf.
                    cancelBootStatusQuery();
                }
            },
            /*optional=*/true);
    }

    validateRequiredSignals();
    validateTimerConfigs();
    setDefaultValues();

    // The G3Soft sequence opens with an erot notification, so a board wired
    // for it must also declare where that VDM goes.
    mctpEid = loadMctpEid();
    if (hasG3SoftSignals() && !mctpEid)
    {
        lg2::error(
            "GNR: G3Soft GPIOs are configured but 'mctp_eid' is missing from {PATH}",
            "PATH", configFilePath);
        throw std::runtime_error(
            "Missing 'mctp_eid' required by the G3Soft sequence");
    }

    // Determine power state from hardware before exposing interfaces to D-Bus,
    // so the initial published values are correct.
    initializePowerStateFromHardware({"PowerOk"}, true);
    initializeHostStateInterface();
    // No PostComplete edge arrives after a BMC restart, so seed the OS state.
    seedOperatingSystemState();
    // The host is already up, so its SBIOS reset is still ahead of us. Boards
    // without the G3Soft GPIOs have nothing to bracket, so they keep reacting
    // to the first de-assert.
    ignoreNextPowerOkDeAssert = hasG3SoftSignals() && !isSystemPowerOff();
    sbiosResetSettleTimeout = getTimeoutWithDefault("SbiosResetSettleMs", 10s);
    g3SoftAp0Timeout = getTimeoutWithDefault("G3SoftAp0TimeoutMs", 15s);
    // Ap0ResetN has no edge-event support, so step 4 samples it. The assert
    // can be far shorter than the reset itself, hence a much tighter interval
    // than a level wait would need.
    ap0PollInterval = getTimeoutWithDefault("Ap0ResetPollIntervalMs", 10ms);
    g3SoftPowerButtonDelay =
        getTimeoutWithDefault("G3SoftPowerButtonDelayMs", 10s);
    pexResetPulse = getTimeoutWithDefault("PexResetPulseMs", 10ms);
    g3SoftMinAssertTimeout =
        getTimeoutWithDefault("G3SoftMinAssertMs", 500ms);

    // Anchor the erot log to wall clock once, as soon as we know where to send
    // it. The send is queued on ioContext and completes after run() starts.
    if (mctpEid)
    {
        sendTimestampVdm();
    }
}

void GNRPowerControl::seedOperatingSystemState()
{
    auto it = powerSignalMap.find("PostComplete");
    if (it == powerSignalMap.end())
    {
        return;
    }
    auto& config = *it->second;
    if (!config.gpioHandler || !config.gpioLine ||
        !config.gpioLine.is_requested())
    {
        lg2::warning("GNR: PostComplete unavailable, OS state not seeded");
        return;
    }
    int state = readGPIOValue(config);
    if (state < 0)
    {
        lg2::warning("GNR: PostComplete unavailable, OS state not seeded");
        return;
    }

    bool standby = state == config.polarity && powerState == PowerState::on;
    auto stage = standby ? OperatingSystemStateStage::Standby
                         : OperatingSystemStateStage::Inactive;
    const char* stageName = standby ? "Standby" : "Inactive";
    setOperatingSystemState(stage);
    lg2::info("GNR: seeded OS state {STAGE} from PostComplete level {LEVEL}",
              "STAGE", stageName, "LEVEL", state);
}

void GNRPowerControl::validateTimerConfigs() {}

void GNRPowerControl::setDefaultValues()
{
    lg2::info("Initializing default values for GNR output signals");

    // look at moving default states for power on to base class
    auto powerOut = powerSignalMap.find("PowerOut");
    if (powerOut != powerSignalMap.end())
    {
        powerOut->second->defaultStateHostStateOn = DefaultState::DeAsserted;
        powerOut->second->defaultStateHostStateOff = DefaultState::DeAsserted;
    }
}

void GNRPowerControl::powerOKHandler(bool state)
{
    auto it = powerSignalMap.find("PowerOk");
    if (it != powerSignalMap.end() && state == it->second->polarity)
    {
        // PowerOk is back: either the ignored de-assert really was the SBIOS
        // reset (drop the backstop) or the host just came up (arm the ignore).
        sbiosResetSettleTimer.cancel();
        if (hasG3SoftSignals() &&
            (powerState == PowerState::off || powerState == PowerState::cycleOff))
        {
            ignoreNextPowerOkDeAssert = true;
        }
    }

    PowerControl::powerOKHandler(state);
}

bool GNRPowerControl::consumePowerOkDeAssertIgnore()
{
    if (!ignoreNextPowerOkDeAssert)
    {
        return false;
    }
    ignoreNextPowerOkDeAssert = false;

    lg2::info(
        "GNR: ignoring PowerOk de-assert from the SBIOS reset, waiting up to {MS}ms for PowerOk to return",
        "MS", sbiosResetSettleTimeout.count());
    sbiosResetSettleTimer.expires_after(sbiosResetSettleTimeout);
    sbiosResetSettleTimer.async_wait(
        [this](const boost::system::error_code& ec) {
        if (ec)
        {
            // Cancelled by PowerOk coming back, so it was the SBIOS reset.
            return;
        }
        // PowerOk stayed low: this was a real power off after all. Replay the
        // event so the current state runs its normal power-down path.
        lg2::warning(
            "GNR: PowerOk did not return within {MS}ms, treating the de-assert as a power off",
            "MS", sbiosResetSettleTimeout.count());
        sendPowerControlEvent(Event::powerOKDeAssert);
    });
    return true;
}

void GNRPowerControl::handlePowerStateOn(Event event)
{
    if (event == Event::powerOKDeAssert && consumePowerOkDeAssertIgnore())
    {
        return;
    }

    if (event != Event::gracefulResetRequest)
    {
        PowerControl::handlePowerStateOn(event);

        if (event == Event::powerOKDeAssert)
        {
            // A spurious power loss takes the same path as a commanded
            // power off.
            lg2::info("GNR: unexpected power loss, running power-down flow");
            completePowerDown();
        }
        return;
    }

    lg2::info(
        "Graceful warm reboot requested; starting graceful power cycle");
    setPowerState(PowerState::gracefulTransitionToCycleOff);
    startTimer("GracefulPowerOffS", gracefulPowerOffTimer,
               Event::gracefulPowerOffTimerExpired);
    gracefulPowerOff();
}

void GNRPowerControl::handlePowerStateOff(Event event)
{
    switch (event)
    {
        case Event::powerOKAssert:
            // System has powered on (PowerOk asserted); update state so
            // D-Bus/Redfish power status reflects On.
            setPowerState(PowerState::on);
            break;
        case Event::powerOnRequest:
            powerOn();
            break;
        case Event::powerCycleRequest:
        case Event::gracefulPowerCycleRequest:
            powerOn();
            break;
        case Event::powerButtonPressed:
            break;
        case Event::gracefulResetRequest:
            lg2::info(
                "Graceful warm reboot requested while host is off; no action");
            break;
        case Event::resetRequest:
            break;
        default:
            lg2::info("No action taken.");
            break;
    }
}

void GNRPowerControl::handleTransitionToOff(Event event)
{
    switch (event)
    {
        case Event::powerOKDeAssert:
            setPowerState(PowerState::off);
            completePowerDown();
            break;
        default:
            lg2::info("GNR handleTransitionToOff: no action for event");
            break;
    }
}

void GNRPowerControl::handleGracefulTransitionToOff(Event event)
{
    switch (event)
    {
        case Event::powerOKDeAssert:
            gracefulPowerOffTimer.cancel();
            setPowerState(PowerState::off);
            completePowerDown();
            break;
        case Event::gracefulPowerOffTimerExpired:
            setPowerState(PowerState::transitionToOff);
            forcePowerOff();
            break;
        default:
            lg2::info("GNR handleGracefulTransitionToOff: no action for event");
            break;
    }
}

void GNRPowerControl::handleTransitionToCycleOff(Event event)
{
    switch (event)
    {
        case Event::powerOKDeAssert:
            setPowerState(PowerState::cycleOff);
            completePowerDown();
            startTimer("PowerCycleMs", powerCycleTimer,
                       Event::powerCycleTimerExpired);
            break;
        default:
            lg2::info("GNR handleTransitionToCycleOff: no action for event");
            break;
    }
}

void GNRPowerControl::handleGracefulTransitionToCycleOff(Event event)
{
    switch (event)
    {
        case Event::powerOKDeAssert:
            gracefulPowerOffTimer.cancel();
            setPowerState(PowerState::cycleOff);
            completePowerDown();
            startTimer("PowerCycleMs", powerCycleTimer,
                       Event::powerCycleTimerExpired);
            break;
        case Event::gracefulPowerOffTimerExpired:
            setPowerState(PowerState::transitionToCycleOff);
            forcePowerOff();
            break;
        default:
            lg2::info(
                "GNR handleGracefulTransitionToCycleOff: no action for event");
            break;
    }
}

void GNRPowerControl::handleCycleOff(Event event)
{
    switch (event)
    {
        case Event::powerCycleTimerExpired:
            powerOn();
            break;
        case Event::powerOKAssert:
            setPowerState(PowerState::on);
            powerCycleTimer.cancel();
            break;
        default:
            lg2::info("GNR handleCycleOff: no action for event");
            break;
    }
}

bool GNRPowerControl::isSystemPowerOff()
{
    auto powerOk = getSignal("PowerOk");
    if (!powerOk)
    {
        lg2::info(
            "GNR isSystemPowerOff(): PowerOk not configured, assuming off");
        return true;
    }
    int val = readGPIOInputValue(powerOk);
    if (val < 0)
    {
        lg2::warning(
            "GNR isSystemPowerOff(): failed to read PowerOk, assuming off");
        return true;
    }
    // PowerOk asserted (1) = system has power; deasserted (0) = system off
    return (val == 0);
}

void GNRPowerControl::sendTimestampVdm()
{
    uint64_t nowMicroseconds = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count());

    AddExternalTimestamp timestamp{.epochMicroseconds =
                                       htobe64(nowMicroseconds)};
    std::array<uint8_t, sizeof(timestamp)> packet;
    packVdm(timestamp, packet);
    sendVdm(packet, "add-external-timestamp");
}

void GNRPowerControl::completePowerDown()
{
    // We are committed to the power down, so nothing is left to reconsider.
    // The G3Soft GPIOs and the erot notification are driven by the power-on
    // flow instead, so there is nothing to do to the hardware here.
    ignoreNextPowerOkDeAssert = false;
    sbiosResetSettleTimer.cancel();
    cancelBootStatusQuery();
}

void GNRPowerControl::startPowerButtonDelay()
{
    lg2::info("GNR power-on: step 5 - waiting {MS}ms before power button",
              "MS", g3SoftPowerButtonDelay.count());
    gnrPowerOnPhase = GNRPowerOnPhase::WaitingPowerButtonDelay;
    gnrPowerOnTimer.expires_after(g3SoftPowerButtonDelay);
    gnrPowerOnTimer.async_wait(
        std::bind_front(&GNRPowerControl::onGNRPowerOnTimer, this));
}

void GNRPowerControl::clearCmos()
{
    using namespace std::chrono_literals;
    constexpr auto bootPath = "/xyz/openbmc_project/control/host0/boot";
    constexpr auto bootFlagsIntf = "xyz.openbmc_project.Control.Boot.Flags";

    auto rtcClear = powerSignalMap.find("RtcClear");
    if (rtcClear == powerSignalMap.end())
    {
        return;
    }

    std::variant<bool> cmosClear;
    try
    {
        auto method =
            conn->new_method_call("xyz.openbmc_project.Settings", bootPath,
                                  "org.freedesktop.DBus.Properties", "Get");
        method.append(bootFlagsIntf, "CMOSClear");
        conn->call(method).read(cmosClear);
    }
    catch (const std::exception& e)
    {
        lg2::error("GNR: failed to read CMOSClear: {ERROR}", "ERROR", e);
        return;
    }
    if (!std::get<bool>(cmosClear))
    {
        return;
    }

    auto config = rtcClear->second;
    auto pulse = getTimeoutWithDefault("RtcClearPulseMs", 10ms);
    lg2::info("GNR: CMOS clear requested, pulsing RtcClear for {MS}ms", "MS",
              pulse.count());
    if (!setGPIOOutput(config, config->polarity))
    {
        lg2::error("GNR: failed to assert RtcClear");
        return;
    }
    std::this_thread::sleep_for(pulse);
    if (!setGPIOOutput(config, !config->polarity))
    {
        lg2::error("GNR: failed to de-assert RtcClear");
        return;
    }

    // Otherwise every later power on would clear the RTC again.
    conn->async_method_call(
        [](boost::system::error_code ec) {
        if (ec)
        {
            lg2::error("GNR: failed to reset CMOSClear: {ERROR}", "ERROR",
                       ec.message());
        }
    },
        "xyz.openbmc_project.Settings", bootPath,
        "org.freedesktop.DBus.Properties", "Set", bootFlagsIntf, "CMOSClear",
        std::variant<bool>{false});
}

void GNRPowerControl::powerOn()
{
    lg2::info("GNR powerOn() entered");

    clearCmos();

    if (!shouldRunG3SoftSequence())
    {
        lg2::info(
            "GNR powerOn(): skipping G3Soft sequence, pulsing power button");
        PowerControl::powerOn();
        return;
    }

    startGNRPowerOnSequence();
}

void GNRPowerControl::initiateGracefulShutdown()
{
    // Match handlePowerStateOn(gracefulPowerOffRequest): brief PowerOut pulse
    // and wait for PowerOk to drop (or GracefulPowerOffS timeout -> forceful).
    setPowerState(PowerState::gracefulTransitionToOff);
    startTimer("GracefulPowerOffS", gracefulPowerOffTimer,
               Event::gracefulPowerOffTimerExpired);
    gracefulPowerOff();
}

void GNRPowerControl::initiateForcefulShutdown()
{
    // Match handlePowerStateOn(powerOffRequest): long PowerOut hold.
    setPowerState(PowerState::transitionToOff);
    forcePowerOff();
}

bool GNRPowerControl::hasG3SoftSignals()
{
    return getSignal("G3SoftEn") && getSignal("Ap0ResetN") &&
           getSignal("PexResetN");
}

bool GNRPowerControl::shouldRunG3SoftSequence()
{
    if (!hasG3SoftSignals())
    {
        lg2::info("GNR G3Soft: not configured (missing G3SoftEn/Ap0ResetN/"
                  "PexResetN), skipping sequence");
        return false;
    }

    auto powerOk = getSignal("PowerOk");
    if (powerOk)
    {
        int pwrOkVal = readGPIOInputValue(powerOk);
        if (pwrOkVal == 1)
        {
            lg2::info("PowerOk already asserted, skipping G3Soft sequence");
            return false;
        }
    }
    return true;
}

void GNRPowerControl::startGNRPowerOnSequence()
{
    auto g3SoftEn = getSignal("G3SoftEn");
    auto ap0ResetN = getSignal("Ap0ResetN");
    auto pexResetN = getSignal("PexResetN");
    if (!g3SoftEn || !ap0ResetN || !pexResetN)
    {
        lg2::error("GNR G3Soft: required signals missing");
        return;
    }

    lg2::info("GNR power-on: step 1 - asserting G3SoftEn and PexResetN");
    if (!setGPIOOutput(g3SoftEn, g3SoftEn->polarity))
    {
        lg2::error("GNR power-on: failed to assert G3SoftEn");
        return;
    }
    if (!setGPIOOutput(pexResetN, pexResetN->polarity))
    {
        lg2::error("GNR power-on: failed to assert PexResetN");
        setGPIOOutput(g3SoftEn, !g3SoftEn->polarity);
        return;
    }

    // Tell the erot the AP is entering G3Soft so it asserts AP_RESET#, copies
    // NVRAM and revalidates flash. G3SoftEn is released after
    // G3SoftMinAssertMs regardless of the erot's reply: the board's power
    // sequencer needs a stable assert width to start driving Ap0ResetN, and
    // that requirement is independent of whether/when the erot acks.
    lg2::info("GNR power-on: step 2 - notifying erot of G3Soft entry");
    gnrPowerOnPhase = GNRPowerOnPhase::WaitingG3SoftMinAssert;

    std::array<uint8_t, sizeof(RestartNotificationV2)> packet;
    packVdm(RestartNotificationV2{.apState = apStateG3Soft}, packet);
    sendVdm(packet, "g3soft-entry");

    g3SoftMinAssertTimer.expires_after(g3SoftMinAssertTimeout);
    g3SoftMinAssertTimer.async_wait([this](const boost::system::error_code& ec) {
        if (ec || gnrPowerOnPhase != GNRPowerOnPhase::WaitingG3SoftMinAssert)
        {
            return;
        }
        releaseG3SoftAndPollAp0();
    });
}

void GNRPowerControl::releaseAp0ResetLine()
{
    auto ap0ResetN = getSignal("Ap0ResetN");
    if (ap0ResetN && ap0ResetN->gpioLine)
    {
        clearGPIOLine(*ap0ResetN);
    }
}

int GNRPowerControl::readAp0ResetAsserted()
{
    auto ap0ResetN = getSignal("Ap0ResetN");
    if (!ap0ResetN)
    {
        return -1;
    }
    int level = readGPIOInputValue(ap0ResetN);
    if (level < 0)
    {
        return -1;
    }
    // Same convention as the base class handlers: the JSON polarity says which
    // raw level means asserted (ActiveLow -> LOW).
    return (static_cast<bool>(level) == ap0ResetN->polarity) ? 1 : 0;
}

void GNRPowerControl::releaseG3SoftAndPollAp0()
{
    auto g3SoftEn = getSignal("G3SoftEn");
    if (!g3SoftEn)
    {
        lg2::error("GNR G3Soft: G3SoftEn missing");
        gnrPowerOnPhase = GNRPowerOnPhase::Idle;
        return;
    }

    lg2::info("GNR power-on: step 3 - de-asserting G3SoftEn");
    if (!setGPIOOutput(g3SoftEn, !g3SoftEn->polarity))
    {
        lg2::error("GNR power-on: failed to de-assert G3SoftEn");
        gnrPowerOnPhase = GNRPowerOnPhase::Idle;
        return;
    }

    // Wait for the assert first and only then for the de-assert. Watching for
    // the de-asserted level alone lets a sample taken before the sequencer
    // drives Ap0ResetN read the idle level and pass step 4 without a reset
    // ever having happened.
    lg2::info(
        "GNR power-on: step 4 - polling Ap0ResetN every {POLL}ms for the assert, then the de-assert (up to {MS}ms)",
        "POLL", ap0PollInterval.count(), "MS", g3SoftAp0Timeout.count());
    gnrPowerOnPhase = GNRPowerOnPhase::WaitingAp0ResetNAssert;
    gnrPowerOnStartTime = std::chrono::steady_clock::now();

    // Hold the line for the whole of step 4 so each sample is a plain read
    // rather than a request/release pair. readGPIOInputValue() falls back to
    // per-sample requests if this fails, so the failure is not fatal.
    auto ap0ResetN = getSignal("Ap0ResetN");
    if (ap0ResetN && !ap0ResetN->gpioLine)
    {
        requestPolledGPIOLine(*ap0ResetN);
    }

    // The sequencer may already be holding it asserted (it reacts to the
    // G3SoftEn release, and on a repeat cycle the line can still be low).
    if (readAp0ResetAsserted() == 1)
    {
        lg2::info("GNR G3Soft: step 4 - Ap0ResetN already asserted");
        gnrPowerOnPhase = GNRPowerOnPhase::WaitingAp0ResetNDeassert;
    }

    gnrPowerOnTimer.expires_after(std::min(ap0PollInterval, g3SoftAp0Timeout));
    gnrPowerOnTimer.async_wait(
        std::bind_front(&GNRPowerControl::onGNRPowerOnTimer, this));
}

bool GNRPowerControl::pollAp0Reset(std::chrono::milliseconds elapsed)
{
    int asserted = readAp0ResetAsserted();

    if (gnrPowerOnPhase == GNRPowerOnPhase::WaitingAp0ResetNAssert)
    {
        if (asserted == 1)
        {
            lg2::info("GNR G3Soft: step 4 - Ap0ResetN asserted after {MS}ms",
                      "MS", elapsed.count());
            gnrPowerOnPhase = GNRPowerOnPhase::WaitingAp0ResetNDeassert;
        }
    }
    else if (asserted == 0)
    {
        lg2::info("GNR G3Soft: step 4 - Ap0ResetN de-asserted after {MS}ms",
                  "MS", elapsed.count());
        startPexResetPulse();
        return true;
    }

    if (elapsed < g3SoftAp0Timeout)
    {
        return false;
    }

    if (gnrPowerOnPhase == GNRPowerOnPhase::WaitingAp0ResetNDeassert)
    {
        lg2::error(
            "GNR G3Soft: Ap0ResetN asserted but did not de-assert within {MS}ms",
            "MS", g3SoftAp0Timeout.count());
        gnrPowerOnPhase = GNRPowerOnPhase::Idle;
        return true;
    }

    if (asserted < 0)
    {
        lg2::error("GNR G3Soft: could not read Ap0ResetN within {MS}ms", "MS",
                   g3SoftAp0Timeout.count());
        gnrPowerOnPhase = GNRPowerOnPhase::Idle;
        return true;
    }

    // Never caught the line asserted: either the reset really did not happen,
    // or it came and went between two samples. Carry on rather than leaving
    // the host off, but say so — a run that logs this and then fails to boot
    // points at the poll interval.
    lg2::warning(
        "GNR G3Soft: Ap0ResetN never sampled asserted within {MS}ms; the assert may have been shorter than the {POLL}ms poll. Continuing the sequence",
        "MS", g3SoftAp0Timeout.count(), "POLL", ap0PollInterval.count());
    startPexResetPulse();
    return true;
}

bool GNRPowerControl::startPexResetPulse()
{
    auto pexResetN = getSignal("PexResetN");
    if (!pexResetN)
    {
        lg2::error("GNR G3Soft: PexResetN missing");
        gnrPowerOnTimer.cancel();
        gnrPowerOnPhase = GNRPowerOnPhase::Idle;
        return false;
    }

    lg2::info("GNR G3Soft: step 5 - asserting PexResetN for {MS}ms", "MS",
              pexResetPulse.count());
    if (!setGPIOOutput(pexResetN, pexResetN->polarity))
    {
        lg2::error("GNR G3Soft: failed to assert PexResetN");
        gnrPowerOnTimer.cancel();
        gnrPowerOnPhase = GNRPowerOnPhase::Idle;
        return false;
    }

    gnrPowerOnPhase = GNRPowerOnPhase::WaitingPexResetPulse;
    // Re-arming replaces the step 4 timeout wait, whose handler then runs with
    // operation_aborted and bails out.
    gnrPowerOnTimer.expires_after(pexResetPulse);
    gnrPowerOnTimer.async_wait(
        std::bind_front(&GNRPowerControl::onGNRPowerOnTimer, this));
    return true;
}

void GNRPowerControl::onGNRPowerOnTimer(const boost::system::error_code& ec)
{
    if (ec == boost::asio::error::operation_aborted)
    {
        // The timer was re-armed or cancelled by another path (e.g. the
        // Ap0ResetN interrupt starting the power button delay). That path owns
        // the phase, so leave it alone.
        return;
    }
    if (ec)
    {
        if (ec != boost::asio::error::operation_aborted)
        {
            lg2::error("GNR power-on timer error: {ERROR}", "ERROR",
                       ec.message());
        }
        gnrPowerOnPhase = GNRPowerOnPhase::Idle;
        return;
    }

    switch (gnrPowerOnPhase)
    {
        case GNRPowerOnPhase::WaitingAp0ResetNAssert:
        case GNRPowerOnPhase::WaitingAp0ResetNDeassert:
        {
            const auto elapsed =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - gnrPowerOnStartTime);
            if (pollAp0Reset(elapsed))
            {
                // Step 4 is done (or aborted); whoever finished it owns the
                // timer now. Nothing samples Ap0ResetN from here on, so give
                // the line back.
                releaseAp0ResetLine();
                return;
            }
            gnrPowerOnTimer.expires_after(
                std::min(ap0PollInterval, g3SoftAp0Timeout - elapsed));
            break;
        }
        case GNRPowerOnPhase::WaitingPexResetPulse:
        {
            auto pexResetN = getSignal("PexResetN");
            if (!pexResetN || !setGPIOOutput(pexResetN, !pexResetN->polarity))
            {
                lg2::error("GNR G3Soft: failed to de-assert PexResetN");
                gnrPowerOnPhase = GNRPowerOnPhase::Idle;
                return;
            }

            lg2::info("GNR G3Soft: PexResetN pulsed done ({MS}ms)", "MS",
                      pexResetPulse.count());

            startPowerButtonDelay();
            return;
        }
        case GNRPowerOnPhase::WaitingPowerButtonDelay:
            lg2::info("GNR power-on: step 6 - pulsing power button");
            gnrPowerOnPhase = GNRPowerOnPhase::Idle;
            PowerControl::powerOn();
            return;
        default:
            gnrPowerOnPhase = GNRPowerOnPhase::Idle;
            return;
    }

    gnrPowerOnTimer.async_wait(
        std::bind_front(&GNRPowerControl::onGNRPowerOnTimer, this));
}

int GNRPowerControl::readGPIOInputValue(std::shared_ptr<ConfigData> config)
{
    if (!config || config->lineName.empty())
    {
        return -1;
    }
    if (config->gpioLine && config->gpioLine.is_requested())
    {
        return config->gpioLine.get_value();
    }
    gpiod::line line = gpiod::find_line(config->lineName);
    if (!line)
    {
        lg2::error("readGPIOInputValue: Failed to find line {GPIO_NAME}",
                   "GPIO_NAME", config->lineName);
        return -1;
    }
    try
    {
        line.request({appName, gpiod::line_request::DIRECTION_INPUT, {}});
        int value = line.get_value();
        line.release();
        return value;
    }
    catch (const std::exception& e)
    {
        lg2::error("readGPIOInputValue {GPIO_NAME}: {ERROR}", "GPIO_NAME",
                   config->lineName, "ERROR", e);
        return -1;
    }
}

} // namespace power_control
