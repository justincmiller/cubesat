
#include "../GroundStation/Src/ground_station.cpp"
#include <cstdio>
#include <string_view>
#include <vector>

namespace {
using cubeSatLink::CmdId;
std::vector<cubeSatLink::CommandPayload> commands;
unsigned badCrcSends = 0U;
std::optional<cubeSatLink::TelemetryPayload> nextTelem;
std::optional<cubeSatLink::ActuatorDiagnostics> nextStatus;
std::optional<cubeSatLink::CommandResultPayload> nextResult;

void deliverByte(std::uint8_t byte, std::uint32_t error = HAL_UART_ERROR_NONE) {
    assert(huart2.RxState == HAL_UART_STATE_BUSY_RX);
    assert(huart2.rxTarget != nullptr);
    *huart2.rxTarget = byte;
    huart2.RxState = HAL_UART_STATE_READY;
    huart2.ErrorCode = error;
    GroundStation_OnConsoleRxCplt();
    if (error != HAL_UART_ERROR_NONE) GroundStation_OnConsoleError();
    assert(huart2.RxState == HAL_UART_STATE_BUSY_RX);
}

void deliver(std::string_view bytes) {
    for (const auto byte : bytes) deliverByte(static_cast<std::uint8_t>(byte));
}

void startConsole() {
    commands.clear();
    consoleTx.clear();
    nextTelem.reset();
    nextStatus.reset(); nextResult.reset();
    gConsoleRxLossPending = false;
    huart2 = {};
    tick = 0U;
    rxArms = 0U;
    GroundStation_Init();
    try {
        consoleEntry(nullptr);
        assert(false);
    } catch (const EndCycle&) {
    }
    assert(huart2.RxState == HAL_UART_STATE_BUSY_RX);
}

void drainAll() {
    while (gConsoleRxQueue->count != 0U) drainConsoleInput(gConsoleState);
}

void checkCommands(std::initializer_list<CmdId> ids) {
    assert(ids.size() == commands.size());
    std::size_t index = 0;
    for (const auto command : ids) {
        assert(commands[index++].cmdId == static_cast<std::uint8_t>(command));
    }
}

void checkPasteWhilePrinting() {
    startConsole();
    consoleTx.clear();
    nextTelem.emplace();
    duringConsoleTx = [] {
        deliver("ping\r\nmode 3\r\nmode 2\nmode 1\rmode 3\r\n");
    };
    drainLinkRx(gConsoleState);
    assert(gConsoleRxQueue->count > 0U);
    drainAll();
    checkCommands({CmdId::Ping, CmdId::SetMode, CmdId::SetMode, CmdId::SetMode, CmdId::SetMode});
    assert(commands[1].arg0 == 3U && commands[2].arg0 == 2U &&
           commands[3].arg0 == 1U && commands[4].arg0 == 3U);
    consoleTx.clear();
    deliver("ping\r\n");
    drainAll();
    assert(consoleTx.find("> ") == consoleTx.rfind("> "));
    assert(consoleTx.find("> ") != std::string::npos);
}

void checkOverflowAndBudget() {
    startConsole();
    deliver("ping\r\n");
    deliver(std::string(consoleRxQueueLength - 10U, '\x01'));
    deliver("mode");
    assert(gConsoleRxQueue->count == consoleRxQueueLength);
    deliver("x");
    assert(gConsoleRxLossPending);
    drainConsoleInput(gConsoleState);
    assert(gConsoleRxQueue->count == consoleRxQueueLength - maxConsoleRxBytesPerCycle);
    deliver(" 2\r\nping\r\n");
    drainAll();
    checkCommands({CmdId::Ping, CmdId::Ping});
    assert(consoleTx.find("Re-enter command.") != std::string::npos);
}

void checkUartErrors() {
    startConsole();
    deliver("mode ");
    const auto previousArms = rxArms;
    deliverByte('2', HAL_UART_ERROR_ORE);
    assert(rxArms == previousArms + 1U);
    deliver("2\r\nmode 1\r\n");
    drainAll();
    checkCommands({CmdId::SetMode});
    assert(commands[0].arg0 == 1U);

    deliver("mode ");
    const auto armsBeforeNonBlockingError = rxArms;
    GroundStation_OnConsoleError();
    assert(rxArms == armsBeforeNonBlockingError);
    deliver("3\r\nping\n");
    drainAll();
    checkCommands({CmdId::SetMode, CmdId::Ping});
}

void checkLengthAndEditing() {
    startConsole();
    deliver("mode 2");
    deliver(std::string(cmdLineMaxLen, ' '));
    deliver("\r\nmodex\x7f 3\r\n");
    drainAll();
    checkCommands({CmdId::SetMode});
    assert(commands[0].arg0 == 3U);
    assert(consoleTx.find("Re-enter command.") != std::string::npos);
}
void checkYawConsole() {
    startConsole();
    deliver("mode 2\r\nyaw 700\r\nyaw -1000\r\nyaw 0\r\n");
    drainAll();
    checkCommands({CmdId::SetMode, CmdId::ManualYaw, CmdId::ManualYaw, CmdId::ManualYaw});
    assert(commands[1].arg0 == 0 && commands[1].arg1 == 700);
    assert(commands[2].arg1 == -1000 && commands[3].arg1 == 0);
    commands.clear();
    deliver("yaw 1001\nyaw -1001\nyaw nope\nyaw 1 2\nyaw\nyaw 99999999999999999999999999\n");
    drainAll();
    assert(commands.empty());
    deliver("yaw 1000\n"); drainAll();
    checkCommands({CmdId::ManualYaw});
    assert(commands[0].arg1 == 1000);
}
void checkPanelConsole() {
    startConsole();
    deliver("panel left 20\r\npanel right -15\r\npanel left 0\r\n");
    drainAll();
    checkCommands({CmdId::ManualPanel, CmdId::ManualPanel, CmdId::ManualPanel});
    assert(commands[0].arg0 == 0 && commands[0].arg1 == 2000);
    assert(commands[1].arg0 == 1 && commands[1].arg1 == -1500);
    assert(commands[2].arg0 == 0 && commands[2].arg1 == 0);
    commands.clear();
    deliver("panel left 91\npanel right -91\npanel both 1\npanel left nope\npanel left 1.5\npanel left\npanel left 1 extra\n");
    drainAll(); assert(commands.empty());
    deliver("panel left 99999999999999999999999999\npanel left -90\npanel right 90\n");
    drainAll(); checkCommands({CmdId::ManualPanel, CmdId::ManualPanel});
    assert(commands[0].arg1 == -9000 && commands[1].arg1 == 9000);
}
void checkSupervisorConsole() {
    startConsole();
    deliver("status\nstop\nestop\nrecover\n"); drainAll();
    checkCommands({CmdId::GetStatus, CmdId::StopMotion, CmdId::EmergencyDisable, CmdId::ClearFaults});
    for (const auto& command : commands) assert(command.arg0 == 0 && command.arg1 == 0);
    commands.clear(); deliver("status extra\nstop 1\nestop 0\nrecover now\n"); drainAll(); assert(commands.empty());
    gConsoleState.mode = PrintMode::Silent; consoleTx.clear();
    nextResult = cubeSatLink::CommandResultPayload{0x17, 1};
    nextStatus.emplace(); nextStatus->mode = 0;
    nextStatus->wheelState = 3; nextStatus->wheelFault = 1;
    nextStatus->panels[0] = {4, 0, 3, 2000, 1200};
    drainLinkRx(gConsoleState);
    assert(consoleTx.find("cmd=0x17 rejected") != std::string::npos);
    assert(consoleTx.find("wheel=Fault fault=Emergency") != std::string::npos);
    assert(consoleTx.find("left=Holding") != std::string::npos);
    assert(consoleTx.find("commanded=1200 cdeg") != std::string::npos);
    assert(consoleTx.find("current estimate unavailable") != std::string::npos);
    assert(consoleTx.find("commanded, not measured") != std::string::npos);
    consoleTx.clear(); nextStatus.emplace(); nextStatus->wheelState = 255; nextStatus->wheelFault = 255;
    nextStatus->powerFlags = 4; nextStatus->reservedMa = 1234;
    nextResult = cubeSatLink::CommandResultPayload{0x15, 0};
    drainLinkRx(gConsoleState);
    assert(consoleTx.find("wheel=Unknown fault=Unknown") != std::string::npos);
    assert(consoleTx.find("reserved estimate=1234 mA (not measured)") != std::string::npos);
    assert(consoleTx.find("cmd=0x15 accepted") != std::string::npos);
    consoleTx.clear();
    nextStatus.emplace();
    nextStatus->mode = 1;
    nextStatus->wheelFlags = (1U << cubeSatLink::autoYawStateShift) | cubeSatLink::autoYawBudgetExhaustedFlag;
    drainLinkRx(gConsoleState);
    assert(consoleTx.find("Auto yaw: budget exhausted") != std::string::npos);

    badCrcSends = 0U;
    deliver("badcrc\n");
    drainAll();
    assert(badCrcSends == 1U);
}
void checkCommandHistory() {
    startConsole();
    // Up/Down on empty history should do nothing.
    deliver("\x1b[A\x1b[B\x1bOA\x1bOB\r\n");
    drainAll();
    assert(commands.empty());

    deliver("ping\r\nmode 2\r\nyaw 700\r\n");
    drainAll();
    checkCommands({CmdId::Ping, CmdId::SetMode, CmdId::ManualYaw});
    commands.clear();

    // ANSI CSI Up recalls most recent command and avoids duplicating consecutive repeats.
    deliver("\x1b[A\r\n");
    drainAll();
    checkCommands({CmdId::ManualYaw});
    assert(commands[0].arg1 == 700);
    commands.clear();

    // VT102 SS3 Up twice -> yaw 700 -> mode 2, then CSI Up clamps at oldest (ping).
    deliver("sta\x1bOA\x1bOA\x1b[A\x1b[A\r\n");
    drainAll();
    checkCommands({CmdId::Ping});
    commands.clear();

    // Draft restore via Down arrow.
    deliver("sta\x1b[A\x1b[Btus\r\n");
    drainAll();
    checkCommands({CmdId::GetStatus});
    commands.clear();

    // Editing a recalled command works and unhandled escape sequences are ignored cleanly.
    deliver("\x1b[A\x1b[A\x1b[A\x1b[C\x1b[D\x1b[3~\x7f\x7f\x7f" "800\r\n");
    drainAll();
    checkCommands({CmdId::ManualYaw});
    assert(commands[0].arg1 == 800);
    commands.clear();

    // Ring-buffer wraparound: push > cmdHistoryCapacity distinct commands.
    for (int i = 1; i <= 10; ++i) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "yaw %d\r\n", i * 10);
        deliver(buf);
    }
    drainAll();
    assert(commands.size() == 10U);
    commands.clear();

    // Navigate back cmdHistoryCapacity (8) steps -> should clamp at yaw 30 (oldest retained).
    for (std::size_t i = 0; i < cmdHistoryCapacity + 2U; ++i) {
        deliver("\x1b[A");
    }
    deliver("\r\n");
    drainAll();
    checkCommands({CmdId::ManualYaw});
    assert(commands[0].arg1 == 30);
}
void checkSingleLineTelemetryAndLogs() {
    startConsole();
    assert(!gConsoleState.telemLineActive);

    // First telemetry packet prints with auto-wrap disabled and without moving cursor up.
    consoleTx.clear();
    nextTelem = cubeSatLink::TelemetryPayload{};
    nextTelem->pitchCdeg = 123;
    drainLinkRx(gConsoleState);
    assert(gConsoleState.telemLineActive);
    assert(consoleTx.find("\x1b[?7l") != std::string::npos);
    assert(consoleTx.find("\x1b[?7h") != std::string::npos);
    assert(consoleTx.find("\x1b[1A") == std::string::npos);
    assert(consoleTx.find("pitch=123") != std::string::npos);

    // Second telemetry packet moves cursor up 1 line to overwrite the previous telemetry line.
    consoleTx.clear();
    nextTelem = cubeSatLink::TelemetryPayload{};
    nextTelem->pitchCdeg = 456;
    drainLinkRx(gConsoleState);
    assert(gConsoleState.telemLineActive);
    assert(consoleTx.find("\r\x1b[2K\x1b[1A\r\x1b[2K") == 0U);
    assert(consoleTx.find("pitch=456") != std::string::npos);

    // Async event clears the active telemetry line so it won't be overwritten on the next packet.
    consoleTx.clear();
    nextResult = cubeSatLink::CommandResultPayload{0x12, 0};
    drainLinkRx(gConsoleState);
    assert(!gConsoleState.telemLineActive);
    assert(consoleTx.find("\r\x1b[2K\x1b[1A\r\x1b[2K[RESULT] cmd=0x12 accepted") == 0U);

    consoleTx.clear();
    nextTelem = cubeSatLink::TelemetryPayload{};
    drainLinkRx(gConsoleState);
    assert(gConsoleState.telemLineActive);
    assert(consoleTx.find("\x1b[1A") == std::string::npos);

    // Submitting a command clears the live telemetry line above the prompt.
    consoleTx.clear();
    deliver("ping\r\n");
    drainAll();
    assert(!gConsoleState.telemLineActive);
    assert(consoleTx.find("\r\x1b[2K\x1b[1A\r\x1b[2K> ping\r\n") != std::string::npos);

    // Fill the ring and overwrite the first ten entries.
    startConsole();
    constexpr auto overwrittenCount = 10U;
    constexpr auto totalEntries = telemLogCapacity + overwrittenCount;
    for (std::uint32_t i = 0U; i < totalEntries; ++i) {
        nextTelem = cubeSatLink::TelemetryPayload{};
        nextTelem->yawCdeg = static_cast<std::int16_t>(i & 0x7FFFU);
        drainLinkRx(gConsoleState);
    }
    assert(gConsoleState.logCount == telemLogCapacity);
    assert(gConsoleState.logSeq == totalEntries);

    const auto storedCount = std::to_string(telemLogCapacity) + " stored";
    const auto logLabel = [](std::size_t sequence) { return "[#" + std::to_string(sequence) + " "; };

    consoleTx.clear();
    deliver("logs\r\n");
    drainAll();
    assert(consoleTx.find("showing last " + std::to_string(defaultLogPrintCount) + " of " + storedCount) != std::string::npos);
    assert(consoleTx.find(logLabel(totalEntries - defaultLogPrintCount + 1U)) != std::string::npos);
    assert(consoleTx.find(logLabel(totalEntries)) != std::string::npos);
    assert(consoleTx.find(logLabel(totalEntries - defaultLogPrintCount)) == std::string::npos);

    consoleTx.clear();
    deliver("logs 5\r\n");
    drainAll();
    assert(consoleTx.find("showing last 5 of " + storedCount) != std::string::npos);
    assert(consoleTx.find(logLabel(totalEntries - 4U)) != std::string::npos);
    assert(consoleTx.find(logLabel(totalEntries)) != std::string::npos);
    assert(consoleTx.find(logLabel(totalEntries - 5U)) == std::string::npos);

    consoleTx.clear();
    deliver("logs all\r\n");
    drainAll();
    assert(consoleTx.find("Telemetry Logs (showing " + std::to_string(telemLogCapacity) + " of " + storedCount + "):") != std::string::npos);
    assert(consoleTx.find(logLabel(overwrittenCount + 1U)) != std::string::npos);
    assert(consoleTx.find(logLabel(totalEntries)) != std::string::npos);
    assert(consoleTx.find(logLabel(overwrittenCount)) == std::string::npos);

    startConsole();
    consoleTx.clear();
    deliver("\x1b[A\r\n"); // Up after restart must not recall the previous command.
    drainAll();
    assert(consoleTx.find("Telemetry Logs") == std::string::npos);
    assert(consoleTx.find("No telemetry logs stored.") == std::string::npos);
    deliver("logs all\r\n");
    drainAll();
    assert(consoleTx.find("No telemetry logs stored.") != std::string::npos);
}
} // namespace

namespace gsCommsTask {
std::optional<cubeSatLink::ActuatorDiagnostics> receiveActuatorStatus(TickType_t) noexcept {
    const auto status = nextStatus; nextStatus.reset(); return status;
}
std::optional<cubeSatLink::CommandResultPayload> receiveCommandResult(TickType_t) noexcept {
    const auto result = nextResult; nextResult.reset(); return result;
}
bool sendCommand(const cubeSatLink::CommandPayload& cmd) noexcept {
    commands.push_back(cmd);
    return true;
}
bool sendCorruptedFrame() noexcept {
    ++badCrcSends;
    return true;
}
std::optional<cubeSatLink::TelemetryPayload> receiveTelemetry(TickType_t) noexcept {
    const auto result = nextTelem;
    nextTelem.reset();
    return result;
}
std::optional<cubeSatLink::CommandPayload> receiveAck(TickType_t) noexcept { return std::nullopt; }
Stats getStats() noexcept { return {}; }
} // namespace GsCommsTask

int main() {
    checkPasteWhilePrinting();
    checkOverflowAndBudget();
    checkUartErrors();
    checkLengthAndEditing();
    checkYawConsole();
    checkPanelConsole();
    checkSupervisorConsole();
    checkCommandHistory();
    checkSingleLineTelemetryAndLogs();
    std::puts("GroundStation console host tests passed: paste during telemetry, CRLF, RX queue overflow, UART recovery, overlength rejection, and backspace.");
}

