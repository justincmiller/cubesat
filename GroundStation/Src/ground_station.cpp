/**
 * @file ground_station.cpp
 * @brief Interactive USART2 console task for the Ground Station Nucleo.
 */
#include "ground_station.h"

#include "CubeSatLink_defs.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "gs_comms_task.h"
#include "main.h"
#include "queue.h"
#include "task.h"
#include "usart.h"

#include <cctype>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <string_view>

namespace {

constexpr std::size_t   stackWords                = 768U;
constexpr UBaseType_t   priority                  = static_cast<UBaseType_t>(osPriorityNormal);
constexpr TickType_t    loopPeriod                = pdMS_TO_TICKS(20U);
constexpr std::uint32_t ledDivisor                = 25U; // 25 * 20 ms = 500 ms heartbeat blink
constexpr std::size_t   cmdLineMaxLen             = 96U;
constexpr std::size_t   printBufLen               = 512U;
constexpr std::size_t   telemLogCapacity          = 512U;
constexpr std::size_t   defaultLogPrintCount      = 32U;
constexpr std::size_t   cmdHistoryCapacity        = 8U;
constexpr UBaseType_t   consoleRxQueueLength      = 512U;
constexpr std::size_t   maxConsoleRxBytesPerCycle = 128U;

StaticTask_t gGsTaskCb{};
StackType_t gGsTaskStack[stackWords]{};

struct ConsoleRxByte {
    std::uint8_t value;
    bool followsLoss;
};

QueueHandle_t gConsoleRxQueue = nullptr;
StaticQueue_t gConsoleRxQueueCb{};
std::uint8_t gConsoleRxStorage[consoleRxQueueLength * sizeof(ConsoleRxByte)]{};
std::uint8_t gConsoleRxByte{};
bool gConsoleRxLossPending = false; // Owned by the USART2 ISR once RX is armed.

enum class PrintMode : std::uint8_t {
    Live,
    Cmd,
    Silent,
};

struct TelemetryLogEntry {
    std::uint32_t seq{0U};
    TickType_t tick{0U};
    cubeSatLink::TelemetryPayload telem{};
};

struct ConsoleState {
    PrintMode mode{PrintMode::Live};

    // Telemetry log ring
    TelemetryLogEntry logRing[telemLogCapacity]{};
    std::size_t       logHead{0U};
    std::size_t       logCount{0U};
    std::uint32_t     logSeq{0U};

    // Line editor and command history
    char         lineBuf[cmdLineMaxLen]{};
    std::size_t  lineLen{0U};
    char         history[cmdHistoryCapacity][cmdLineMaxLen]{};
    std::size_t  historyHead{0U};
    std::size_t  historyCount{0U};
    std::size_t  historyOffset{0U};
    char         savedLineBuf[cmdLineMaxLen]{};
    std::size_t  savedLineLen{0U};
    std::uint8_t escState{0U};
    bool         discardLine{false};
    bool         ignoreLfAfterCr{false};

    // Mode and telemetry rate tracking
    bool          modePending{false};
    std::uint8_t  pendingMode{0U};
    TickType_t    modeSentTick{0U};
    bool          hasLastTelemTick{false};
    TickType_t    lastTelemTick{0U};
    std::uint32_t lastTelemDtMs{0U};
    bool          telemLineActive{false};
};

// Keep large buffers off the task stack to prevent stack overflow during vsnprintf.
ConsoleState gConsoleState{};
char gPrintBuf[printBufLen]{};

void resetConsoleState(ConsoleState& state) {
    state.mode = PrintMode::Live;
    // Reset the indices and lengths that make buffered entries visible.
    state.logHead = 0;
    state.logCount = 0;
    state.logSeq = 0;
    state.lineLen = 0;
    state.historyHead = 0;
    state.historyCount = 0;
    state.historyOffset = 0;
    state.savedLineLen = 0;
    state.escState = 0;
    state.discardLine = false;
    state.ignoreLfAfterCr = false;
    state.modePending = false;
    state.pendingMode = 0;
    state.modeSentTick = 0;
    state.hasLastTelemTick = false;
    state.lastTelemTick = 0;
    state.lastTelemDtMs = 0;
    state.telemLineActive = false;
}

void consoleWrite(const char* str, std::size_t len) {
    if (len == 0U) {
        return;
    }
    (void)HAL_UART_Transmit(
        &huart2,
        reinterpret_cast<const std::uint8_t*>(str),
        static_cast<std::uint16_t>(len),
        100U
    );
}

void consoleWrite(std::string_view str) {
    consoleWrite(str.data(), str.size());
}

void clearPromptAndTelemLine(ConsoleState& state) {
    if (state.telemLineActive) {
        // Clear prompt line, move cursor up 1 row, clear live telemetry line.
        consoleWrite("\r\x1b[2K\x1b[1A\r\x1b[2K");
        state.telemLineActive = false;
    } else {
        consoleWrite("\r\x1b[2K");
    }
}

void consolePrintf(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const int n = std::vsnprintf(gPrintBuf, sizeof(gPrintBuf), fmt, args);
    va_end(args);

    if (n > 0) {
        const auto len = (static_cast<std::size_t>(n) < sizeof(gPrintBuf))
                             ? static_cast<std::size_t>(n)
                             : (sizeof(gPrintBuf) - 1U);
        consoleWrite(gPrintBuf, len);
    }
}

void printPrompt(const ConsoleState& state) {
    consoleWrite("> ", 2U);
    if (state.lineLen > 0U) {
        consoleWrite(state.lineBuf, state.lineLen);
    }
}

const char* printModeName(PrintMode m) {
    switch (m) {
        case PrintMode::Live:   return "LIVE";
        case PrintMode::Cmd:    return "CMD";
        case PrintMode::Silent: return "SILENT";
    }
    return "?";
}

const char* satModeName(std::uint8_t mode) {
    switch (static_cast<cubeSatLink::SatMode>(mode)) {
        case cubeSatLink::SatMode::Safe:        return "Safe";
        case cubeSatLink::SatMode::Auto:        return "Auto";
        case cubeSatLink::SatMode::Manual:      return "Manual";
        case cubeSatLink::SatMode::Hibernation: return "Hibernation";
    }
    return "Unknown";
}

void printDivider() {
    consolePrintf("+------------------------------------------------------------------+\r\n");
}

void printHelp(const ConsoleState& state) {
    consolePrintf("\r\n");
    printDivider();
    consolePrintf("| CubeSat Ground Station CLI                  Output Mode: %-6s  |\r\n",
                  printModeName(state.mode));
    printDivider();
    consolePrintf(
        "  Uplink Commands (decimal or 0x.. hex):\r\n"
        "    ping                  Send Ping (expects Ack)\r\n"
        "    mode <0|1|2|3>        SetMode (0=Safe 1=Auto 2=Manual 3=Hibernation)\r\n"
        "    ctrl <arg0> <arg1>    ManualCtrl (arg0: 0..255, arg1: -32768..32767)\r\n"
        "    yaw <-%d..%d>     Manual yaw duty permille; 0 requests a controlled stop\r\n"
        "    status                Request actuator status (commanded values)\r\n"
        "    stop                  Cancel motion; retain panel holding PWM\r\n",
        static_cast<int>(cubeSatLink::manualYawLimitPermille),
        static_cast<int>(cubeSatLink::manualYawLimitPermille)
    );
    consolePrintf(
        "    estop                 Disable all actuator outputs and enter Safe\r\n"
        "    recover               Clear recoverable faults in Safe; stay Safe\r\n"
        "    panel <left|right> <-90..90>  Manual panel target, integer degrees\r\n"
        "    badcrc                Send Ping with corrupted CRC (VT-09)\r\n"
        "    send <id> [a0] [a1]   Send raw CommandPayload (cmd_id, arg0, arg1)\r\n"
        "\r\n"
    );
    consolePrintf(
        "  Telemetry & Diagnostics:\r\n"
        "    logs [n|all] | log    Show last n telemetry logs (default %u, max %u)\r\n"
        "    clear                 Clear stored telemetry logs\r\n"
        "    stats                 Print USART6 link & task statistics\r\n"
        "    last                  Print link stats + most recent telemetry\r\n"
        "\r\n",
        static_cast<unsigned>(defaultLogPrintCount),
        static_cast<unsigned>(telemLogCapacity)
    );
    consolePrintf(
        "  Display Modes & Help:\r\n"
        "    live | telem          Overwrite single-line live telemetry and print acks\r\n"
        "    cmd  | quiet          Pause live telemetry prints (still prints acks)\r\n"
        "    silent | none         Suppress all async RX prints\r\n"
        "    Up / Down             Recall previous commands\r\n"
        "    help | ?              Show this command reference\r\n"
    );
    printDivider();
}

void printTelemetryFields(const char* prefix, const cubeSatLink::TelemetryPayload& t) {
    consolePrintf(
        "%s mode=%u(%s) pitch=%d roll=%d yaw=%d ldr=[%u,%u,%u,%u,%u,%u,%u,%u]",
        prefix,
        static_cast<unsigned>(t.mode),
        satModeName(t.mode),
        static_cast<int>(t.pitchCdeg),
        static_cast<int>(t.rollCdeg),
        static_cast<int>(t.yawCdeg),
        static_cast<unsigned>(t.ldrFront[0]),
        static_cast<unsigned>(t.ldrFront[1]),
        static_cast<unsigned>(t.ldrFront[2]),
        static_cast<unsigned>(t.ldrFront[3]),
        static_cast<unsigned>(t.ldrFront[4]),
        static_cast<unsigned>(t.ldrFront[5]),
        static_cast<unsigned>(t.ldrFront[6]),
        static_cast<unsigned>(t.ldrFront[7])
    );
}

void printTelemetryLine(const char* prefix, const cubeSatLink::TelemetryPayload& t) {
    printTelemetryFields(prefix, t);
    consoleWrite("\r\n");
}

bool parseLong(const char* token, long& outVal) {
    if (token == nullptr || *token == '\0') {
        return false;
    }
    char* end = nullptr;
    const long val = std::strtol(token, &end, 0);
    if (end == token || *end != '\0') {
        return false;
    }
    outVal = val;
    return true;
}

void recordTelemetryLog(ConsoleState& state, const cubeSatLink::TelemetryPayload& t) {
    state.logRing[state.logHead] = TelemetryLogEntry{
        .seq   = ++state.logSeq,
        .tick  = xTaskGetTickCount(),
        .telem = t,
    };
    state.logHead = (state.logHead + 1U) % telemLogCapacity;
    if (state.logCount < telemLogCapacity) {
        ++state.logCount;
    }
}

void printLinkStats(const ConsoleState& state) {
    const gsCommsTask::Stats s = gsCommsTask::getStats();
    printDivider();
    consolePrintf(
        "| Link Statistics (Output Mode: %-6s)                            |\r\n",
        printModeName(state.mode)
    );
    printDivider();
    consolePrintf(
        "  RX Telemetry : %-8lu  TX Commands  : %-8lu\r\n"
        "  RX Acks      : %-8lu  TX Failed    : %-8lu\r\n"
        "  RX Dropped   : %-8lu  UART Errors  : %-8lu\r\n"
        "  RX Ignored   : %-8lu  Comms Stack  : %lu words free\r\n"
        "  Telem Logs   : %u / %u\r\n",
        static_cast<unsigned long>(s.rxTelem),
        static_cast<unsigned long>(s.txCmds),
        static_cast<unsigned long>(s.rxAcks),
        static_cast<unsigned long>(s.txFailed),
        static_cast<unsigned long>(s.rxDropped),
        static_cast<unsigned long>(s.uartErrors),
        static_cast<unsigned long>(s.rxIgnoredPkts),
        static_cast<unsigned long>(s.stackHighWaterWords),
        static_cast<unsigned>(state.logCount),
        static_cast<unsigned>(telemLogCapacity)
    );
    if (state.lastTelemDtMs > 0U) {
        const std::uint32_t hzTenths = (10000U + (state.lastTelemDtMs / 2U)) / state.lastTelemDtMs;
        consolePrintf("  Telem Rate   : %lu.%lu Hz (dt=%lu ms)\r\n",
                      static_cast<unsigned long>(hzTenths / 10U),
                      static_cast<unsigned long>(hzTenths % 10U),
                      static_cast<unsigned long>(state.lastTelemDtMs));
    }
    printDivider();
}

void printTelemetryLogs(const ConsoleState& state, std::size_t maxEntries) {
    if (state.logCount == 0U) {
        consolePrintf("No telemetry logs stored.\r\n");
        return;
    }

    const std::size_t count = (maxEntries < state.logCount) ? maxEntries : state.logCount;
    const std::size_t startIdx =
        (state.logHead + telemLogCapacity - count) % telemLogCapacity;

    if (count < state.logCount) {
        consolePrintf("Telemetry Logs (showing last %u of %u stored; use 'logs <n>' or 'logs all'):\r\n",
                      static_cast<unsigned>(count),
                      static_cast<unsigned>(state.logCount));
    } else {
        consolePrintf("Telemetry Logs (showing %u of %u stored):\r\n",
                      static_cast<unsigned>(count),
                      static_cast<unsigned>(state.logCount));
    }

    for (std::size_t i = 0U; i < count; ++i) {
        const TelemetryLogEntry& entry = state.logRing[(startIdx + i) % telemLogCapacity];
        const unsigned long ms = static_cast<unsigned long>(entry.tick * portTICK_PERIOD_MS);
        char prefix[32];
        std::snprintf(prefix, sizeof(prefix), "  [#%lu @%lums]",
                      static_cast<unsigned long>(entry.seq), ms);
        printTelemetryLine(prefix, entry.telem);
    }
}

void sendAndReportCommand(const cubeSatLink::CommandPayload& cmd, const char* label) {
    if (gsCommsTask::sendCommand(cmd)) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        consolePrintf("TX %s (id=0x%02X arg0=%u arg1=%d)\r\n",
                      label,
                      static_cast<unsigned>(cmd.cmdId),
                      static_cast<unsigned>(cmd.arg0),
                      static_cast<int>(cmd.arg1));
    } else {
        consolePrintf("TX queue full!\r\n");
    }
}

void redrawPromptLine(const ConsoleState& state) {
    consoleWrite("\r\x1b[2K", 5U);
    printPrompt(state);
}

void recordCommandHistory(ConsoleState& state) {
    bool hasNonSpace = false;
    for (std::size_t i = 0U; i < state.lineLen; ++i) {
        if (!std::isspace(static_cast<unsigned char>(state.lineBuf[i]))) {
            hasNonSpace = true;
            break;
        }
    }
    if (!hasNonSpace) {
        return;
    }

    if (state.historyCount > 0U) {
        const std::size_t lastIdx =
            (state.historyHead + cmdHistoryCapacity - 1U) % cmdHistoryCapacity;
        const char* lastEntry = state.history[lastIdx];
        if (std::strlen(lastEntry) == state.lineLen &&
            std::memcmp(lastEntry, state.lineBuf, state.lineLen) == 0) {
            return;
        }
    }

    std::memcpy(state.history[state.historyHead], state.lineBuf, state.lineLen);
    state.history[state.historyHead][state.lineLen] = '\0';
    state.historyHead = (state.historyHead + 1U) % cmdHistoryCapacity;
    if (state.historyCount < cmdHistoryCapacity) {
        ++state.historyCount;
    }
}

void recallHistory(ConsoleState& state, bool older) {
    if (state.historyCount == 0U) {
        return;
    }

    if (older) {
        if (state.historyOffset == 0U) {
            std::memcpy(state.savedLineBuf, state.lineBuf, state.lineLen);
            state.savedLineLen = state.lineLen;
        }
        if (state.historyOffset >= state.historyCount) {
            return;
        }
        ++state.historyOffset;
        const std::size_t idx =
            (state.historyHead + cmdHistoryCapacity - state.historyOffset) % cmdHistoryCapacity;
        const char* entry = state.history[idx];
        const std::size_t len = std::strlen(entry);
        std::memcpy(state.lineBuf, entry, len);
        state.lineLen = len;
        redrawPromptLine(state);
        return;
    }

    if (state.historyOffset == 0U) {
        return;
    }
    --state.historyOffset;
    if (state.historyOffset == 0U) {
        std::memcpy(state.lineBuf, state.savedLineBuf, state.savedLineLen);
        state.lineLen = state.savedLineLen;
    } else {
        const std::size_t idx =
            (state.historyHead + cmdHistoryCapacity - state.historyOffset) % cmdHistoryCapacity;
        const char* entry = state.history[idx];
        const std::size_t len = std::strlen(entry);
        std::memcpy(state.lineBuf, entry, len);
        state.lineLen = len;
    }
    redrawPromptLine(state);
}

void executeCommandLine(ConsoleState& state) {
    state.lineBuf[state.lineLen] = '\0';

    char* argv[5]{};
    std::size_t argc = 0U;
    char* p = state.lineBuf;

    // Tokenize lineBuf in-place on whitespace (up to 5 tokens).
    while (*p != '\0' && argc < 5U) {
        while (*p != '\0' && std::isspace(static_cast<unsigned char>(*p))) {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while (*p != '\0' && !std::isspace(static_cast<unsigned char>(*p))) {
            ++p;
        }
        if (*p != '\0') {
            *p++ = '\0';
        }
    }

    if (argc == 0U) {
        return;
    }

    for (char* c = argv[0]; *c != '\0'; ++c) {
        *c = static_cast<char>(std::tolower(static_cast<unsigned char>(*c)));
    }

    if (std::strcmp(argv[0], "help") == 0 || std::strcmp(argv[0], "?") == 0) {
        printHelp(state);
    } else if (std::strcmp(argv[0], "silent") == 0 || std::strcmp(argv[0], "none") == 0) {
        state.mode = PrintMode::Silent;
        consolePrintf("Switched to SILENT mode.\r\n");
    } else if (std::strcmp(argv[0], "cmd") == 0 || std::strcmp(argv[0], "quiet") == 0) {
        state.mode = PrintMode::Cmd;
        consolePrintf("Switched to CMD mode (telemetry paused).\r\n");
    } else if (std::strcmp(argv[0], "telem") == 0 || std::strcmp(argv[0], "live") == 0) {
        state.mode = PrintMode::Live;
        consolePrintf("Switched to LIVE mode.\r\n");
    } else if (std::strcmp(argv[0], "stats") == 0) {
        printLinkStats(state);
    } else if (std::strcmp(argv[0], "logs") == 0 || std::strcmp(argv[0], "log") == 0) {
        std::size_t count = defaultLogPrintCount;
        if (argc == 2U) {
            for (char* c = argv[1]; *c != '\0'; ++c) {
                *c = static_cast<char>(std::tolower(static_cast<unsigned char>(*c)));
            }
            if (std::strcmp(argv[1], "all") == 0) {
                count = state.logCount;
            } else {
                long n = 0;
                if (!parseLong(argv[1], n) || n <= 0) {
                    consolePrintf("Invalid log count (use a positive number or 'all').\r\n");
                    return;
                }
                count = static_cast<std::size_t>(n);
            }
        } else if (argc > 2U) {
            consolePrintf("Usage: logs [n|all]\r\n");
            return;
        }
        printTelemetryLogs(state, count);
    } else if (std::strcmp(argv[0], "clear") == 0) {
        state.logHead = 0U;
        state.logCount = 0U;
        consolePrintf("Cleared stored telemetry logs.\r\n");
    } else if (std::strcmp(argv[0], "last") == 0) {
        printLinkStats(state);
        if (state.logCount > 0U) {
            const std::size_t latestIdx =
                (state.logHead + telemLogCapacity - 1U) % telemLogCapacity;
            const TelemetryLogEntry& latest = state.logRing[latestIdx];
            const TickType_t ageMs =
                (xTaskGetTickCount() - latest.tick) * portTICK_PERIOD_MS;
            consolePrintf("Last telemetry (#%lu, %lu ms ago):\r\n",
                          static_cast<unsigned long>(latest.seq),
                          static_cast<unsigned long>(ageMs));
            printTelemetryLine(" ", latest.telem);
        } else {
            consolePrintf("No telemetry received yet.\r\n");
        }
    } else if (std::strcmp(argv[0], "ping") == 0) {
        sendAndReportCommand(
            {static_cast<std::uint8_t>(cubeSatLink::CmdId::Ping), 1U, 0},
            "PING"
        );
    } else if (std::strcmp(argv[0], "mode") == 0 && argc == 2U) {
        long modeVal = 0;
        if (!parseLong(argv[1], modeVal) || modeVal < 0 ||
            modeVal > static_cast<long>(cubeSatLink::SatMode::Hibernation)) {
            consolePrintf("Invalid mode value (0..3).\r\n");
        } else {
            state.modePending = true;
            state.pendingMode = static_cast<std::uint8_t>(modeVal);
            state.modeSentTick = xTaskGetTickCount();
            sendAndReportCommand(
                {static_cast<std::uint8_t>(cubeSatLink::CmdId::SetMode),
                 static_cast<std::uint8_t>(modeVal), 0},
                "SET_MODE"
            );
        }
    } else if (std::strcmp(argv[0], "yaw") == 0 && argc == 2U) {
        long dutyPermille = 0;
        if (!parseLong(argv[1], dutyPermille) ||
            dutyPermille < -cubeSatLink::manualYawLimitPermille ||
            dutyPermille > cubeSatLink::manualYawLimitPermille) {
            consolePrintf("Invalid yaw duty (-%d..%d permille).\r\n",
                          static_cast<int>(cubeSatLink::manualYawLimitPermille),
                          static_cast<int>(cubeSatLink::manualYawLimitPermille));
        } else {
            sendAndReportCommand(
                {static_cast<std::uint8_t>(cubeSatLink::CmdId::ManualYaw),
                 0,
                 static_cast<std::int16_t>(dutyPermille)},
                "MANUAL_YAW"
            );
        }
    } else if (std::strcmp(argv[0], "panel") == 0 && argc == 3U) {
        long degrees = 0;
        const bool left = std::strcmp(argv[1], "left") == 0;
        const bool right = std::strcmp(argv[1], "right") == 0;
        if ((!left && !right) || !parseLong(argv[2], degrees) ||
            degrees < -cubeSatLink::manualPanelLimitCdeg / 100 ||
            degrees > cubeSatLink::manualPanelLimitCdeg / 100) {
            consolePrintf("Usage: panel <left|right> <-90..90 integer degrees>\r\n");
        } else {
            sendAndReportCommand(
                {static_cast<std::uint8_t>(cubeSatLink::CmdId::ManualPanel),
                 static_cast<std::uint8_t>(right ? 1 : 0),
                 static_cast<std::int16_t>(degrees * 100)},
                "MANUAL_PANEL"
            );
        }
    } else if (argc == 1U &&
               (std::strcmp(argv[0], "status") == 0 || std::strcmp(argv[0], "stop") == 0 ||
                std::strcmp(argv[0], "estop") == 0 || std::strcmp(argv[0], "recover") == 0)) {
        const auto id =
            (std::strcmp(argv[0], "status") == 0)
                ? cubeSatLink::CmdId::GetStatus
                : (std::strcmp(argv[0], "stop") == 0)
                      ? cubeSatLink::CmdId::StopMotion
                      : (std::strcmp(argv[0], "estop") == 0)
                            ? cubeSatLink::CmdId::EmergencyDisable
                            : cubeSatLink::CmdId::ClearFaults;
        sendAndReportCommand({static_cast<std::uint8_t>(id), 0, 0}, argv[0]);
    } else if (argc == 1U && std::strcmp(argv[0], "badcrc") == 0) {
        if (gsCommsTask::sendCorruptedFrame()) {
            consolePrintf("TX BAD_CRC_PING (corrupted CRC; expect no ACK).\r\n");
        } else {
            consolePrintf("TX BAD_CRC_PING failed (comms not ready).\r\n");
        }
    } else if (std::strcmp(argv[0], "ctrl") == 0 && argc == 3U) {
        long arg0 = 0;
        long arg1 = 0;
        if (!parseLong(argv[1], arg0) || !parseLong(argv[2], arg1) ||
            arg0 < 0 || arg0 > 255 || arg1 < -32768 || arg1 > 32767) {
            consolePrintf("Invalid ctrl args (arg0: 0..255, arg1: -32768..32767).\r\n");
        } else {
            sendAndReportCommand(
                {static_cast<std::uint8_t>(cubeSatLink::CmdId::ManualCtrl),
                 static_cast<std::uint8_t>(arg0), static_cast<std::int16_t>(arg1)},
                "MANUAL_CTRL"
            );
        }
    } else if (std::strcmp(argv[0], "send") == 0 && argc >= 2U && argc <= 4U) {
        long cmdId = 0;
        long arg0 = 0;
        long arg1 = 0;
        if (!parseLong(argv[1], cmdId) || cmdId < 0 || cmdId > 255 ||
            (argc >= 3U && (!parseLong(argv[2], arg0) || arg0 < 0 || arg0 > 255)) ||
            (argc >= 4U && (!parseLong(argv[3], arg1) || arg1 < -32768 || arg1 > 32767))) {
            consolePrintf("Usage: send <id:0..255> [arg0:0..255] [arg1:-32768..32767]\r\n");
        } else {
            sendAndReportCommand(
                {static_cast<std::uint8_t>(cmdId),
                 static_cast<std::uint8_t>(arg0), static_cast<std::int16_t>(arg1)},
                "CMD"
            );
        }
    } else {
        consolePrintf("Unknown or malformed command. Type 'help'.\r\n");
    }
}

void processConsoleByte(ConsoleState& state, ConsoleRxByte input) {
    if (input.followsLoss) {
        state.lineLen = 0U;
        state.discardLine = true;
        state.ignoreLfAfterCr = false;
        state.escState = 0U;
        state.historyOffset = 0U;
        state.savedLineLen = 0U;
    }

    const std::uint8_t ch = input.value;
    if (state.ignoreLfAfterCr) {
        state.ignoreLfAfterCr = false;
        if (ch == '\n') {
            return;
        }
    }

    if (ch == '\r' || ch == '\n') {
        state.ignoreLfAfterCr = ch == '\r';
        state.escState = 0U;
        if (state.telemLineActive) {
            clearPromptAndTelemLine(state);
            printPrompt(state);
        }
        consoleWrite("\r\n", 2U);
        if (state.discardLine) {
            consolePrintf("Console input lost or too long. Re-enter command.\r\n");
        } else {
            recordCommandHistory(state);
            executeCommandLine(state);
        }
        state.lineLen = 0U;
        state.discardLine = false;
        state.historyOffset = 0U;
        state.savedLineLen = 0U;
        printPrompt(state);
        return;
    }

    if (state.discardLine) {
        return;
    }

    // Decode ANSI CSI/SS3 escape sequences (states 1..3) so Up/Down recall history
    // and unhandled multi-byte parameter sequences are consumed without echoing.
    if (state.escState == 1U) {
        if (ch == '[' || ch == 'O') {
            state.escState = 2U;
            return;
        }
        state.escState = 0U;
    } else if (state.escState == 2U) {
        if (ch >= 0x30U && ch <= 0x3FU) {
            state.escState = 3U;
            return;
        }
        state.escState = 0U;
        if (ch == 'A') {
            recallHistory(state, true);
        } else if (ch == 'B') {
            recallHistory(state, false);
        }
        return;
    } else if (state.escState == 3U) {
        if ((ch >= 0x40U && ch <= 0x7EU) || ch < 0x20U || ch > 0x3FU) {
            state.escState = 0U;
        }
        return;
    }

    if (ch == 0x1BU) {
        state.escState = 1U;
        return;
    }

    if (ch == '\b' || ch == 0x7FU) {
        if (state.lineLen > 0U) {
            --state.lineLen;
            consoleWrite("\b \b", 3U);
        }
        state.historyOffset = 0U;
        state.savedLineLen = 0U;
    } else if (ch >= 0x20U && ch <= 0x7EU) {
        if (state.lineLen == cmdLineMaxLen - 1U) {
            state.lineLen = 0U;
            state.discardLine = true;
            state.historyOffset = 0U;
            state.savedLineLen = 0U;
            return;
        }
        state.lineBuf[state.lineLen++] = static_cast<char>(ch);
        state.historyOffset = 0U;
        state.savedLineLen = 0U;
        consoleWrite(reinterpret_cast<const char*>(&ch), 1U);
    }
}

void drainConsoleInput(ConsoleState& state) {
    // Leave time for telemetry, acknowledgements and the heartbeat during long pastes.
    for (std::size_t i = 0U; i < maxConsoleRxBytesPerCycle; ++i) {
        ConsoleRxByte input{};
        if (xQueueReceive(gConsoleRxQueue, &input, 0U) != pdTRUE) {
            break;
        }
        processConsoleByte(state, input);
    }
}

void drainLinkRx(ConsoleState& state) {
    // Explicit diagnostic replies remain visible even with periodic telemetry silenced.
    while (const auto result = gsCommsTask::receiveCommandResult(0)) {
        clearPromptAndTelemLine(state);
        consolePrintf(
            "[RESULT] cmd=0x%02X %s\r\n",
            static_cast<unsigned>((*result)[0]),
            ((*result)[1] == static_cast<std::uint8_t>(cubeSatLink::Result::Accepted))
                ? "accepted"
                : "rejected"
        );
        printPrompt(state);
    }

    if (const auto status = gsCommsTask::receiveActuatorStatus(0)) {
        const auto& s = *status;
        constexpr const char* wheelStates[]{"Disabled", "Ready", "Driving", "Fault"};
        constexpr const char* panelStates[]{"Disabled", "Ready", "Waiting", "Moving", "Holding", "Fault"};
        constexpr const char* faults[]{"None", "Emergency", "Driver", "Power"};
        constexpr const char* policies[]{"Staggered", "CurrentBudget"};
        constexpr const char* powerFaults[]{"None", "ActivityTimeout"};
        const auto name = [](std::uint8_t value, const auto& names) {
            return (value < std::size(names)) ? names[value] : "Unknown";
        };

        clearPromptAndTelemLine(state);
        consolePrintf(
            "[STATUS] mode=%s sampled_ms=%lu generation=%lu (commanded, not measured)\r\n",
            satModeName(s.mode),
            static_cast<unsigned long>(s.capturedAtMs),
            static_cast<unsigned long>(s.modeGeneration)
        );
        consolePrintf(
            "  wheel=%s fault=%s duty=%d permille ready=%u waiting=%u expired=%u denied=%u\r\n",
            name(s.wheelState, wheelStates),
            name(s.wheelFault, faults),
            static_cast<int>(s.wheelDutyPermille),
            s.wheelFlags & 1U,
            (s.wheelFlags >> 1U) & 1U,
            (s.wheelFlags >> 2U) & 1U,
            (s.wheelFlags >> 3U) & 1U
        );
        for (unsigned i = 0U; i < 2U; ++i) {
            const auto& p = s.panels[i];
            consolePrintf(
                "  %s=%s fault=%s target=%d commanded=%d cdeg ready=%u pwm=%u expired=%u denied=%u\r\n",
                (i == 0U) ? "left" : "right",
                name(p.state, panelStates),
                name(p.fault, faults),
                static_cast<int>(p.targetAngleCdeg),
                static_cast<int>(p.commandedAngleCdeg),
                p.flags & 1U,
                (p.flags >> 1U) & 1U,
                (p.flags >> 2U) & 1U,
                (p.flags >> 3U) & 1U
            );
        }
        consolePrintf(
            "  power policy=%s fault=%s configured=%u permitted=%u active=0x%02X revoked=0x%02X denied=%lu\r\n",
            name(s.powerPolicy, policies),
            name(s.powerFault, powerFaults),
            s.powerFlags & 1U,
            (s.powerFlags >> 1U) & 1U,
            static_cast<unsigned>(s.activeMask),
            static_cast<unsigned>(s.revokedMask),
            static_cast<unsigned long>(s.deniedRequests)
        );
        if (s.mode == static_cast<std::uint8_t>(cubeSatLink::SatMode::Auto)) {
            constexpr const char* autoYawStates[] = {"unavailable", "inhibited", "acquiring", "aligned"};
            const auto autoYawState =
                (s.wheelFlags >> cubeSatLink::autoYawStateShift) & cubeSatLink::autoYawStateMask;
            const bool exhausted = (s.wheelFlags & cubeSatLink::autoYawBudgetExhaustedFlag) != 0;
            consolePrintf("  Auto yaw: %s\r\n", exhausted ? "budget exhausted" : autoYawStates[autoYawState]);
        }
        if ((s.powerFlags & 4U) != 0U) {
            consolePrintf("  reserved estimate=%lu mA (not measured)\r\n", static_cast<unsigned long>(s.reservedMa));
        } else {
            consolePrintf("  current estimate unavailable\r\n");
        }
        printPrompt(state);
    }

    while (auto ack = gsCommsTask::receiveAck(0U)) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        if (state.mode != PrintMode::Silent) {
            clearPromptAndTelemLine(state);
            consolePrintf(
                "[ACK] cmd=0x%02X arg0=%u arg1=%d\r\n",
                static_cast<unsigned>(ack->cmdId),
                static_cast<unsigned>(ack->arg0),
                static_cast<int>(ack->arg1)
            );
            printPrompt(state);
        }
    }

    while (auto telem = gsCommsTask::receiveTelemetry(0U)) {
        const TickType_t nowTick = xTaskGetTickCount();
        if (state.hasLastTelemTick) {
            state.lastTelemDtMs =
                static_cast<std::uint32_t>((nowTick - state.lastTelemTick) * portTICK_PERIOD_MS);
        }
        state.lastTelemTick = nowTick;
        state.hasLastTelemTick = true;

        recordTelemetryLog(state, *telem);

        if (state.modePending && telem->mode == state.pendingMode) {
            const std::uint32_t latencyMs =
                static_cast<std::uint32_t>((nowTick - state.modeSentTick) * portTICK_PERIOD_MS);
            state.modePending = false;
            if (state.mode != PrintMode::Silent) {
                clearPromptAndTelemLine(state);
                consolePrintf("[MODE] Transitioned to %s in %lu ms\r\n",
                              satModeName(telem->mode), static_cast<unsigned long>(latencyMs));
                printPrompt(state);
            }
        }

        if (state.mode == PrintMode::Live) {
            const gsCommsTask::Stats s = gsCommsTask::getStats();
            const std::uint32_t dtMs = state.lastTelemDtMs;
            const std::uint32_t hzTenths =
                (dtMs > 0U) ? ((10000U + (dtMs / 2U)) / dtMs) : 0U;
            clearPromptAndTelemLine(state);
            // Disable terminal auto-wrap (DECAWM) so narrow terminals clip rather than wrapping
            // onto a second row, keeping cursor-up overwrite strictly single-line.
            consoleWrite("\x1b[?7l");
            consolePrintf("[TELEM #%lu dt=%lums %lu.%luHz]",
                          static_cast<unsigned long>(s.rxTelem),
                          static_cast<unsigned long>(dtMs),
                          static_cast<unsigned long>(hzTenths / 10U),
                          static_cast<unsigned long>(hzTenths % 10U));
            printTelemetryFields("", *telem);
            consoleWrite("\x1b[?7h\r\n");
            state.telemLineActive = true;
            printPrompt(state);
        }
    }
}

void runGroundStation(void*) {
    resetConsoleState(gConsoleState);
    // Discard bytes received before the console task and its queue are ready.
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    if (HAL_UART_Receive_IT(&huart2, &gConsoleRxByte, 1U) != HAL_OK) {
        Error_Handler();
    }
    printHelp(gConsoleState);
    printPrompt(gConsoleState);

    std::uint32_t loopCount = 0U;
    TickType_t nextWake = xTaskGetTickCount();

    for (;;) {
        drainConsoleInput(gConsoleState);
        drainLinkRx(gConsoleState);

        ++loopCount;
        if ((loopCount % ledDivisor) == 0U) {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }

        vTaskDelayUntil(&nextWake, loopPeriod);
    }
}

} // namespace

extern "C" void GroundStation_Init(void) {
    gConsoleRxQueue = xQueueCreateStatic(
        consoleRxQueueLength,
        sizeof(ConsoleRxByte),
        gConsoleRxStorage,
        &gConsoleRxQueueCb
    );
    if (gConsoleRxQueue == nullptr) {
        Error_Handler();
    }
    if (xTaskCreateStatic(
            runGroundStation,
            "ground_stn",
            stackWords,
            nullptr,
            priority,
            gGsTaskStack,
            &gGsTaskCb
        ) == nullptr) {
        Error_Handler();
    }
}

extern "C" void GroundStation_OnConsoleRxCplt(void) {
    // HAL can dispatch completion before the error callback. Let the error path rearm RX.
    if (HAL_UART_GetError(&huart2) != HAL_UART_ERROR_NONE) {
        return;
    }

    const ConsoleRxByte input{gConsoleRxByte, gConsoleRxLossPending};
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    // Tag the next byte that fits so the consumer sees the gap at its exact queue position.
    gConsoleRxLossPending =
        xQueueSendFromISR(gConsoleRxQueue, &input, &higherPriorityTaskWoken) != pdTRUE;
    (void)HAL_UART_Receive_IT(&huart2, &gConsoleRxByte, 1U);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

extern "C" void GroundStation_OnConsoleError(void) {
    gConsoleRxLossPending = true;
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    if (huart2.RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(&huart2, &gConsoleRxByte, 1U);
    }
}

