/**
 * @file ground_station.cpp
 * @brief Interactive UART2 console task for the Ground Station Nucleo (mirrors test_transceiver.py).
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

namespace {

constexpr std::size_t kStackWords       = 768U;
constexpr UBaseType_t kPriority         = static_cast<UBaseType_t>(osPriorityNormal);
constexpr TickType_t kLoopPeriod        = pdMS_TO_TICKS(20U);
constexpr std::uint32_t kLedDivisor     = 25U; // 25 * 20 ms = 500 ms heartbeat blink
constexpr std::size_t kCmdLineMaxLen    = 96U;
constexpr std::size_t kPrintBufLen      = 512U;
constexpr std::size_t kTelemLogCapacity = 32U;
constexpr UBaseType_t kConsoleRxQueueLength = 512U;
constexpr std::size_t kMaxConsoleRxBytesPerCycle = 128U;

StaticTask_t g_gs_task_cb{};
StackType_t g_gs_task_stack[kStackWords]{};

struct ConsoleRxByte {
    std::uint8_t value;
    bool follows_loss;
};

QueueHandle_t g_console_rx_queue = nullptr;
StaticQueue_t g_console_rx_queue_cb{};
std::uint8_t g_console_rx_storage[kConsoleRxQueueLength * sizeof(ConsoleRxByte)]{};
std::uint8_t g_console_rx_byte{};
bool g_console_rx_loss_pending = false; // Owned by the USART2 ISR once RX is armed.

enum class PrintMode : std::uint8_t {
    Live,
    Cmd,
    Silent,
};

struct TelemetryLogEntry {
    std::uint32_t seq{0U};
    TickType_t tick{0U};
    CubeSatLink::TelemetryPayload telem{};
};

struct ConsoleState {
    PrintMode mode{PrintMode::Live};
    TelemetryLogEntry log_ring[kTelemLogCapacity]{};
    std::size_t log_head{0U};
    std::size_t log_count{0U};
    std::uint32_t log_seq{0U};
    char line_buf[kCmdLineMaxLen]{};
    std::size_t line_len{0U};
    bool discard_line{false};
    bool ignore_lf_after_cr{false};
};

// Keep large buffers off the task stack to prevent stack overflow during vsnprintf.
ConsoleState g_console_state{};
char g_print_buf[kPrintBufLen]{};

void ConsoleWrite(const char* str, std::size_t len) {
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

void ConsolePrintf(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const int n = std::vsnprintf(g_print_buf, sizeof(g_print_buf), fmt, args);
    va_end(args);

    if (n > 0) {
        const auto len = (static_cast<std::size_t>(n) < sizeof(g_print_buf))
                             ? static_cast<std::size_t>(n)
                             : (sizeof(g_print_buf) - 1U);
        ConsoleWrite(g_print_buf, len);
    }
}

void PrintPrompt(const ConsoleState& state) {
    ConsoleWrite("> ", 2U);
    if (state.line_len > 0U) {
        ConsoleWrite(state.line_buf, state.line_len);
    }
}

const char* PrintModeName(PrintMode m) {
    switch (m) {
        case PrintMode::Live:   return "LIVE";
        case PrintMode::Cmd:    return "CMD";
        case PrintMode::Silent: return "SILENT";
    }
    return "?";
}

const char* SatModeName(std::uint8_t mode) {
    switch (static_cast<CubeSatLink::SatMode>(mode)) {
        case CubeSatLink::SatMode::Safe:        return "Safe";
        case CubeSatLink::SatMode::Auto:        return "Auto";
        case CubeSatLink::SatMode::Manual:      return "Manual";
        case CubeSatLink::SatMode::Hibernation: return "Hibernation";
    }
    return "Unknown";
}

void PrintDivider() {
    ConsolePrintf("+------------------------------------------------------------------+\r\n");
}

void PrintHelp(const ConsoleState& state) {
    ConsolePrintf("\r\n");
    PrintDivider();
    ConsolePrintf("| CubeSat Ground Station CLI                  Output Mode: %-6s  |\r\n",
                  PrintModeName(state.mode));
    PrintDivider();
    ConsolePrintf(
        "  Uplink Commands (decimal or 0x.. hex):\r\n"
        "    ping                  Send Ping (expects Ack)\r\n"
        "    mode <0|1|2|3>        SetMode (0=Safe 1=Auto 2=Manual 3=Hibernation)\r\n"
        "    ctrl <arg0> <arg1>    ManualCtrl (arg0: 0..255, arg1: -32768..32767)\r\n"
        "    send <id> [a0] [a1]   Send raw CommandPayload (cmd_id, arg0, arg1)\r\n"
        "\r\n"
    );
    ConsolePrintf(
        "  Telemetry & Diagnostics:\r\n"
        "    logs [n] | log [n]    Show last n telemetry logs (max %u, default all)\r\n"
        "    clear                 Clear stored telemetry logs\r\n"
        "    stats                 Print USART1 link & task statistics\r\n"
        "    last                  Print link stats + most recent telemetry\r\n"
        "\r\n",
        static_cast<unsigned>(kTelemLogCapacity)
    );
    ConsolePrintf(
        "  Display Modes & Help:\r\n"
        "    live | telem          Print all incoming telemetry and acks\r\n"
        "    cmd  | quiet          Pause live telemetry prints (still prints acks)\r\n"
        "    silent | none         Suppress all async RX prints\r\n"
        "    help | ?              Show this command reference\r\n"
    );
    PrintDivider();
}

void PrintTelemetryLine(const char* prefix, const CubeSatLink::TelemetryPayload& t) {
    ConsolePrintf(
        "%s mode=%u(%s) pitch=%d roll=%d yaw=%d ldr=[%u,%u,%u,%u] bus=%umV\r\n",
        prefix,
        static_cast<unsigned>(t.mode),
        SatModeName(t.mode),
        static_cast<int>(t.pitch_cdeg),
        static_cast<int>(t.roll_cdeg),
        static_cast<int>(t.yaw_cdeg),
        static_cast<unsigned>(t.ldr_front[0]),
        static_cast<unsigned>(t.ldr_front[1]),
        static_cast<unsigned>(t.ldr_front[2]),
        static_cast<unsigned>(t.ldr_front[3]),
        static_cast<unsigned>(t.bus_mv)
    );
}

bool ParseLong(const char* token, long& out_val) {
    if (token == nullptr || *token == '\0') {
        return false;
    }
    char* end = nullptr;
    const long val = std::strtol(token, &end, 0);
    if (end == token || *end != '\0') {
        return false;
    }
    out_val = val;
    return true;
}

void RecordTelemetryLog(ConsoleState& state, const CubeSatLink::TelemetryPayload& t) {
    state.log_ring[state.log_head] = TelemetryLogEntry{
        .seq   = ++state.log_seq,
        .tick  = xTaskGetTickCount(),
        .telem = t,
    };
    state.log_head = (state.log_head + 1U) % kTelemLogCapacity;
    if (state.log_count < kTelemLogCapacity) {
        ++state.log_count;
    }
}

void PrintLinkStats(const ConsoleState& state) {
    const GsCommsTask::Stats s = GsCommsTask::get_stats();
    PrintDivider();
    ConsolePrintf(
        "| Link Statistics (Output Mode: %-6s)                            |\r\n",
        PrintModeName(state.mode)
    );
    PrintDivider();
    ConsolePrintf(
        "  RX Telemetry : %-8lu  TX Commands  : %-8lu\r\n"
        "  RX Acks      : %-8lu  TX Failed    : %-8lu\r\n"
        "  RX Dropped   : %-8lu  UART Errors  : %-8lu\r\n"
        "  RX Ignored   : %-8lu  Comms Stack  : %lu words free\r\n"
        "  Telem Logs   : %u / %u\r\n",
        static_cast<unsigned long>(s.rx_telem),
        static_cast<unsigned long>(s.tx_cmds),
        static_cast<unsigned long>(s.rx_acks),
        static_cast<unsigned long>(s.tx_failed),
        static_cast<unsigned long>(s.rx_dropped),
        static_cast<unsigned long>(s.uart_errors),
        static_cast<unsigned long>(s.rx_ignored_pkts),
        static_cast<unsigned long>(s.stack_high_water_words),
        static_cast<unsigned>(state.log_count),
        static_cast<unsigned>(kTelemLogCapacity)
    );
    PrintDivider();
}

void PrintTelemetryLogs(const ConsoleState& state, std::size_t max_entries) {
    if (state.log_count == 0U) {
        ConsolePrintf("No telemetry logs stored.\r\n");
        return;
    }

    const std::size_t count = (max_entries < state.log_count) ? max_entries : state.log_count;
    const std::size_t start_idx =
        (state.log_head + kTelemLogCapacity - count) % kTelemLogCapacity;

    ConsolePrintf("Telemetry Logs (showing %u of %u stored):\r\n",
                  static_cast<unsigned>(count),
                  static_cast<unsigned>(state.log_count));

    for (std::size_t i = 0U; i < count; ++i) {
        const TelemetryLogEntry& entry = state.log_ring[(start_idx + i) % kTelemLogCapacity];
        const unsigned long ms = static_cast<unsigned long>(entry.tick * portTICK_PERIOD_MS);
        char prefix[32];
        std::snprintf(prefix, sizeof(prefix), "  [#%lu @%lums]",
                      static_cast<unsigned long>(entry.seq), ms);
        PrintTelemetryLine(prefix, entry.telem);
    }
}

void SendAndReportCommand(const CubeSatLink::CommandPayload& cmd, const char* label) {
    if (GsCommsTask::send_command(cmd)) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        ConsolePrintf("TX %s (id=0x%02X arg0=%u arg1=%d)\r\n",
                      label,
                      static_cast<unsigned>(cmd.cmd_id),
                      static_cast<unsigned>(cmd.arg0),
                      static_cast<int>(cmd.arg1));
    } else {
        ConsolePrintf("TX queue full!\r\n");
    }
}

void ExecuteCommandLine(ConsoleState& state) {
    state.line_buf[state.line_len] = '\0';

    char* argv[5]{};
    std::size_t argc = 0U;
    char* p = state.line_buf;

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
        PrintHelp(state);
    } else if (std::strcmp(argv[0], "silent") == 0 || std::strcmp(argv[0], "none") == 0) {
        state.mode = PrintMode::Silent;
        ConsolePrintf("Switched to SILENT mode.\r\n");
    } else if (std::strcmp(argv[0], "cmd") == 0 || std::strcmp(argv[0], "quiet") == 0) {
        state.mode = PrintMode::Cmd;
        ConsolePrintf("Switched to CMD mode (telemetry paused).\r\n");
    } else if (std::strcmp(argv[0], "telem") == 0 || std::strcmp(argv[0], "live") == 0) {
        state.mode = PrintMode::Live;
        ConsolePrintf("Switched to LIVE mode.\r\n");
    } else if (std::strcmp(argv[0], "stats") == 0) {
        PrintLinkStats(state);
    } else if (std::strcmp(argv[0], "logs") == 0 || std::strcmp(argv[0], "log") == 0) {
        std::size_t count = state.log_count;
        if (argc == 2U) {
            long n = 0;
            if (!ParseLong(argv[1], n) || n <= 0) {
                ConsolePrintf("Invalid log count.\r\n");
                return;
            }
            count = static_cast<std::size_t>(n);
        }
        PrintTelemetryLogs(state, count);
    } else if (std::strcmp(argv[0], "clear") == 0) {
        state.log_head = 0U;
        state.log_count = 0U;
        ConsolePrintf("Cleared stored telemetry logs.\r\n");
    } else if (std::strcmp(argv[0], "last") == 0) {
        PrintLinkStats(state);
        if (state.log_count > 0U) {
            const std::size_t latest_idx =
                (state.log_head + kTelemLogCapacity - 1U) % kTelemLogCapacity;
            const TelemetryLogEntry& latest = state.log_ring[latest_idx];
            const TickType_t age_ms =
                (xTaskGetTickCount() - latest.tick) * portTICK_PERIOD_MS;
            ConsolePrintf("Last telemetry (#%lu, %lu ms ago):\r\n",
                          static_cast<unsigned long>(latest.seq),
                          static_cast<unsigned long>(age_ms));
            PrintTelemetryLine(" ", latest.telem);
        } else {
            ConsolePrintf("No telemetry received yet.\r\n");
        }
    } else if (std::strcmp(argv[0], "ping") == 0) {
        SendAndReportCommand(
            {static_cast<std::uint8_t>(CubeSatLink::CmdId::Ping), 1U, 0},
            "PING"
        );
    } else if (std::strcmp(argv[0], "mode") == 0 && argc == 2U) {
        long mode_val = 0;
        if (!ParseLong(argv[1], mode_val) || mode_val < 0 ||
            mode_val > static_cast<long>(CubeSatLink::SatMode::Hibernation)) {
            ConsolePrintf("Invalid mode value (0..3).\r\n");
        } else {
            SendAndReportCommand(
                {static_cast<std::uint8_t>(CubeSatLink::CmdId::SetMode),
                 static_cast<std::uint8_t>(mode_val), 0},
                "SET_MODE"
            );
        }
    } else if (std::strcmp(argv[0], "ctrl") == 0 && argc == 3U) {
        long arg0 = 0;
        long arg1 = 0;
        if (!ParseLong(argv[1], arg0) || !ParseLong(argv[2], arg1) ||
            arg0 < 0 || arg0 > 255 || arg1 < -32768 || arg1 > 32767) {
            ConsolePrintf("Invalid ctrl args (arg0: 0..255, arg1: -32768..32767).\r\n");
        } else {
            SendAndReportCommand(
                {static_cast<std::uint8_t>(CubeSatLink::CmdId::ManualCtrl),
                 static_cast<std::uint8_t>(arg0), static_cast<std::int16_t>(arg1)},
                "MANUAL_CTRL"
            );
        }
    } else if (std::strcmp(argv[0], "send") == 0 && argc >= 2U && argc <= 4U) {
        long cmd_id = 0;
        long arg0 = 0;
        long arg1 = 0;
        if (!ParseLong(argv[1], cmd_id) || cmd_id < 0 || cmd_id > 255 ||
            (argc >= 3U && (!ParseLong(argv[2], arg0) || arg0 < 0 || arg0 > 255)) ||
            (argc >= 4U && (!ParseLong(argv[3], arg1) || arg1 < -32768 || arg1 > 32767))) {
            ConsolePrintf("Usage: send <id:0..255> [arg0:0..255] [arg1:-32768..32767]\r\n");
        } else {
            SendAndReportCommand(
                {static_cast<std::uint8_t>(cmd_id),
                 static_cast<std::uint8_t>(arg0), static_cast<std::int16_t>(arg1)},
                "CMD"
            );
        }
    } else {
        ConsolePrintf("Unknown or malformed command. Type 'help'.\r\n");
    }
}

void ProcessConsoleByte(ConsoleState& state, ConsoleRxByte input) {
    if (input.follows_loss) {
        state.line_len = 0U;
        state.discard_line = true;
        state.ignore_lf_after_cr = false;
    }

    const std::uint8_t ch = input.value;
    if (state.ignore_lf_after_cr) {
        state.ignore_lf_after_cr = false;
        if (ch == '\n') {
            return;
        }
    }

    if (ch == '\r' || ch == '\n') {
        state.ignore_lf_after_cr = ch == '\r';
        ConsoleWrite("\r\n", 2U);
        if (state.discard_line) {
            ConsolePrintf("Console input lost or too long. Re-enter command.\r\n");
        } else {
            ExecuteCommandLine(state);
        }
        state.line_len = 0U;
        state.discard_line = false;
        PrintPrompt(state);
        return;
    }

    if (state.discard_line) {
        return;
    }

    if (ch == '\b' || ch == 0x7FU) {
        if (state.line_len > 0U) {
            --state.line_len;
            ConsoleWrite("\b \b", 3U);
        }
    } else if (ch >= 0x20U && ch <= 0x7EU) {
        if (state.line_len == kCmdLineMaxLen - 1U) {
            state.line_len = 0U;
            state.discard_line = true;
            return;
        }
        state.line_buf[state.line_len++] = static_cast<char>(ch);
        ConsoleWrite(reinterpret_cast<const char*>(&ch), 1U);
    }
}

void DrainConsoleInput(ConsoleState& state) {
    // Leave time for telemetry, acknowledgements and the heartbeat during long pastes.
    for (std::size_t i = 0U; i < kMaxConsoleRxBytesPerCycle; ++i) {
        ConsoleRxByte input{};
        if (xQueueReceive(g_console_rx_queue, &input, 0U) != pdTRUE) {
            break;
        }
        ProcessConsoleByte(state, input);
    }
}

void DrainLinkRx(ConsoleState& state) {
    while (auto ack = GsCommsTask::receive_ack(0U)) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        if (state.mode != PrintMode::Silent) {
            ConsolePrintf(
                "\r\x1b[2K[ACK] cmd=0x%02X arg0=%u arg1=%d\r\n",
                static_cast<unsigned>(ack->cmd_id),
                static_cast<unsigned>(ack->arg0),
                static_cast<int>(ack->arg1)
            );
            PrintPrompt(state);
        }
    }

    while (auto telem = GsCommsTask::receive_telemetry(0U)) {
        RecordTelemetryLog(state, *telem);

        if (state.mode == PrintMode::Live) {
            const GsCommsTask::Stats s = GsCommsTask::get_stats();
            ConsolePrintf("\r\x1b[2K[TELEM #%lu]", static_cast<unsigned long>(s.rx_telem));
            PrintTelemetryLine("", *telem);
            PrintPrompt(state);
        }
    }
}

void RunGroundStation(void*) {
    g_console_state = ConsoleState{};
    // Discard bytes received before the console task and its queue are ready.
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    if (HAL_UART_Receive_IT(&huart2, &g_console_rx_byte, 1U) != HAL_OK) {
        Error_Handler();
    }
    PrintHelp(g_console_state);
    PrintPrompt(g_console_state);

    std::uint32_t loop_count = 0U;
    TickType_t next_wake = xTaskGetTickCount();

    for (;;) {
        DrainConsoleInput(g_console_state);
        DrainLinkRx(g_console_state);

        ++loop_count;
        if ((loop_count % kLedDivisor) == 0U) {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }

        vTaskDelayUntil(&next_wake, kLoopPeriod);
    }
}

} // namespace

extern "C" void GroundStation_Init(void) {
    g_console_rx_queue = xQueueCreateStatic(kConsoleRxQueueLength, sizeof(ConsoleRxByte),
                                          g_console_rx_storage, &g_console_rx_queue_cb);
    if (g_console_rx_queue == nullptr) {
        Error_Handler();
    }
    if (xTaskCreateStatic(
            RunGroundStation,
            "ground_stn",
            kStackWords,
            nullptr,
            kPriority,
            g_gs_task_stack,
            &g_gs_task_cb
        ) == nullptr) {
        Error_Handler();
    }
}

extern "C" void GroundStation_OnConsoleRxCplt(void) {
    // HAL can dispatch completion before the error callback. Let the error path rearm RX.
    if (HAL_UART_GetError(&huart2) != HAL_UART_ERROR_NONE) {
        return;
    }

    const ConsoleRxByte input{g_console_rx_byte, g_console_rx_loss_pending};
    BaseType_t higher_priority_task_woken = pdFALSE;
    // Tag the next byte that fits so the consumer sees the gap at its exact queue position.
    g_console_rx_loss_pending =
        xQueueSendFromISR(g_console_rx_queue, &input, &higher_priority_task_woken) != pdTRUE;
    (void)HAL_UART_Receive_IT(&huart2, &g_console_rx_byte, 1U);
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

extern "C" void GroundStation_OnConsoleError(void) {
    g_console_rx_loss_pending = true;
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    if (huart2.RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(&huart2, &g_console_rx_byte, 1U);
    }
}
