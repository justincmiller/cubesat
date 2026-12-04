#include "../Controller/Src/comms_task.cpp"
#include <cassert>
#include "telemetry_fixture.hpp"

int main() {
    CommsTask_Init();
    cubeSatLink::ActuatorDiagnostics status{};
    status.mode = 2; status.wheelDutyPermille = -250;
    const auto payload = cubeSatLink::encodeActuatorStatus(status);
    assert(commsTask::publishCommandResult(0x15, true));
    assert(commsTask::publishActuatorStatus(payload));
    serviceReplies();
    assert(testSent.size() == 2 && testSent[0].type == cubeSatLink::MsgType::CommandResult);
    assert(testSent[0].len == 2 && testSent[0].payload[0] == std::byte{0x15} && testSent[0].payload[1] == std::byte{0});
    assert(testSent[1].len == cubeSatLink::actuatorStatusLength);
    const auto decoded = cubeSatLink::decodeActuatorStatus({testSent[1].payload.data(), testSent[1].len});
    assert(decoded && decoded->wheelDutyPermille == -250);
    assert(commsTask::getStats().txOk == 2);
    for (unsigned i = 0; i < replyQueueLength; ++i) assert(commsTask::publishCommandResult(0x17, false));
    assert(!commsTask::publishActuatorStatus(payload));
    serviceReplies(); assert(uxQueueMessagesWaiting(replyQueue) == 4); serviceReplies();
    assert(commsTask::getStats().txFailed == 1);
    testSendFails = true; assert(commsTask::publishCommandResult(0x16, true)); serviceReplies();
    assert(commsTask::getStats().txFailed == 2);
    assert(commsTask::getStats().uartTxAttempts == 11);

    testSendFails = false;
    assert(commsTask::publishTelemetry(telemetryExample));
    TickType_t lastTx{};
    std::optional<std::uint8_t> lastMode;
    (void)serviceTelemetry(lastTx, lastMode);
    const auto& sent = testSent.back();
    assert(sent.type == cubeSatLink::MsgType::Telemetry && sent.len == telemetryBytes.size());
    for (std::size_t i = 0; i < telemetryBytes.size(); ++i)
        assert(sent.payload[i] == std::byte{telemetryBytes[i]});
}
