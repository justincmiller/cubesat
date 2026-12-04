#include "../GroundStation/Src/gs_comms_task.cpp"
#include <cassert>
#include "telemetry_fixture.hpp"

int main() {
    GsCommsTask_Init();
    cubeSatLink::ActuatorDiagnostics status{};
    status.mode = 2; status.capturedAtMs = 0x12345678; status.modeGeneration = UINT32_MAX;
    status.wheelDutyPermille = -250; status.panels[0] = {4, 0, 3, -4500, 4500};
    status.deniedRequests = 0xfedcba98;
    const auto payload = cubeSatLink::encodeActuatorStatus(status);
    assert(payload[0] == 1 && payload[1] == 2 && payload[2] == 0x78 && payload[5] == 0x12);
    assert(payload[13] == 0x06 && payload[14] == 0xff); // -250 in little endian
    std::array<std::byte, cubeSatLink::maxFrameLen> frame{};
    const auto length = cubeSatLink::encodeStruct(cubeSatLink::MsgType::ActuatorStatus, payload, frame);
    cubeSatLink::FrameParser parser; std::optional<cubeSatLink::DecodedPacket> decoded;
    for (unsigned i = 0; i < length; ++i) decoded = parser.feed(frame[i], i, 25);
    assert(decoded); handleDecodedPacket(*decoded);
    auto received = gsCommsTask::receiveActuatorStatus(); assert(received);
    assert(received->mode == 2 && received->capturedAtMs == 0x12345678 && received->modeGeneration == UINT32_MAX);
    assert(received->wheelDutyPermille == -250 && received->panels[0].targetAngleCdeg == -4500);
    assert(received->panels[0].commandedAngleCdeg == 4500 && received->deniedRequests == 0xfedcba98);
    assert(!gsCommsTask::receiveActuatorStatus());
    handleDecodedPacket(*decoded); decoded->payload[1] = std::byte{3}; handleDecodedPacket(*decoded);
    assert(gsCommsTask::receiveActuatorStatus()->mode == 3); // latest snapshot wins
    decoded->payload[0] = std::byte{2}; handleDecodedPacket(*decoded);
    assert(!gsCommsTask::receiveActuatorStatus());
    decoded->len = cubeSatLink::actuatorStatusLength - 1; handleDecodedPacket(*decoded);
    assert(gsCommsTask::getStats().rxIgnoredPkts == 2);
    cubeSatLink::DecodedPacket result{}; result.type = cubeSatLink::MsgType::CommandResult;
    result.len = 2; result.payload[0] = std::byte{0x17}; result.payload[1] = std::byte{1};
    handleDecodedPacket(result);
    const auto reply = gsCommsTask::receiveCommandResult(); assert(reply && (*reply)[0] == 0x17 && (*reply)[1] == 1);
    result.payload[1] = std::byte{2}; handleDecodedPacket(result);
    assert(!gsCommsTask::receiveCommandResult());
    result.payload[1] = std::byte{0};
    for (unsigned i = 0; i < 9; ++i) handleDecodedPacket(result);
    assert(gsCommsTask::getStats().rxDropped == 1);

    auto legacyBytes = telemetryBytes;
    legacyBytes[1] = 0xa5;
    const auto telemetryLength = cubeSatLink::encodeStruct(cubeSatLink::MsgType::Telemetry, legacyBytes, frame);
    parser.reset();
    for (unsigned i = 0; i < telemetryLength; ++i) decoded = parser.feed(frame[i], i, 25);
    assert(decoded);
    handleDecodedPacket(*decoded);
    const auto telemetry = gsCommsTask::receiveTelemetry(0);
    assert(telemetry && telemetry->mode == telemetryExample.mode);
    assert(telemetry->pitchCdeg == telemetryExample.pitchCdeg);
    assert(telemetry->rollCdeg == telemetryExample.rollCdeg);
    assert(telemetry->yawCdeg == telemetryExample.yawCdeg);
    for (std::size_t i = 0; i < cubeSatLink::numLDR; ++i)
        assert(telemetry->ldrFront[i] == telemetryExample.ldrFront[i]);

    decoded->len = 18; // Older four-channel telemetry is a different wire layout.
    handleDecodedPacket(*decoded);
    decoded->len = cubeSatLink::telemetryWireLength + 1;
    handleDecodedPacket(*decoded);
    assert(!gsCommsTask::receiveTelemetry(0));
}
