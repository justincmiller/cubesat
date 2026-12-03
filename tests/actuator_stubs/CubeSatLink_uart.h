#pragma once
#include "main.h"
#include "CubeSatLink.h"
#include "FreeRTOS.h"
#include <cstring>
#include <vector>
inline std::vector<cubeSatLink::DecodedPacket> testSent;
inline bool testSendFails;
namespace cubeSatLink {
class UartLink {
public:
    UartLink(UART_HandleTypeDef&, bool) {}
    bool init() { return true; }
    bool startRx() { return true; }
    template<class T> bool sendStruct(MsgType type, const T& payload, TickType_t) {
        DecodedPacket packet{}; packet.type = type; packet.len = sizeof(T);
        std::memcpy(packet.payload.data(), &payload, sizeof(T)); testSent.push_back(packet); return !testSendFails;
    }
    std::optional<DecodedPacket> waitRx(TickType_t, std::uint32_t) { return std::nullopt; }
    std::optional<DecodedPacket> pollRx(std::uint32_t, std::uint32_t) { return std::nullopt; }
    unsigned rxErrorCount() const { return 0; }
    void onRxIsr(UART_HandleTypeDef*) {}
    void onErrorIsr(UART_HandleTypeDef*) {}
};
}
