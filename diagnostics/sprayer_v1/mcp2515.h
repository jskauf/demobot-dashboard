#pragma once
#include "SPI.h"
#include <vector>

constexpr uint32_t CAN_EFF_FLAG = 0x80000000, CAN_RTR_FLAG = 0x40000000, CAN_SFF_MASK = 0x7ff;
enum CAN_SPEED { CAN_500KBPS };
enum CAN_CLOCK { MCP_8MHZ, MCP_16MHZ };
struct can_frame { uint32_t can_id; uint8_t can_dlc, data[8]; };
inline can_frame incoming;
inline std::vector<can_frame> outgoing;

struct MCP2515 {
    enum { MASK0, MASK1, RXF0, RXF1, RXF2, RXF3, RXF4, RXF5 };
    enum { ERROR_OK, ERROR_NOMSG };
    enum { CANINTF_ERRIF=32, CANINTF_MERRF=128, EFLG_RX0OVR=64, EFLG_RX1OVR=128 };
    explicit MCP2515(int cs) { assert(cs == 3); }
    void reset() {}
    int setBitrate(CAN_SPEED speed, CAN_CLOCK clock) {
        assert(speed == CAN_500KBPS && clock == MCP_8MHZ);
        return ERROR_OK;
    }
    void setFilterMask(int, bool ext, unsigned mask) { assert(!ext && mask == 0x7ff); }
    void setFilter(int, bool ext, unsigned id) { assert(!ext && id == 0x120); }
    int setNormalMode() { return ERROR_OK; }
    int readMessage(can_frame *f) {
        if (!interrupt_low) return ERROR_NOMSG;
        *f = incoming;
        interrupt_low = false;
        return ERROR_OK;
    }
    int sendMessage(const can_frame *f) { outgoing.push_back(*f); return ERROR_OK; }
    uint8_t getInterrupts() { return 0; }
    uint8_t getErrorFlags() { return 0; }
    void clearRXnOVR() {}
    void clearERRIF() {}
    void clearMERR() {}
};
