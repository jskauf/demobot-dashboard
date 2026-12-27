#pragma once
#include <array>
#include <cstdint>

namespace lidar_motor {
// Opt in only on the C1M1 revision tested on the robot. Its SDK reports
// MotorCtrlSupportNone, where setMotorSpeed toggles DTR instead of sending RPM.
constexpr bool tested_c1(unsigned model, unsigned firmware, unsigned low,
                         unsigned normal, unsigned high) {
    return model == 0x41 && firmware == 0x0102 && low > 0 &&
           low <= 540 && normal == 600 && high >= 720;
}

constexpr unsigned target(char mode, bool c1) {
    switch (mode) {
        case 'D': return c1 ? 540 : 480;
        case 'N': return 600;
        case 'F': return 720;
        default: return 0;
    }
}

template<class Channel>
bool set_c1_rate(Channel& port, unsigned rpm) {
    if (rpm != 540 && rpm != 600 && rpm != 720) return false;
    // Slamtec HQ motor speed, little-endian RPM and XOR over the packet.
    std::array<std::uint8_t, 6> packet{0xa5, 0xa8, 2,
        static_cast<std::uint8_t>(rpm), static_cast<std::uint8_t>(rpm >> 8), 0};
    for (unsigned i=0; i<5; ++i) packet[5] ^= packet[i];
    return port.write(packet.data(), packet.size()) == static_cast<int>(packet.size());
}
}
