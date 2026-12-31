// One input line per invocation of the sketch loop. The sketch itself is a
// separate translation unit. The only observations are pin writes and CAN TX.
#include "mcp2515.h"
#include <iostream>
void setup();
void loop();

int main() {
    std::fill_n(pins, 20, -1);  // detect omitted initialization of any output
    setup();
    int id, dlc;
    while (std::cin >> now_ms >> id >> dlc) {
        interrupt_low = id >= 0;
        if (interrupt_low) {
            assert(dlc >= 0 && dlc <= 8);
            incoming = {uint32_t(id), uint8_t(dlc), {}};
            for (int i = 0; i < dlc; ++i) {
                int byte;
                if (!(std::cin >> byte) || byte < 0 || byte > 255) return 2;
                incoming.data[i] = uint8_t(byte);
            }
        }
        loop();
        assert(!interrupt_low);
        for (int pin : {9, 4, A1, A3, 6, 5, A2, A4}) std::cout << pins[pin] << ' ';
        for (const auto &frame : outgoing) {
            std::cout << frame.can_id << ' ' << +frame.can_dlc << ' ';
            for (auto byte : frame.data) std::cout << +byte << ' ';
        }
        std::cout << std::endl;
        outgoing.clear();
    }
}
