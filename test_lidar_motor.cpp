#include "lidar_motor.h"
#include <cassert>
#include <vector>

struct FakeChannel {
    std::vector<std::uint8_t> data;
    int size = 6;
    int write(const void* p, std::size_t count) {
        const auto* b = static_cast<const std::uint8_t*>(p);
        data.insert(data.end(), b, b+count);
        return size;
    }
};
int main() {
    using namespace lidar_motor;
    static_assert(tested_c1(65,258,480,600,1200));
    static_assert(!tested_c1(66,258,480,600,1200));
    static_assert(!tested_c1(65,257,480,600,1200));
    static_assert(!tested_c1(65,258,0,600,1200));
    static_assert(!tested_c1(65,258,550,600,1200));
    static_assert(!tested_c1(65,258,480,600,700));
    static_assert(!tested_c1(65,258,480,660,1200));
    static_assert(target('D',true)==540 && target('D',false)==480);
    static_assert(target('N',true)==600 && target('F',true)==720);
    static_assert(target('?',true)==0);
    FakeChannel port;
    for (auto bad : {0,480,541,1200}) assert(!set_c1_rate(port,bad));
    assert(port.data.empty());
    for (auto value : {540,600,600,720}) assert(set_c1_rate(port,value));
    assert(port.data == std::vector<std::uint8_t>({
        0xa5,0xa8,2,0x1c,2,0x11, 0xa5,0xa8,2,0x58,2,0x55,
        0xa5,0xa8,2,0x58,2,0x55, 0xa5,0xa8,2,0xd0,2,0xdd}));
    port.size=3;
    assert(!set_c1_rate(port,600));
}
