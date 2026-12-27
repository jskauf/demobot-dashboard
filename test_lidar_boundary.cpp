// Compile with c++ -std=c++17 test_lidar_boundary.cpp -o /tmp/test_lidar_boundary
#include "lidar_boundary.h"
#include <cassert>
#include <vector>
#include <utility>
#include <cstdio>

struct Sample {
    std::uint16_t angle_z_q14;
    std::uint32_t dist_mm_q2;
    std::uint8_t quality;
};
using Frame = std::vector<Sample>;
struct Fixture {
    Sample raw[8192];
    LidarBoundary<Sample> boundary;
    std::vector<std::pair<std::uint64_t,Frame>> output;
    auto writer() {
        return [this](std::uint64_t us, Sample* p, std::size_t n) {
            output.emplace_back(us,Frame(p,p+n));
            return true;
        };
    }
    void scan(std::uint64_t stamp,const Frame& frame) {
        std::copy(frame.begin(),frame.end(),raw);
        assert(boundary.push(stamp,raw,frame.size(),writer()));
    }
};
static Frame sweep(unsigned n=512) {
    Frame f;
    for (unsigned i=0;i<n;++i)
        f.push_back({static_cast<std::uint16_t>(i*65536/n),11000,188});
    return f;
}
int main() {
    const Frame prefix{{65409,10536,188},{0,10392,188}};
    const Frame full=sweep();
    constexpr auto t=1000000u;
    for (int diff : {1021,-140,0,3999}) {
        Fixture f;
        f.scan(t,full);
        f.scan(t+200000,prefix);
        assert(f.output.size()==1 && f.boundary.timeout_ms()==150);
        f.scan(t+200000+diff,full);
        assert(f.output.size()==2 && f.boundary.repairs()==1);
        assert(f.output.back().first==t+200000+std::min(0,diff));
        const auto& data=f.output.back().second;
        assert(data.size()==514 && data[0].dist_mm_q2==10536 && data[1].dist_mm_q2==10392);
        for (unsigned i=0;i<512;i++) assert(data[i+2].angle_z_q14==full[i].angle_z_q14);
        assert(f.boundary.timeout_ms()==1000);
    }
    // A nearby or invalid point anywhere in the packet bypasses buffering.
    for (const auto& sample:Frame{{0,500,188},{0,10000,188},{0,0,188},{0,49000,188},
                                 {0,12000,0},{900,12000,188}}) {
        Fixture f;f.scan(t,full);
        f.scan(t+100000,{prefix.front(),sample});
        assert(f.output.size()==2 && f.output.back().second.size()==2);
    }
    {
        Fixture f;f.scan(t,prefix);
        f.scan(t+100000,full);f.scan(t+500000,prefix);
        assert(f.output.size()==3 && !f.boundary.repairs());
    }
    {
        Fixture f;f.scan(t,full);f.scan(t+100000,prefix);
        assert(f.boundary.flush(f.writer()) && f.boundary.flush(f.writer()));
        assert(f.output.size()==2 && f.output.back().first==t+100000);
        f.scan(t+101000,full);
        assert(f.output.size()==3 && !f.boundary.repairs());
    }
    Frame sparse=full;
    for (unsigned i=14;i<sparse.size();++i) sparse[i].dist_mm_q2=0;
    for (const auto& follow: {prefix, sparse, sweep(8192), Frame(120,prefix.front())}) {
        Fixture f;f.scan(t,full);f.scan(t+100000,prefix);
        f.scan(t+101000,follow);
        assert(f.output.size()==3 && f.output[2].second.size()==follow.size());
        assert(!f.boundary.repairs());
    }
    {
        Fixture f;f.scan(t,full);f.scan(t+100000,prefix);
        f.scan(t+120000,full);
        assert(f.output.size()==3 && !f.boundary.repairs());
        f.scan(t+220000,sparse);
        assert(f.output.size()==4 && f.output.back().second.size()==512);
    }
    {
        Fixture f;f.scan(t,full);f.scan(t+100000,prefix);
        assert(!f.boundary.flush([](auto,auto,auto){return false;}));
    }
    std::puts("LiDAR boundary checks passed");
}
