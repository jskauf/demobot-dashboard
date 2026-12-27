#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>

// The SDK ends a scan at *any* sync marker. A second marker at zero
// can split off the first one or two returns of an otherwise normal turn.
// Work before the front mask discards distances and before timestamping
// the midpoint. Never reuse a prior sweep or advance its timestamp.
template<class Node>
class LidarBoundary {
    static constexpr std::size_t max_prefix = 4;
    static constexpr std::size_t max_nodes = 8192;
    Node saved[max_prefix]{};
    std::size_t pending = 0;
    std::uint64_t saved_us = 0, previous_us = 0;
    unsigned joined = 0;
    bool previous_complete = false;

    static bool at_zero(const Node& n) {
        constexpr unsigned limit = 3u * 16384u / 90u;
        return n.angle_z_q14 <= limit || n.angle_z_q14 >= 65536u - limit;
    }

    // A sparse full revolution is NOT a boundary fragment. Check the raw
    // bearings including masked sectors, not just successful range returns.
    // Require enough unmasked returns without counting any saved samples.
    static bool complete(const Node* nodes, std::size_t count) {
        unsigned quadrants = 0, usable = 0;
        for (std::size_t i = 0; i < count; ++i) {
            const auto& n = nodes[i];
            quadrants |= 1u << (n.angle_z_q14 >> 14);
            constexpr unsigned front = 70u * 16384u / 90u;
            if ((n.angle_z_q14 < front || n.angle_z_q14 > 65536u - front) &&
                (n.quality >> 2) && n.dist_mm_q2 >= 500*4 && n.dist_mm_q2 <= 6000*4)
                ++usable;
        }
        return quadrants == 15 && usable >= 15;
    }

    bool prefix(std::uint64_t us, const Node* nodes, std::size_t count) const {
        if (!previous_complete || !count || count > max_prefix || us <= previous_us ||
            us - previous_us < 60000 || us - previous_us > 260000) return false;
        // Dense capsules include an angular slot with both fields zero for
        // a missed echo. It cannot prove a clear path or supply a return.
        // Allow it only alongside a real, distant return at the seam.
        bool distant = false;
        for (std::size_t i = 0; i < count; ++i) {
            const auto& n = nodes[i];
            if (!at_zero(n)) return false;
            if (!n.dist_mm_q2 && !n.quality) continue;
            // A nearby or malformed measurement always bypasses buffering.
            if (!(n.quality >> 2) ||
                n.dist_mm_q2 <= 2500*4 || n.dist_mm_q2 > 12000*4) return false;
            distant = true;
        }
        return distant;
    }

public:
    static constexpr std::size_t prefix_limit() { return max_prefix; }
    bool waiting() const { return pending != 0; }
    // One successor only. On failure publish the short packet as-is so
    // normal sparse-scan and freshness guards take over.
    unsigned timeout_ms() const { return pending ? 150 : 1000; }
    unsigned repairs() const { return joined; }
    template<class Emit>
    bool flush(Emit emit) {
        const auto count = pending;
        pending = 0;
        return !count || emit(saved_us, saved, count);
    }

    // The caller supplies its 8192-node SDK buffer. Combining only in the
    // normal buffer leaves the reader's wire format and length cap intact.
    template<class Emit>
    bool push(std::uint64_t us, Node* nodes, std::size_t count, Emit emit) {
        const bool whole = complete(nodes, count);
        if (pending) {
            const auto separation = us > saved_us ? us - saved_us : saved_us - us;
            if (whole && separation <= 4000 && at_zero(nodes[0]) && count+pending <= max_nodes) {
                std::move_backward(nodes, nodes+count, nodes+count+pending);
                std::copy_n(saved, pending, nodes);
                count += pending;
                us = std::min(us,saved_us);
                pending = 0;
                ++joined;
            } else if (!flush(emit)) return false;
        } else if (prefix(us,nodes,count)) {
            // Retain the original start time even when the first slot
            // was empty. Only actual measured nodes can join the next scan.
            for (std::size_t i = 0; i < count; ++i)
                if (nodes[i].dist_mm_q2) saved[pending++] = nodes[i];
            saved_us = us;
            previous_complete = false;
            return true;
        }
        previous_complete = whole;
        previous_us = us;
        return emit(us,nodes,count);
    }
};
