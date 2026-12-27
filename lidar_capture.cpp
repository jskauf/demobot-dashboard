// Build on BotBox with make lidar_capture.
#include <csignal>
#include <cstdio>
#include <memory>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include "sl_lidar.h"
#include "sl_lidar_driver.h"
#include "lidar_boundary.h"
#include "lidar_motor.h"

static volatile std::sig_atomic_t running = 1;
static void stop(int) { running = 0; }

// The scanner's zero bearing points forward. Inverting the mount reverses
// left and right but leaves the front semicircle at the same SDK angles.
static void keep_front_scan(sl_lidar_response_measurement_node_hq_t* nodes, size_t count) {
    // The R1 drive wheels enter the scan at about +/-80 degrees.
    constexpr unsigned half_fov_q14 = 75 * 16384 / 90;
    for (size_t i = 0; i < count; ++i) {
        const auto angle = nodes[i].angle_z_q14;
        if (angle > half_fov_q14 && angle < 65536u - half_fov_q14)
            nodes[i].dist_mm_q2 = 0;
    }
}

int main(int argc, char **argv) {
    const bool c1 = argc == 3 && !std::strcmp(argv[2], "--c1-rpm");
    const bool adaptive = c1 || (argc == 3 && !std::strcmp(argv[2], "--adaptive"));
    if (argc != 2 && !adaptive) return 2;
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    auto serial = sl::createSerialPortChannel(argv[1], 460800);
    auto lidar = sl::createLidarDriver();
    if (!serial || !lidar) return 1;
    std::unique_ptr<sl::IChannel> channel(*serial);
    std::unique_ptr<sl::ILidarDriver> driver(*lidar);
    if (SL_IS_FAIL(driver->connect(channel.get()))) return 1;
    sl_lidar_response_device_health_t health{};
    if (SL_IS_FAIL(driver->getHealth(health)) || health.status == SL_LIDAR_STATUS_ERROR) return 1;
    // Capability reads stop data acquisition in the SDK. Only query on
    // startup, and only send explicit, in-range RPM values while scanning.
    sl::LidarMotorInfo info{};
    bool rpm = false;
    if (adaptive) {
        sl_lidar_response_device_info_t dev{};
        const auto result = driver->getDeviceInfo(dev, 500);
        const auto supported = c1 ? SL_RESULT_OK :
            driver->checkMotorCtrlSupport(info.motorCtrlSupport, 500);
        const auto limits = driver->getMotorInfo(info, 500);
        rpm = SL_IS_OK(result) && SL_IS_OK(supported) && SL_IS_OK(limits)
            && (c1 ? lidar_motor::tested_c1(dev.model, dev.firmware_version, info.min_speed,
                                             info.desired_speed, info.max_speed)
                   : info.motorCtrlSupport == sl::MotorCtrlSupportRpm)
            && info.desired_speed == 600 && info.min_speed > 0
            && info.min_speed <= info.desired_speed && info.max_speed >= info.desired_speed;
        std::fprintf(stderr, "Scanner model=%u firmware=%u support=%u min=%u normal=%u max=%u rpm=%d\n",
                     unsigned(dev.model), unsigned(dev.firmware_version), unsigned(info.motorCtrlSupport),
                     unsigned(info.min_speed), unsigned(info.desired_speed), unsigned(info.max_speed), int(rpm));
        const int flags = fcntl(STDIN_FILENO, F_GETFL);
        if (flags < 0 || fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) < 0) rpm = false;
    }
    driver->setMotorSpeed();
    if (SL_IS_FAIL(driver->startScan(false, true))) return 1;
    // Confirm the opt-in command channel without interrupting scan delivery
    // if a replacement sensor has different capabilities.
    if (c1) {
        std::printf("C1-RPM %d\n", int(rpm));
        std::fflush(stdout);
    }
    sl_lidar_response_measurement_node_hq_t nodes[8192];
    static_assert(sizeof(nodes[0]) == 8, "Unexpected HQ node format");
    LidarBoundary<sl_lidar_response_measurement_node_hq_t> boundary;
    auto publish = [](std::uint64_t start, auto* scan, size_t n) {
        keep_front_scan(scan, n);
        if (std::printf("%llu %zu\n", static_cast<unsigned long long>(start), n) < 0)
            return false;
        return std::fwrite(scan, sizeof(*scan), n, stdout) == n && std::fflush(stdout) == 0;
    };
    while (running) {
        if (rpm) {
            char commands[32];
            const ssize_t n = read(STDIN_FILENO, commands, sizeof(commands));
            if (n == 0) break;
            if (n > 0) {
                const auto target = lidar_motor::target(commands[n-1], c1);
                // Repeated requests are intentional. A successful UART write
                // does not guarantee the measured scan rate changed.
                if (target && target >= info.min_speed && target <= info.max_speed) {
                    const bool sent = c1 ? lidar_motor::set_c1_rate(*channel, target)
                                         : SL_IS_OK(driver->setMotorSpeed(target));
                    if (!sent) std::fprintf(stderr, "LiDAR RPM write failed for %u\n", target);
                }
            }
        }
        size_t count = sizeof(nodes) / sizeof(nodes[0]);
        sl_u64 first_us = 0;
        if (SL_IS_FAIL(driver->grabScanDataHqWithTimeStamp(nodes, count, first_us, boundary.timeout_ms()))) {
            if (boundary.waiting())
                std::fprintf(stderr, "LiDAR seam missing successor, reporting sparse scan\n");
            if (!boundary.flush(publish)) break;
            continue;
        }
        // An SDK packet can contain more slots than the dashboard sees.
        // Count the empty slots before the front mask changes the raw data.
        const bool short_packet = count <= boundary.prefix_limit();
        unsigned empty = 0;
        if (short_packet)
            for (size_t i = 0; i < count; ++i)
                if (!nodes[i].dist_mm_q2 && !nodes[i].quality) ++empty;
        const bool awaiting = boundary.waiting();
        const auto before = boundary.repairs();
        if (!boundary.push(first_us, nodes, count, publish)) break;
        if (short_packet)
            std::fprintf(stderr, "LiDAR short packet start_us=%llu slots=%zu empty=%u %s\n",
                         static_cast<unsigned long long>(first_us), count, empty,
                         boundary.waiting() ? "awaiting successor" : "reported sparse scan");
        if (boundary.repairs() != before)
            std::fprintf(stderr, "LiDAR joined zero-crossing fragment #%u to %zu-node sweep\n",
                         boundary.repairs(), count);
        else if (awaiting)
            std::fprintf(stderr, "LiDAR seam rejected successor start_us=%llu slots=%zu\n",
                         static_cast<unsigned long long>(first_us), count);
    }
    if (c1 && rpm) lidar_motor::set_c1_rate(*channel, 600);
    driver->stop();
    driver->setMotorSpeed(0);
    return 0;
}
