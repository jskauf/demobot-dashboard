// Build on BotBox with make lidar_capture.
#include <csignal>
#include <cstdio>
#include <memory>
#include "sl_lidar.h"
#include "sl_lidar_driver.h"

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
    if (argc != 2) return 2;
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
    driver->setMotorSpeed();
    if (SL_IS_FAIL(driver->startScan(false, true))) return 1;
    sl_lidar_response_measurement_node_hq_t nodes[8192];
    static_assert(sizeof(nodes[0]) == 8, "Unexpected HQ node format");
    while (running) {
        size_t count = sizeof(nodes) / sizeof(nodes[0]);
        sl_u64 first_us = 0;
        if (SL_IS_FAIL(driver->grabScanDataHqWithTimeStamp(nodes, count, first_us, 1000))) continue;
        keep_front_scan(nodes, count);
        // The SDK returns a whole revolution in acquisition order, starting at the sync bit.
        std::printf("%llu %zu\n", static_cast<unsigned long long>(first_us), count);
        if (std::fwrite(nodes, sizeof(nodes[0]), count, stdout) != count || std::fflush(stdout)) break;
    }
    driver->stop();
    driver->setMotorSpeed(0);
    return 0;
}
