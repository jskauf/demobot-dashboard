#!/bin/bash
set -eu

python3 -B -u /app/sensor_ros.py &
sensors=$!
python3 -B -u /app/mapping_ros.py &
mapping=$!
python3 -B /app/compute_pool.py ros2 launch slam_toolbox online_async_launch.py slam_params_file:=/app/slam.yaml use_sim_time:=false &
slam=$!

stop_ros() {
    kill -TERM "$sensors" "$mapping" "$slam" 2>/dev/null || true
    wait
}
trap 'stop_ros; exit 0' TERM INT
wait -n
stop_ros
exit 1
