#!/bin/bash
# Runs the same bag through every clustering and ground removal algorithm.
#   run_benchmarks.sh <bag> [results_dir]
# The results go to a new folder, so the previous ones are not overwritten. Then:
#   PERCEPTION_LOG_DIR=<results_dir> python3 plot_metrics.py

if [ ! -d "$1" ]; then
    echo "Usage: $0 <bag> [results_dir]"
    exit 1
fi
BAG=$(cd "$1" && pwd)
RESULTS=${2:-log_profiler/benchmark_$(date +%Y%m%d_%H%M%S)}
mkdir -p "$RESULTS" && RESULTS=$(cd "$RESULTS" && pwd) || exit 1

NODE_PID=
stop_node() {
    [ -n "$NODE_PID" ] || return
    # The node runs in its own process group (setsid)
    kill -INT -- "-$NODE_PID" 2>/dev/null
    wait "$NODE_PID" 2>/dev/null
    NODE_PID=
}
trap 'stop_node; exit 1' INT TERM

run() {  # clustering, ground removal
    echo "=== $1 + $2"
    setsid ros2 launch lidar_perception production_ready.launch.py \
        clustering_algorithm:="$1" ground_remover_type:="$2" \
        profile_name:="$1_$2" log_dir:="$RESULTS" > "$RESULTS/$1_$2.log" 2>&1 &
    NODE_PID=$!
    sleep 3
    if ! kill -0 "$NODE_PID" 2>/dev/null; then
        echo "The node stopped: see $RESULTS/$1_$2.log"
        NODE_PID=
        return
    fi
    ros2 bag play "$BAG" > /dev/null
    sleep 1
    stop_node
}

for clustering in grid euclidean depth dbscan hdbscan voxel; do run "$clustering" patchworkpp; done
for ground in bin_based slope_based; do run grid "$ground"; done
echo "Results: $RESULTS"
