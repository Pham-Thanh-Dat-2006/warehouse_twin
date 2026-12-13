#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
case ${1:---unit} in
    --continuous)
        set +u
        source /opt/ros/humble/setup.bash
        source "$HOME/apf_ws/install/local_setup.bash"
        set -u
        /usr/bin/python3 "$project_dir/tests/test_continuous_flow.py"
        exec /usr/bin/python3 "$project_dir/tests/test_continuous_dispatch.py"
        ;;
    --agv-deck)
        cd "$isaac_dir"
        export ROS_DOMAIN_ID=171 ROS_LOCALHOST_ONLY=1
        exec ./python.sh "$project_dir/tests/test_agv_deck_gpu.py"
        ;;
    --render)
        warehouse_usd_env
        "$isaac_dir/python.sh" "$project_dir/src/factory_render.py"
        "$isaac_dir/python.sh" "$project_dir/tests/test_factory_render.py"
        WAREHOUSE_TEST_STAGE="$project_dir/maps/warehouse_factory_runtime.usda" \
            "$isaac_dir/python.sh" "$project_dir/tests/test_factory_scene.py"
        ;;
    --render-gpu)
        (
            warehouse_usd_env
            "$isaac_dir/python.sh" "$project_dir/src/factory_render.py"
        )
        cd "$isaac_dir"
        export ROS_DOMAIN_ID=171 ROS_LOCALHOST_ONLY=1
        exec ./python.sh "$project_dir/tests/test_factory_render_gpu.py"
        ;;
    --web)
        /usr/bin/python3 "$project_dir/tests/test_web_operations.py"
        exec /usr/bin/python3 "$project_dir/tests/test_web.py"
        ;;
    --web-ros)
        set +u
        source /opt/ros/humble/setup.bash
        set -u
        export ROS_DOMAIN_ID=${WAREHOUSE_TEST_DOMAIN:-171}
        export ROS_LOCALHOST_ONLY=1
        exec /usr/bin/python3 "$project_dir/tests/test_web_ros.py"
        ;;
    --unit)
        set +u
        source /opt/ros/humble/setup.bash
        source "$HOME/apf_ws/install/local_setup.bash"
        set -u
        /usr/bin/python3 "$project_dir/tests/test_route_tracking.py"
        /usr/bin/python3 "$project_dir/tests/test_material_flow.py"
        /usr/bin/python3 "$project_dir/tests/test_factory_cycle.py"
        /usr/bin/python3 "$project_dir/tests/test_warehouse_cycle_dispatch.py"
        ;;
    --usd)
        warehouse_usd_env
        for test in test_agv_appearance.py test_lidar_mount.py test_factory_startup.py test_factory_scene.py verify_warehouse_map.py verify_warehouse_cycles.py verify_forklift_route.py verify_fleet_graphs.py verify_continuous_routes.py; do
            "$isaac_dir/python.sh" "$project_dir/tests/$test"
        done
        ;;
    --ros)
        warehouse_usd_env
        sdk_ros="$isaac_dir/exts/isaacsim.ros2.core/humble"
        export PYTHONPATH="$usd_dir:$sdk_ros/rclpy:$project_dir/src"
        export LD_LIBRARY_PATH="$usd_dir/bin:$sdk_ros/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        export ROS_DOMAIN_ID=${WAREHOUSE_TEST_DOMAIN:-171}
        export ROS_LOCALHOST_ONLY=1
        exec "$isaac_dir/python.sh" "$project_dir/tests/test_factory_scene.py" --ros
        ;;
    --physics)
        cd "$isaac_dir"
        exec ./python.sh "$project_dir/tests/test_factory_physics_clock.py"
        ;;
    *) echo 'Usage: bash scripts/test_project.sh [--unit|--usd|--ros|--physics|--web|--web-ros|--render|--render-gpu|--agv-deck|--continuous]' >&2; exit 2 ;;
esac
