#!/usr/bin/env bash
set -e
# Run this file from the FridgeBot project directory on the robot
project=$(pwd -P)
if [[ ! -f "$project/config/slam.yaml" || ! -f "$project/scripts/ros_env.sh" || ! -d "$project/fridgebot/drive" ]]; then
    echo "Open the FridgeBot project directory before running this script" >&2
    exit 2
fi
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
mkdir -p "$work"/{launch,config,scripts,fridgebot/navigation}
touch "$work/fridgebot/__init__.py" "$work/fridgebot/navigation/__init__.py"
ln -s "$project/fridgebot/drive" "$work/fridgebot/drive"
cp "$project/config/slam.yaml" "$work/config/slam.yaml"
cp "$project/scripts/ros_env.sh" "$work/scripts/ros_env.sh"
cat > "$work/launch/lidar_odometry.launch.xml" <<'FRIDGEBOT_FILE'
<launch>
  <arg name="voxel_size" default="0.10"/>
  <!-- Keep the scan cloud, frames and planar ICP settings the same for navigation and timing tests -->
  <node pkg="rtabmap_odom" exec="icp_odometry" output="screen" on_exit="shutdown"
        args="--Icp/MaxTranslation 0.8 --Icp/MaxCorrespondenceDistance 0.3 --Icp/VoxelSize $(var voxel_size) --Reg/Force3DoF true">
    <param name="frame_id" value="base_link"/>
    <param name="odom_frame_id" value="odom"/>
    <param name="publish_tf" value="true"/>
    <param name="qos" value="2"/>
    <remap from="scan_cloud" to="/velodyne_points"/>
    <remap from="scan" to="/icp_unused_scan"/>
    <remap from="odom" to="/odom"/>
  </node>
</launch>
FRIDGEBOT_FILE
cat > "$work/launch/robot_interfaces.launch.xml" <<'FRIDGEBOT_FILE'
<launch>
  <let name="project_dir" value="$(dirname)/.."/>
  <arg name="port" default="/dev/ttyACM0"/>
  <arg name="start_odometry" default="true"/>
  <arg name="voxel_size" default="0.10"/>
  <!-- These values describe the lab mount in metres and radians -->
  <arg name="x" default="0"/>
  <arg name="y" default="0"/>
  <arg name="z" default="0.96"/>
  <arg name="yaw" default="3.14159"/>
  <arg name="pitch" default="0"/>
  <arg name="roll" default="0"/>

  <executable cwd="$(var project_dir)" cmd="python3 -m fridgebot.drive.robot_motor --ros-args -p port:=$(var port)"
              name="motor_interface" output="screen" on_exit="shutdown"/>
  <node pkg="tf2_ros" exec="static_transform_publisher" name="lidar_mount"
        args="--frame-id base_link --child-frame-id velodyne
              --x $(var x) --y $(var y) --z $(var z)
              --yaw $(var yaw) --pitch $(var pitch) --roll $(var roll)"
        on_exit="shutdown"/>
  <include file="$(find-pkg-share velodyne)/launch/velodyne-all-nodes-VLP16-launch.py"/>

  <!-- Use the 3D cloud for odometry and leave the 2D scan for SLAM -->
  <include if="$(var start_odometry)" file="$(dirname)/lidar_odometry.launch.xml">
    <arg name="voxel_size" value="$(var voxel_size)"/>
  </include>
</launch>
FRIDGEBOT_FILE
cat > "$work/fridgebot/navigation/tf_delay_probe.py" <<'FRIDGEBOT_FILE'
import math
from time import monotonic

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


class TfDelayProbe(Node):
    def __init__(self, params, scan_rate, trial, name='tf_delay_probe'):
        super().__init__(name)
        self.edges = [(params['map_frame'], params['odom_frame']),
                      (params['odom_frame'], params['base_frame'])]
        self.stamps = {}
        self.map_size = None
        self.scan_rate = scan_rate
        self.next_scan = 0.0
        self.scan_topic = params['scan_topic']
        self.create_subscription(TFMessage, '/tf', self.record_tf, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, params.get('map_name', '/map'),
                                 self.record_map, map_qos)

        # Pass the original sensor timestamp through to the test mapper
        if scan_rate:
            self.scan_topic = f'/tf_delay_trial_{trial}/scan'
            self.relay = self.create_publisher(LaserScan, self.scan_topic, qos_profile_sensor_data)
            self.create_subscription(LaserScan, params['scan_topic'], self.forward_scan,
                                     qos_profile_sensor_data)

    def forward_scan(self, scan):
        now = monotonic()
        if now >= self.next_scan:
            self.relay.publish(scan)
            self.next_scan = now + 1 / self.scan_rate

    def record_map(self, grid):
        self.map_size = (grid.info.width, grid.info.height)

    def readiness(self, seen):
        size = 'no message' if self.map_size is None else '%d x %d' % self.map_size
        parts = [f'map: {size}']
        for (parent, child), stamps in zip(self.edges, seen):
            parts.append(f'{parent} -> {child}: {len(stamps)} distinct stamps')
        return '; '.join(parts)

    def record_tf(self, message):
        for transform in message.transforms:
            edge = (transform.header.frame_id, transform.child_frame_id)
            if edge in self.edges:
                stamp = transform.header.stamp
                self.stamps[edge] = stamp.sec * 10**9 + stamp.nanosec

    def measure(self, processes, seconds, warmup):
        deadline = monotonic() + warmup
        while monotonic() < deadline:
            for name, process in processes.items():
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited during startup')
            rclpy.spin_once(self, timeout_sec=0.05)

        # Sample by elapsed time so repeated or stalled timestamps count in the result
        ages = []
        seen = [set(), set()]
        start = monotonic()
        next_sample = start
        while monotonic() - start < seconds:
            for name, process in processes.items():
                if process.poll() is not None:
                    raise RuntimeError(f'{name} exited during measurement')
            rclpy.spin_once(self, timeout_sec=max(0.0, min(0.05, next_sample - monotonic())))
            now = monotonic()
            if now < next_sample:
                continue
            next_sample = now + 0.05
            for parent, child in self.edges:
                if (parent, child) not in self.stamps:
                    raise RuntimeError(f'Missing {parent} -> {child} after warmup')
            stamps = [self.stamps[edge] for edge in self.edges]
            clock_ns = self.get_clock().now().nanoseconds
            ages.append([(clock_ns - stamp) / 10**6 for stamp in stamps])
            for history, stamp in zip(seen, stamps):
                history.add(stamp)

        if not self.map_size or min(self.map_size) == 0 or min(map(len, seen)) < 2:
            raise RuntimeError(self.readiness(seen))
        if len(ages) < seconds * 10:
            raise RuntimeError('Probe collected fewer than 10 samples per second')

        return ages

    @staticmethod
    def summarize(ages, stamp_offset_ms):
        map_ages, odom_ages = zip(*ages)
        worst_edge = sorted(max(abs(m), abs(o)) for m, o in ages)
        scan_ages = sorted(m + stamp_offset_ms for m in map_ages)
        p95 = math.ceil(len(ages) * 0.95) - 1
        return {
            'samples': len(ages),
            'map_mean_ms': sum(map_ages) / len(ages),
            'map_max_age_ms': max(map_ages),
            'odom_mean_ms': sum(odom_ages) / len(ages),
            'odom_max_age_ms': max(odom_ages),
            'scan_age_p95_ms': scan_ages[p95],
            'input_abs_p95_ms': sorted(max(abs(m + stamp_offset_ms), abs(o))
                                       for m, o in ages)[p95],
            'tf_abs_p95_ms': worst_edge[p95],
            'tf_abs_max_ms': worst_edge[-1],
        }
FRIDGEBOT_FILE
cat > "$work/fridgebot/navigation/sweep_tf_delay.py" <<'FRIDGEBOT_FILE'
import argparse
import csv
import itertools
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
from contextlib import ExitStack
from decimal import Decimal
from pathlib import Path
from time import monotonic

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import ParameterType
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions

from .tf_delay_probe import TfDelayProbe


def stop_trial(process):
    # Stop only the launch process group that belongs to this trial
    for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            return


def run_trial(params, trial, number, directory, args):
    rate, period, voxel, wait = trial
    probe = TfDelayProbe(params, rate, number)
    try:
        # Use the same launch and settings as the robot for each new map
        settings = dict(params, scan_topic=probe.scan_topic, transform_publish_period=period)
        if wait is not None:
            settings['transform_timeout'] = wait
        config = directory / f'trial-{number}.yaml'
        config.write_text(yaml.safe_dump({'slam_toolbox': {'ros__parameters': settings}}))
        commands = {}
        if voxel is not None:
            launch = Path(__file__).resolve().parents[2] / 'launch/lidar_odometry.launch.xml'
            commands['ICP'] = ['ros2', 'launch', str(launch), f'voxel_size:={voxel}']
        commands['SLAM'] = ['ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
                            f'slam_params_file:={config}', 'use_sim_time:=false']
        with ExitStack() as stack:
            processes = {}
            for name, command in commands.items():
                log = stack.enter_context((directory / f'trial-{number}-{name}.log').open('w'))
                process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                           start_new_session=True)
                stack.callback(stop_trial, process)
                processes[name] = process
            ages = probe.measure(processes, args.seconds, args.warmup)
            # SLAM adds the configured wait to each outgoing scan based TF timestamp
            client = AsyncParameterClient(probe, '/slam_toolbox')
            future = client.get_parameters(['transform_timeout', 'restamp_tf'])
            rclpy.spin_until_future_complete(probe, future, timeout_sec=3)
            if not future.done():
                raise RuntimeError('Could not read the SLAM timestamp settings')
            offset, restamp = future.result().values
            if (offset.type != ParameterType.PARAMETER_DOUBLE or
                    restamp.type != ParameterType.PARAMETER_BOOL or restamp.bool_value):
                raise RuntimeError('Could not verify scan based SLAM timestamps')
            if wait is not None and not math.isclose(wait, offset.double_value):
                raise RuntimeError('SLAM did not apply the requested transform_timeout')
            metrics = probe.summarize(ages, offset.double_value * 1000)
            return dict(metrics, applied_timeout_s=offset.double_value)
    finally:
        probe.destroy_node()


def main():
    parser = argparse.ArgumentParser(description='Compare live SLAM transform delays on the robot')
    parser.add_argument('--grid-search', action='store_true',
                        help='Test ten ICP voxel sizes against ten SLAM wait times')
    parser.add_argument('--voxel-range', nargs=2, type=float, metavar=('MIN', 'MAX'),
                        help='Change the grid bounds in metres (default: 0.05 to 0.50)')
    parser.add_argument('--timeout-range', nargs=2, type=float, metavar=('MIN', 'MAX'),
                        help='Change the grid bounds in seconds (default: 0.10 to 1.00)')
    parser.add_argument('--scan-rates', nargs='+', type=float,
                        help='Maximum SLAM input rates in Hz. Use 0 for the original scan topic.')
    parser.add_argument('--publish-periods', nargs='+', type=float,
                        help='SLAM transform publication periods in seconds')
    parser.add_argument('--voxel-sizes', nargs='+', type=float,
                        help='Start ICP with each voxel size in metres. Requires LiDAR without odometry.')
    parser.add_argument('--transform-timeouts', nargs='+', type=float,
                        help='SLAM transform wait times in seconds. Each value also offsets the TF stamps.')
    parser.add_argument('--warmup', type=float, default=10, help='Startup time per trial in seconds')
    parser.add_argument('--seconds', type=float, default=30, help='Measurement time per trial')
    parser.add_argument('--target-ms', type=float, default=0,
                        help='Maximum absolute delay allowed for both transforms in milliseconds')
    destination = parser.add_mutually_exclusive_group()
    destination.add_argument('--output-dir', type=Path, help='New directory for results and launch logs')
    destination.add_argument('--resume', type=Path, help='Continue from the first unfinished trial in this directory')
    parser.add_argument('--list', action='store_true', help='Show the trials and exit')
    args = parser.parse_args()
    if args.voxel_range or args.timeout_range:
        args.grid_search = True
    if args.grid_search:
        if any((args.voxel_sizes, args.transform_timeouts, args.scan_rates, args.publish_periods)):
            parser.error('Use --voxel-range and --timeout-range to change the 10 by 10 grid')
        axes = []
        for bounds in (args.voxel_range or [0.05, 0.50], args.timeout_range or [0.10, 1.00]):
            low, high = bounds
            if not (math.isfinite(low) and math.isfinite(high) and 0 <= low < high):
                parser.error('Each range needs two finite, increasing, nonnegative bounds')
            # Include both endpoints and keep decimal settings such as 0.10 reproducible
            start, end = (Decimal(str(value)) for value in bounds)
            values = [float(start + (end - start) * i / 9) for i in range(10)]
            if len(set(values)) != 10:
                parser.error('The range is too narrow for ten distinct parameter values')
            axes.append(values)
        args.voxel_sizes, args.transform_timeouts = axes
    compare_icp_or_wait = bool(args.voxel_sizes or args.transform_timeouts)
    source = Path(__file__).resolve().parents[2] / 'config/slam.yaml'
    params = yaml.safe_load(source.read_text())['slam_toolbox']['ros__parameters']
    base_period = params['transform_publish_period']
    rates = args.scan_rates or ([0] if compare_icp_or_wait else [0, 5, 3])
    periods = args.publish_periods or ([base_period] if compare_icp_or_wait else [base_period, 0.05])
    for value in [*periods, args.warmup, args.seconds]:
        if not math.isfinite(value) or value <= 0:
            parser.error('Periods and trial times must be positive and finite')
    for value in [*rates, *(args.voxel_sizes or []), *(args.transform_timeouts or []), args.target_ms]:
        if not math.isfinite(value) or value < 0:
            parser.error('Scan rates, voxel sizes, wait times and the target must be nonnegative and finite')
    baseline = (0, base_period, 0.10 if args.voxel_sizes else None, None)
    grid = itertools.product(rates, periods, args.voxel_sizes or [None], args.transform_timeouts or [None])
    trials = list(grid) if args.grid_search else list(dict.fromkeys([baseline, *grid]))
    for number, (rate, period, voxel, wait) in enumerate(trials, 1):
        rate_label = f'{rate:g} Hz' if rate else 'original'
        print(f'Trial {number}: scan={rate_label}, period={period:g} s, '
              f'voxel={voxel if voxel is not None else "live"}, '
              f'wait={wait if wait is not None else "project default"}')
    if args.list:
        return 0
    get_package_share_directory('slam_toolbox')
    if args.voxel_sizes:
        get_package_share_directory('rtabmap_odom')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node('tf_sweep_check')
        try:
            end = monotonic() + 2
            while monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            if ({'bt_navigator', 'slam_toolbox'} & set(node.get_node_names())
                    or node.count_publishers(params.get('map_name', '/map'))):
                raise RuntimeError('End the navigation and SLAM run before starting a new test map')
            if not node.count_publishers(params['scan_topic']):
                raise RuntimeError('Start the robot interfaces and check /scan on this ROS domain')
            if args.voxel_sizes:
                if node.count_publishers('/odom') or 'icp_odometry' in node.get_node_names():
                    raise RuntimeError('For a voxel test, launch the robot interfaces with start_odometry:=false')
                if not node.count_publishers('/velodyne_points'):
                    raise RuntimeError('The voxel test requires a live /velodyne_points publisher')
        finally:
            node.destroy_node()
        if args.resume is not None:
            directory = args.resume.expanduser().resolve()
        elif args.output_dir is None:
            directory = Path(tempfile.mkdtemp(prefix='tf-sweep-', dir=Path.home()))
        else:
            directory = args.output_dir.resolve()
            directory.mkdir(parents=True, exist_ok=False)
        print(f'Results: {directory}', flush=True)
        fields = ['trial', 'scan_rate_hz', 'publish_period_s', 'voxel_size_m', 'requested_timeout_s',
                  'applied_timeout_s', 'status', 'samples',
                  'map_mean_ms', 'map_max_age_ms', 'odom_mean_ms', 'odom_max_age_ms',
                  'scan_age_p95_ms', 'input_abs_p95_ms', 'tf_abs_p95_ms', 'tf_abs_max_ms',
                  'within_target', 'error']
        completed = []
        csv_path = directory / 'results.csv'
        settings_path = directory / 'sweep-settings.json'
        settings = dict(trials=[list(trial) for trial in trials], slam=params,
                        seconds=args.seconds, warmup=args.warmup, target_ms=args.target_ms)
        saved = 0
        if args.resume:
            if settings_path.exists() and json.loads(settings_path.read_text()) != settings:
                raise RuntimeError('Use the same grid, timing and SLAM settings as the saved run')
            with csv_path.open(newline='') as previous:
                reader = csv.DictReader(previous, strict=True)
                if reader.fieldnames != fields:
                    raise RuntimeError('Unexpected results.csv header')
                for number, row in enumerate(reader, 1):
                    if None in row or None in row.values() or row['trial'] != str(number) or number > len(trials):
                        raise RuntimeError(f'Incomplete or unexpected CSV row for trial {number}')
                    key = tuple(float(row[name]) if row[name] else None for name in
                                ('scan_rate_hz', 'publish_period_s', 'voxel_size_m', 'requested_timeout_s'))
                    if key != trials[number - 1]:
                        raise RuntimeError(f'Trial {number} used different settings in the saved run')
                    if row['status'] == 'ok':
                        for name in ('scan_rate_hz', 'publish_period_s', 'applied_timeout_s',
                                     'tf_abs_p95_ms', 'tf_abs_max_ms', 'input_abs_p95_ms'):
                            row[name] = float(row[name])
                        meets_target = row['tf_abs_max_ms'] <= args.target_ms
                        if row['within_target'] != str(meets_target):
                            raise RuntimeError('Use the same delay target as the saved run')
                        row['within_target'] = meets_target
                        completed.append(row)
                    elif row['status'] != 'invalid':
                        raise RuntimeError(f'Unknown status for saved trial {number}')
                    saved = number
            print(f'Keeping {saved} saved trials out of {len(trials)}', flush=True)
        if not settings_path.exists():
            settings_path.write_text(json.dumps(settings, indent=2))
        with csv_path.open('a' if args.resume else 'x', newline='') as output:
            writer = csv.DictWriter(output, fieldnames=fields)
            if not args.resume:
                writer.writeheader()
                output.flush()
            for number, trial in enumerate(trials[saved:], saved + 1):
                rate, period, voxel, wait = trial
                row = dict(trial=number, scan_rate_hz=rate, publish_period_s=period,
                           voxel_size_m=voxel, requested_timeout_s=wait)
                print(f'Starting trial {number}/{len(trials)}', flush=True)
                trial_dir = directory
                if (directory / f'trial-{number}.yaml').exists():
                    trial_dir = Path(tempfile.mkdtemp(prefix=f'retry-{number}-', dir=directory))
                try:
                    metrics = run_trial(params, trial, number, trial_dir, args)
                except RuntimeError as error:
                    row.update(status='invalid', error=str(error))
                    print(f'Trial {number} invalid: {error}. See {trial_dir}/trial-{number}-*.log', flush=True)
                else:
                    row.update(metrics, status='ok',
                               within_target=metrics['tf_abs_max_ms'] <= args.target_ms)
                    completed.append(row)
                    print(f"Trial {number}: p95 {row['tf_abs_p95_ms']:.2f} ms, "
                          f"max {row['tf_abs_max_ms']:.2f} ms", flush=True)
                writer.writerow(row)
                output.flush()
        if not completed:
            raise RuntimeError(f'No valid trials. Read the logs in {directory}')
        best = min(completed, key=lambda row: (row['tf_abs_p95_ms'], row['tf_abs_max_ms']))
        print(f"Closest by p95: trial {best['trial']}, scan_rate_hz={best['scan_rate_hz']:g}, "
              f"publish_period_s={best['publish_period_s']:g}, voxel_m={best['voxel_size_m']}, "
              f"timeout_s={best['applied_timeout_s']:g}, p95={best['tf_abs_p95_ms']:.2f} ms")
        freshest = min(completed, key=lambda row: row['input_abs_p95_ms'])
        print(f"Freshest input timestamps: trial {freshest['trial']}, "
              f"p95={freshest['input_abs_p95_ms']:.2f} ms")
        passed = [str(row['trial']) for row in completed if row['within_target']]
        print(f"Trials within {args.target_ms:g} ms at every sample: {', '.join(passed) or 'none'}")
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, RuntimeError, LookupError, ValueError, csv.Error) as error:
        sys.exit(str(error))
FRIDGEBOT_FILE
cat > "$work/scripts/sweep_tf_delay.sh" <<'FRIDGEBOT_FILE'
#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/ros_env.sh"
# Keep two sweeps on this robot from starting competing SLAM publishers
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/fridgebot-tf-sweep-${UID}-${ROS_DOMAIN_ID}.lock"
flock -n 9 || { echo 'Another transform test is running' >&2; exit 1; }
exec python3 -m fridgebot.navigation.sweep_tf_delay "$@"
FRIDGEBOT_FILE

if [[ "${1:-}" == resume ]]; then
    shift
    shopt -s nullglob
    runs=("$HOME"/tf-sweep-*/results.csv)
    if (( ${#runs[@]} == 0 )); then
        echo 'No saved grid searches under ~/tf-sweep-*' >&2
        exit 1
    fi
    choices=()
    for results in "${runs[@]}"; do
        count=$(awk 'END {print (NR > 0 ? NR - 1 : 0)}' "$results")
        choices+=("$count saved trials  ${results%/results.csv}")
    done
    PS3='Select the run number: '
    select choice in "${choices[@]}"; do
        [[ -n "$choice" ]] || continue
        results=${runs[REPLY-1]}
        set -- --resume "${results%/results.csv}" "$@"
        break
    done
    [[ "${1:-}" == --resume ]] || exit 1
fi

if [[ "${1:-}" == diagnose ]]; then
    source "$work/scripts/ros_env.sh"
    python3 - <<'PYTHON'
from pathlib import Path
from time import monotonic

import rclpy
import yaml

from fridgebot.navigation.tf_delay_probe import TfDelayProbe

params = yaml.safe_load(Path('config/slam.yaml').read_text())['slam_toolbox']['ros__parameters']
rclpy.init()
probe = TfDelayProbe(params, 0, 0, name='tf_sweep_diagnostic')
try:
    print('Checking the current map and TF for 10 seconds', flush=True)
    seen = [set(), set()]
    end = monotonic() + 10
    while monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=0.1)
        for edge, history in zip(probe.edges, seen):
            if edge in probe.stamps:
                history.add(probe.stamps[edge])
    print(probe.readiness(seen))
finally:
    probe.destroy_node()
    rclpy.try_shutdown()
PYTHON
    exit
fi

if [[ "${1:-}" == interfaces ]]; then
    shift
    source "$work/scripts/ros_env.sh"
    ros2 launch ./launch/robot_interfaces.launch.xml start_odometry:=false "$@"
else
    bash "$work/scripts/sweep_tf_delay.sh" --grid-search "$@"
fi
