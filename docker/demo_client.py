#!/usr/bin/env python3
"""ROS 2 client for the LOTUSim demo, after examples/python-scripts/controlling_ships.py.

Two modes:
  control  spawn an LRAUV through the multi-agent system (MASCmd action), let it
           drift with 0 rpm, then drive its propeller (VesselCmdArray JSON
           commands to xdyn) and measure how far it moved on /lotusim/poses.
  observe  record the vessels already in the world (the two frigates of
           xdyn_multithread_test.world) and report their pose excursions.

Writes a CSV trace (time, vessel, x, y, z, lat, lon, alt, sog) to --csv and
prints one JSON summary line prefixed with "[client] SUMMARY ".
"""
import argparse
import csv
import json
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geographic_msgs.msg import GeoPoint
from lotusim_msgs.action import MASCmd
from lotusim_msgs.msg import MASCmd as MASCmdMsg
from lotusim_msgs.msg import VesselCmd, VesselCmdArray, VesselPositionArray

# Same spawn point and LOTUSim parameters as controlling_ships.py.
SPAWN_LATITUDE = 1.2605794416293148
SPAWN_LONGITUDE = 103.7516212463379
SPAWN_ALTITUDE = -30.0
LRAUV_PARAMS = """
<lotus_param>
    <render_interface>
        <publish_render>true</publish_render>
        <renderer_type_name>lrauv</renderer_type_name>
    </render_interface>
    <physics_engine_interface>
    <underwater>
        <interface_type>XDynWebSocket</interface_type>
        <uri>ws://127.0.0.1:12346</uri>
        <thrusters>
            <thrusters1>propeller</thrusters1>
        </thrusters>
    </underwater>
    <surface>
        <interface_type>XDynWebSocket</interface_type>
        <uri>ws://127.0.0.1:12345</uri>
        <thrusters>
            <thrusters1>propeller</thrusters1>
        </thrusters>
    </surface>
    <init_state>Underwater</init_state>
    </physics_engine_interface>
</lotus_param>
"""


class DemoClient(Node):
    def __init__(self, csv_path):
        super().__init__('osrr_demo_client')
        self.t0 = time.monotonic()
        self.latest = {}
        self.history = {}
        self.csv_file = open(csv_path, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['t', 'vessel', 'x', 'y', 'z', 'lat', 'lon', 'alt', 'sog'])
        self.create_subscription(VesselPositionArray, '/lotusim/poses', self.on_poses, 10)
        self.cmd_pub = self.create_publisher(VesselCmdArray, '/lotusim/vessel_cmd_array', 10)
        self.mas_client = ActionClient(self, MASCmd, '/lotusim/mas_cmd')

    def on_poses(self, msg):
        now = time.monotonic() - self.t0
        for v in msg.vessels:
            p = v.pose.position
            g = v.geo_point
            row = (now, p.x, p.y, p.z, g.latitude, g.longitude, g.altitude, v.speed_over_ground)
            self.latest[v.vessel_name] = row
            self.history.setdefault(v.vessel_name, []).append(row)
            self.writer.writerow([f'{now:.2f}', v.vessel_name] + [f'{x:.6f}' for x in row[1:]])

    def spin_for(self, seconds, every=None, action=None):
        end = time.monotonic() + seconds
        next_action = time.monotonic()
        while rclpy.ok() and time.monotonic() < end:
            if action is not None and time.monotonic() >= next_action:
                action()
                next_action += every
            rclpy.spin_once(self, timeout_sec=0.05)

    def spawn_lrauv(self, timeout):
        if not self.mas_client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError('MASCmd action server /lotusim/mas_cmd not available')
        cmd = MASCmdMsg()
        cmd.cmd_type = MASCmdMsg.CREATE_CMD
        cmd.model_name = 'lrauv'
        cmd.vessel_name = 'lrauv_0'
        geo = GeoPoint()
        geo.latitude = SPAWN_LATITUDE
        geo.longitude = SPAWN_LONGITUDE
        geo.altitude = SPAWN_ALTITUDE
        cmd.geo_point = geo
        cmd.sdf_string = LRAUV_PARAMS
        goal = MASCmd.Goal()
        goal.cmd = cmd
        future = self.mas_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('spawn goal rejected')
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        res = result_future.result()
        if res is None or not res.result.result:
            raise RuntimeError('spawn failed')
        return res.result.name

    def send_rpm(self, vessel, rpm, pd):
        arr = VesselCmdArray()
        cmd = VesselCmd()
        cmd.vessel_name = vessel
        cmd.cmd_string = json.dumps({'propeller(rpm)': rpm, 'propeller(P/D)': pd})
        arr.cmds.append(cmd)
        self.cmd_pub.publish(arr)

    def close(self):
        self.csv_file.close()


def dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in (1, 2, 3)))


def run_control(node, args):
    name = node.spawn_lrauv(args.timeout)
    print(f'[client] spawned {name}', flush=True)
    node.spin_for(args.drift)
    if name not in node.latest:
        return {'mode': 'control', 'vessel': name, 'ok': False, 'reason': 'no pose received'}
    start = node.latest[name]
    print(f'[client] drift phase {args.drift:.0f}s done, pose x={start[1]:.2f} y={start[2]:.2f} z={start[3]:.2f}', flush=True)
    node.spin_for(args.drive, every=0.5, action=lambda: node.send_rpm(name, args.rpm, args.pd))
    end = node.latest[name]
    moved = dist(start, end)
    print(f'[client] drive phase {args.drive:.0f}s at {args.rpm:.0f} rpm, pose x={end[1]:.2f} y={end[2]:.2f} z={end[3]:.2f}', flush=True)
    return {'mode': 'control', 'vessel': name, 'pose_msgs': len(node.history[name]),
            'start_xyz': [round(v, 3) for v in start[1:4]], 'end_xyz': [round(v, 3) for v in end[1:4]],
            'moved_m': round(moved, 3), 'sog_end': round(end[7], 3),
            'ok': moved >= args.min_move}


def run_observe(node, args):
    node.spin_for(args.drive)
    vessels = {}
    ok = len(node.history) >= args.min_vessels
    for name, rows in sorted(node.history.items()):
        zs = [r[3] for r in rows]
        vessels[name] = {'pose_msgs': len(rows), 'moved_m': round(dist(rows[0], rows[-1]), 3),
                         'z_min': round(min(zs), 3), 'z_max': round(max(zs), 3)}
        ok = ok and len(rows) > 1
    return {'mode': 'observe', 'vessels': vessels, 'ok': ok}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('mode', choices=['control', 'observe'])
    ap.add_argument('--csv', required=True)
    ap.add_argument('--drift', type=float, default=5.0)
    ap.add_argument('--drive', type=float, default=30.0)
    ap.add_argument('--rpm', type=float, default=200.0)
    ap.add_argument('--pd', type=float, default=0.88)
    ap.add_argument('--min-move', type=float, default=1.0)
    ap.add_argument('--min-vessels', type=int, default=2)
    ap.add_argument('--timeout', type=float, default=60.0)
    args = ap.parse_args()

    rclpy.init()
    node = DemoClient(args.csv)
    try:
        if args.mode == 'control':
            summary = run_control(node, args)
        else:
            summary = run_observe(node, args)
    except RuntimeError as err:
        summary = {'mode': args.mode, 'ok': False, 'reason': str(err)}
    finally:
        node.close()
    print('[client] SUMMARY ' + json.dumps(summary), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if summary.get('ok') else 1


if __name__ == '__main__':
    sys.exit(main())
