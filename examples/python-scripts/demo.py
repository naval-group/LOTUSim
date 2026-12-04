import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geographic_msgs.msg import GeoPoint
from lotusim_msgs.msg import VesselPositionArray
from lotusim_msgs.msg import MASCmd as MASCmdMsg
from lotusim_msgs.action import MASCmd, MASCmdArray
import math

SPAWN_LATITUDE = 1.2421
SPAWN_LONGITUDE = 103.7198
SPAWN_ALTITUDE = 0.0

def bearing_to_enu_yaw_rad(bearing_deg: float) -> float:
    """Compass bearing (deg, 0 = North, clockwise) -> MASCmd.heading (rad, ENU yaw)."""
    return math.radians(90.0 - bearing_deg)

class RadarTestSpawner(Node):
    def __init__(self):
        super().__init__('demo_test_spawner')

        self.pose_subscription = self.create_subscription(
            VesselPositionArray,
            '/lotusim/poses',
            self.poses_callback,
            10)
        
        self.mas_action_client = ActionClient(
            self,
            MASCmd,
            '/lotusim/mas_cmd'
        )
        self.mas_array_action_client = ActionClient(
            self,
            MASCmdArray,
            '/lotusim/mas_cmd_array'
        )
        self.vessel_poses = {}
        self.vessel_id = 0

    def poses_callback(self, msg):
        for vessel_position in msg.vessels:
            lat = vessel_position.geo_point.latitude
            lon = vessel_position.geo_point.longitude
            self.vessel_poses[vessel_position.vessel_name] = (lat, lon)

    def spawn_static_dtmb(self, heading_deg=0.0):
        """Spawn a single dtmb ship at the center"""
        msg = MASCmdMsg()
        msg.cmd_type = MASCmdMsg.CREATE_CMD
        
        msg.model_name = "cargo_ship"  
        msg.vessel_name = "cargo_ship_0" 

        geo = GeoPoint()
        geo.latitude = SPAWN_LATITUDE
        geo.longitude = SPAWN_LONGITUDE
        geo.altitude = SPAWN_ALTITUDE
        msg.geo_point = geo
        msg.heading = bearing_to_enu_yaw_rad(heading_deg)

        msg.sdf_string = """
        <lotus_param>
            <waypoint_follower>
                <follower>
                    <loop>true</loop>
                    <linear_accel_limit>0.5</linear_accel_limit>
                    <angular_accel_limit>0.005</angular_accel_limit>
                    <angular_velocities_limits>0.01</angular_velocities_limits>
                    <range_tolerance>2</range_tolerance>
                    <circle>
                        <radius>50</radius>
                    </circle>
                </follower>
            </waypoint_follower>
            <render_interface>
                <publish_render>true</publish_render>
                <renderer_type_name>cargo_ship</renderer_type_name>
            </render_interface>
        </lotus_param>
        """

        goal_msg = MASCmd.Goal()
        goal_msg.cmd = msg
        self.mas_action_client.wait_for_server()
        return self.mas_action_client.send_goal_async(goal_msg)

    def spawn_frigate_circle(self, n_ships=5, radius_m=60):
        """Spawn n_ships frigate in a circle around the DTMB"""
        goal_msg = MASCmdArray.Goal()

        for i in range(n_ships):
            angle = (2 * math.pi / n_ships) * i
            lat_offset = (radius_m / 111111.0) * math.cos(angle)  # approx conversion: 1 deg lat ~ 111km
            lon_offset = (radius_m / (111111.0 * math.cos(math.radians(SPAWN_LATITUDE)))) * math.sin(angle)

            msg = MASCmdMsg()
            msg.cmd_type = MASCmdMsg.CREATE_CMD
            msg.model_name = "lrauv"
            msg.vessel_name = f"lrauv_{i}"

            geo = GeoPoint()
            geo.latitude = SPAWN_LATITUDE + lat_offset
            geo.longitude = SPAWN_LONGITUDE + lon_offset
            geo.altitude = SPAWN_ALTITUDE
            msg.geo_point = geo
            msg.heading = bearing_to_enu_yaw_rad(math.degrees(angle) % 360.0)

            # Static LRAUV (no physics)
            msg.sdf_string = """
            <lotus_param>
                <waypoint_follower>
                    <follower>
                        <loop>true</loop>
                        <linear_accel_limit>0.5</linear_accel_limit>
                        <angular_accel_limit>0.005</angular_accel_limit>
                        <angular_velocities_limits>0.01</angular_velocities_limits>
                        <range_tolerance>2</range_tolerance>
                        <circle>
                            <radius>20</radius>
                        </circle>
                    </follower>
                </waypoint_follower>
                <render_interface>
                    <publish_render>true</publish_render>
                    <renderer_type_name>lrauv</renderer_type_name>
                </render_interface>
            </lotus_param>
            """
            goal_msg.cmd.append(msg)

        self.mas_array_action_client.wait_for_server()
        return self.mas_array_action_client.send_goal_async(goal_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RadarTestSpawner()

    # Spawn central dtmb ship
    future_dtmb = node.spawn_static_dtmb(heading_deg=90.0)
    rclpy.spin_until_future_complete(node, future_dtmb)
    node.get_logger().info("Cargo ship spawned")

    future_frigate= node.spawn_frigate_circle(n_ships=5, radius_m=50)
    rclpy.spin_until_future_complete(node, future_frigate)
    node.get_logger().info("5 frigate ships spawned around dtmb")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down node")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()