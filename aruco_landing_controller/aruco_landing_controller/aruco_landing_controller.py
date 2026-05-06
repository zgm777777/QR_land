import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import TwistStamped
from ros2_aruco_interfaces.msg import ArucoMarkers
from px4_msgs.msg import VehicleLocalPosition
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


class ArucoLandingController(Node):

    def __init__(self):
        super().__init__('aruco_landing_controller')

        self.declare_parameter('marker_topic', '/aruco_markers')
        self.declare_parameter('velocity_topic', '/aruco/velocity_cmd')
        self.declare_parameter('target_id', 0)
        self.declare_parameter('kp_xy', 0.35)
        self.declare_parameter('max_xy_speed', 0.30)
        self.declare_parameter('descend_speed', 0.20)
        self.declare_parameter('align_threshold', 0.15)
        self.declare_parameter('slow_align_threshold', 0.30)
        self.declare_parameter('land_height', 0.30)
        self.declare_parameter('marker_timeout', 0.3)
        self.declare_parameter('max_lock_time', 10.0)
        self.declare_parameter('sign_x', 1.0)
        self.declare_parameter('sign_y', 1.0)
        self.declare_parameter('enable_descent', False)
        self.declare_parameter('local_position_topic', '/fmu/out/vehicle_local_position')
        self.declare_parameter('require_valid_heading', True)
        self.declare_parameter('active_on_start', False)

        marker_topic = self.get_parameter('marker_topic').get_parameter_value().string_value
        velocity_topic = self.get_parameter('velocity_topic').get_parameter_value().string_value
        self.target_id = self.get_parameter('target_id').get_parameter_value().integer_value
        self.kp_xy = self.get_parameter('kp_xy').get_parameter_value().double_value
        self.max_xy_speed = self.get_parameter('max_xy_speed').get_parameter_value().double_value
        self.descend_speed = self.get_parameter('descend_speed').get_parameter_value().double_value
        self.align_threshold = self.get_parameter('align_threshold').get_parameter_value().double_value
        self.slow_align_threshold = self.get_parameter('slow_align_threshold').get_parameter_value().double_value
        self.land_height = self.get_parameter('land_height').get_parameter_value().double_value
        self.marker_timeout = self.get_parameter('marker_timeout').get_parameter_value().double_value
        self.max_lock_time = self.get_parameter('max_lock_time').get_parameter_value().double_value
        self.sign_x = self.get_parameter('sign_x').get_parameter_value().double_value
        self.sign_y = self.get_parameter('sign_y').get_parameter_value().double_value

        # Launch passes bool as string, handle both types
        val = self.get_parameter('enable_descent').value
        if isinstance(val, str):
            self.enable_descent = val.lower() in ('true', '1')
        else:
            self.enable_descent = bool(val)

        local_pos_topic = self.get_parameter('local_position_topic').get_parameter_value().string_value

        # Launch passes bool as string, handle both types
        rvh = self.get_parameter('require_valid_heading').value
        if isinstance(rvh, str):
            self.require_valid_heading = rvh.lower() in ('true', '1')
        else:
            self.require_valid_heading = bool(rvh)

        # Active state: default inactive — must be explicitly enabled via service
        aos = self.get_parameter('active_on_start').value
        if isinstance(aos, str):
            self.active = aos.lower() in ('true', '1')
        else:
            self.active = bool(aos)

        self._latest_marker = None
        self._marker_time = None
        self._aligned_logged = False

        # Descent lock: once descent starts, continue even if marker leaves FOV
        self._descent_locked = False
        self._descent_lock_time = None

        # PX4 heading (NED radians from north)
        self.current_heading = None
        self._heading_warned = False

        self._marker_sub = self.create_subscription(
            ArucoMarkers, marker_topic, self._marker_cb, 10)
        self._vel_pub = self.create_publisher(TwistStamped, velocity_topic, 10)
        self._timer = self.create_timer(0.05, self._control_cb)  # 20Hz

        # PX4 uses best-effort for outgoing topics
        local_pos_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)

        self._local_pos_sub = self.create_subscription(
            VehicleLocalPosition, local_pos_topic, self._local_pos_cb, local_pos_qos)

        # SetBool service for manual enable/disable
        self._set_active_srv = self.create_service(
            SetBool,
            '/aruco_landing/set_active',
            self._on_set_active)

        # Active status topic for GUI and debugging
        self._active_pub = self.create_publisher(Bool, '/aruco_landing/active', 10)
        self._status_pub = self.create_publisher(String, '/aruco_landing/status', 10)

        self.get_logger().info('=== Aruco Landing Controller ===')
        self.get_logger().info(f'Target marker ID      : {self.target_id}')
        self.get_logger().info(f'kp_xy                 : {self.kp_xy}')
        self.get_logger().info(f'max_xy_speed          : {self.max_xy_speed}')
        self.get_logger().info(f'descend_speed         : {self.descend_speed}')
        self.get_logger().info(f'align_thresh          : {self.align_threshold}')
        self.get_logger().info(f'slow_align            : {self.slow_align_threshold}')
        self.get_logger().info(f'land_height           : {self.land_height}')
        self.get_logger().info(f'sign_x                : {self.sign_x}')
        self.get_logger().info(f'sign_y                : {self.sign_y}')
        self.get_logger().info(f'enable_descent        : {self.enable_descent}')
        self.get_logger().info(f'local_position_topic  : {local_pos_topic}')
        self.get_logger().info(f'require_valid_heading : {self.require_valid_heading}')
        self.get_logger().info('yaw compensation        : enabled')
        self.get_logger().info('Control rate            : 20Hz')
        self.get_logger().info(f'active_on_start       : {self.active}')
        self.get_logger().info(f'velocity_topic        : {velocity_topic}')

        # Publish initial active status
        self._publish_active()
        self._publish_status('INACTIVE' if not self.active else 'ACTIVE')

    def _marker_cb(self, msg: ArucoMarkers):
        self._latest_marker = msg
        self._marker_time = self.get_clock().now()

    def _local_pos_cb(self, msg: VehicleLocalPosition):
        if msg.heading_good_for_control or not self.require_valid_heading:
            self.current_heading = msg.heading
            self._heading_warned = False

    def _control_cb(self):
        now = self.get_clock().now()

        # ── Active gating: if not active, block all control output ──
        if not self.active:
            self._descent_locked = False
            self._descent_lock_time = None
            return

        # Heading check
        if self.current_heading is None:
            if not self._heading_warned:
                self.get_logger().warn('Waiting for valid PX4 heading...')
                self._heading_warned = True
            self._publish(0.0, 0.0, 0.0)
            return
        self._heading_warned = False

        # Check marker timeout
        marker_expired = False
        if self._marker_time is None:
            marker_expired = True
        else:
            elapsed = (now - self._marker_time).nanoseconds / 1e9
            if elapsed > self.marker_timeout:
                marker_expired = True

        # Marker lost while descending → continue descent briefly
        if marker_expired or self._latest_marker is None:
            if self.enable_descent and self._descent_locked:
                elapsed_lock = (now - self._descent_lock_time).nanoseconds / 1e9
                if elapsed_lock < self.max_lock_time:
                    self.get_logger().info(
                        f'Marker lost, continuing descent vz={-self.descend_speed:.2f} '
                        f'(lock={elapsed_lock:.1f}s)')
                    self._publish(0.0, 0.0, -abs(self.descend_speed))
                    self._publish_status('LOCKED_DESCENT')
                    return
                else:
                    self.get_logger().warn(
                        f'Marker lost for too long ({elapsed_lock:.1f}s), aborting descent')
                    self._descent_locked = False
            self._publish(0.0, 0.0, 0.0)
            self._publish_status('MARKER_LOST')
            return

        # Find target marker
        pose = None
        for i, mid in enumerate(self._latest_marker.marker_ids):
            if mid == self.target_id:
                if i < len(self._latest_marker.poses):
                    pose = self._latest_marker.poses[i]
                break

        if pose is None:
            if self.enable_descent and self._descent_locked:
                elapsed_lock = (now - self._descent_lock_time).nanoseconds / 1e9
                if elapsed_lock < self.max_lock_time:
                    self._publish(0.0, 0.0, -abs(self.descend_speed))
                    self._publish_status('LOCKED_DESCENT')
                    return
                else:
                    self._descent_locked = False
            self._publish(0.0, 0.0, 0.0)
            return

        aruco_x = pose.position.x
        aruco_y = pose.position.y
        aruco_z = pose.position.z

        horizontal_error = math.sqrt(aruco_x ** 2 + aruco_y ** 2)

        # Near landing height → stop, unlock descent
        if aruco_z <= self.land_height:
            self.get_logger().info(f'Near landing height (z={aruco_z:.3f} <= {self.land_height}), stopping.')
            self._descent_locked = False
            self._publish(0.0, 0.0, 0.0)
            return

        # Body-frame velocity from P-control
        v_body_right = self.sign_x * self.kp_xy * aruco_x
        v_body_forward = self.sign_y * self.kp_xy * aruco_y

        # Slow down near center to reduce oscillation (on body velocity)
        if horizontal_error < self.slow_align_threshold and horizontal_error > 0.001:
            ratio = horizontal_error / self.slow_align_threshold
            v_body_right *= ratio
            v_body_forward *= ratio

        # Rotate body-frame velocity → NED world velocity
        psi = self.current_heading
        cos_psi = math.cos(psi)
        sin_psi = math.sin(psi)
        v_n = cos_psi * v_body_forward - sin_psi * v_body_right
        v_e = sin_psi * v_body_forward + cos_psi * v_body_right

        # NED → ENU (velocity_controller expects ENU)
        vx = v_e
        vy = v_n

        # Clamp ENU velocities
        vx = max(-self.max_xy_speed, min(self.max_xy_speed, vx))
        vy = max(-self.max_xy_speed, min(self.max_xy_speed, vy))

        # XY alignment check
        if horizontal_error < self.align_threshold:
            if not self._aligned_logged:
                self.get_logger().warn('xy已对齐 可以降落')
                self._aligned_logged = True
        else:
            self._aligned_logged = False
            if self._descent_locked:
                self.get_logger().warn('Alignment lost, aborting descent')
                self._descent_locked = False

        # Descent logic
        if self.enable_descent and horizontal_error < self.align_threshold and aruco_z > self.land_height:
            vz = -abs(self.descend_speed)
            if not self._descent_locked:
                self._descent_locked = True
                self._descent_lock_time = now
                self.get_logger().info('Descent lock engaged')
            self._publish_status('DESCENDING')
        else:
            vz = 0.0
            self._publish_status('ALIGNING')

        self._publish(vx, vy, vz)

    def _publish(self, vx, vy, vz):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.linear.z = vz
        msg.twist.angular.z = 0.0
        self._vel_pub.publish(msg)

    # ── Service callback: /aruco_landing/set_active ──
    def _on_set_active(self, request, response):
        if request.data:
            self.active = True
            self._descent_locked = False
            self._descent_lock_time = None
            self._aligned_logged = False
            response.success = True
            response.message = 'ArUco landing activated.'
            self.get_logger().info('ArUco landing controller ACTIVATED.')
        else:
            self.active = False
            self._descent_locked = False
            self._descent_lock_time = None
            self._aligned_logged = False
            # Publish zero velocity to clear any residual command
            self._publish(0.0, 0.0, 0.0)
            response.success = True
            response.message = 'ArUco landing deactivated.'
            self.get_logger().info('ArUco landing controller DEACTIVATED.')

        self._publish_active()
        self._publish_status('INACTIVE' if not self.active else 'ACTIVE')
        return response

    def _publish_active(self):
        msg = Bool()
        msg.data = self.active
        self._active_pub.publish(msg)

    def _publish_status(self, status: str):
        msg = String()
        msg.data = status
        self._status_pub.publish(msg)


def main():
    rclpy.init()
    node = ArucoLandingController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
