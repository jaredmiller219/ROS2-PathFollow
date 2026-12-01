"""Coordinate sensor data, obstacle avoidance, and robot movement."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from obstacle_avoidance import ObstacleAvoidance
from odometry import OdometryTracker

try:
    from irobot_create_msgs.msg import HazardDetectionVector
except ImportError:
    HazardDetectionVector = None

try:
    from irobot_create_msgs.msg import AudioNoteVector, AudioNote
    from builtin_interfaces.msg import Duration
except ImportError:
    AudioNoteVector = None
    AudioNote = None
    Duration = None

"""
Each /scan message contains distances at different angles.
The controller passes the scan directly to ObstacleAvoidance,
which projects valid readings into world coordinates using the robot's pose
and finds obstacles blocking the planned path corridor, then executes a
measured turn-drive-return maneuver around them.
"""


class RobotController(Node):
    # Occupancy-grid cell width in meters; change this to adjust map resolution.
    # possibly chnage to 0.3 (1 foot is 0.3 meters), or 0.2 is another option
    OCCUPANCY_GRID_RESOLUTION = 0.1

    # Acceptable distance from the final goal before the robot declares success.
    GOAL_TOLERANCE = 0.03

    # Angle threshold for deciding a turn leg has reached its target heading.
    LEG_ANGLE_TOLERANCE = 0.08

    # Distance tolerance for deciding a drive leg has covered its distance.
    LEG_DISTANCE_TOLERANCE = 0.03

    # How often the movement controller updates the robot's motion.
    CONTROL_PERIOD_SECONDS = 0.1

    # Maximum forward speed allowed while navigating.
    MAX_LINEAR_SPEED = 2

    # Minimum forward speed to keep the robot moving when not turning in place.
    MIN_LINEAR_SPEED = 0.5

    # Maximum angular velocity allowed during turning adjustments.
    MAX_ANGULAR_SPEED = 0.7

    # Angle threshold beyond which the robot rotates in place instead of driving forward.
    TURN_IN_PLACE_THRESHOLD = 0.25

    # Gain applied when computing turn commands toward a target heading.
    TURN_GAIN = 1.5

    # HazardDetection.type value for a bumper hit (irobot_create_msgs).
    BUMP_HAZARD_TYPE = 1

    # Bump recovery maneuver: turn right, drive out, turn back, drive forward.
    BUMP_TURN_ANGLE = math.pi / 2
    BUMP_ESCAPE_DISTANCE = 0.2
    BUMP_ADVANCE_DISTANCE = 0.3
    BUMP_LINEAR_SPEED = 0.2
    BUMP_ANGULAR_SPEED = 0.7
    BUMP_ANGLE_TOLERANCE = 0.08
    BUMP_PHASE_TIMEOUT_SECONDS = 5.0

    @classmethod
    def run(cls, goal_distance: float, victory_melody: str = "custom", args=None) -> None:
        """Initialize ROS, run navigation, and clean up."""
        rclpy.init(args=args)
        controller = None
        executor = None

        try:
            controller = cls(goal_distance, victory_melody=victory_melody)
            executor = SingleThreadedExecutor()
            for node in (controller.odometry, controller):
                executor.add_node(node)

            controller.start()
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            print("Navigation interrupted by user.")
        finally:
            if controller is not None:
                controller.shutdown_controller()
            if executor is not None:
                executor.shutdown()
            if rclpy.ok():
                rclpy.shutdown()

    def __init__(self, goal_distance: float, victory_melody: str = "custom"):
        if (
            not isinstance(goal_distance, (int, float))
            or not math.isfinite(goal_distance)
            or goal_distance < 0.0
        ):
            raise ValueError("goal_distance must be finite and non-negative")

        super().__init__("robot_controller")
        self.goal_distance = float(goal_distance)
        self.victory_melody = victory_melody

        self.odometry = OdometryTracker()

        self.obstacle_avoidance: ObstacleAvoidance | None = None
        self._leg_index: int | None = None
        self._leg_start_position: tuple[float, float] | None = None
        self.start_position: tuple[float, float] | None = None
        self.start_orientation: float | None = None
        self.goal_position: tuple[float, float] | None = None
        self.navigation_state = "WAITING_FOR_SENSORS"
        self._latest_scan: LaserScan | None = None

        self.command_publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self._last_cmd_vel_subscriber_count: int | None = None
        if AudioNoteVector is not None:
            self.audio_publisher = self.create_publisher(AudioNoteVector, "/cmd_audio", 10)
        else:
            self.audio_publisher = None
        self.scan_subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            rclpy.qos.qos_profile_sensor_data,
        )
        self._bumper_pressed = False
        self._bump_recovery: dict | None = None
        if HazardDetectionVector is not None:
            self.hazard_subscription = self.create_subscription(
                HazardDetectionVector,
                "/hazard_detection",
                self.hazard_callback,
                rclpy.qos.qos_profile_sensor_data,
            )
        self.control_timer = None

    def start(self) -> None:
        """Start periodic movement control after executor setup."""
        if self.control_timer is None:
            self.control_timer = self.create_timer(
                self.CONTROL_PERIOD_SECONDS,
                self.movement_callback,
            )

    def scan_callback(self, scan: LaserScan) -> None:
        """Store the latest LiDAR scan for obstacle avoidance."""
        self._latest_scan = scan

    def hazard_callback(self, msg: HazardDetectionVector) -> None:
        """Start the bump escape maneuver on a rising bumper edge."""
        bump_pressed = any(
            detection.type == self.BUMP_HAZARD_TYPE
            for detection in msg.detections
        )
        if (
            bump_pressed
            and not self._bumper_pressed
            and self._bump_recovery is None
            and self.navigation_state not in ("GOAL_REACHED", "BLOCKED", "STOPPED")
        ):
            print("\n[debug] Bumper hit; starting recovery maneuver.")
            self.navigation_state = "BUMP_RECOVERY"
            self._bump_recovery = self._new_recovery_phase(
                "TURN_RIGHT",
                self.odometry.get_orientation(),
                self.odometry.get_position(),
            )
        self._bumper_pressed = bump_pressed

    def sensors_are_ready(self) -> bool:
        """Wait until odometry and a valid LiDAR scan are available."""
        return self.odometry.has_received_odometry and self._latest_scan is not None

    def movement_callback(self) -> None:
        """Update the route and publish one movement command."""
        cmd_vel_subscribers = self.count_subscribers("/cmd_vel")
        if cmd_vel_subscribers != self._last_cmd_vel_subscriber_count:
            print(
                "\n[debug] /cmd_vel subscribers\n"
                f"\tvisible to controller: {cmd_vel_subscribers}"
            )
            self._last_cmd_vel_subscriber_count = cmd_vel_subscribers

        if self.navigation_state in ("GOAL_REACHED", "BLOCKED", "STOPPED"):
            self.publish_stop()
            return

        if not self.sensors_are_ready():
            print(
                "\n[debug] Waiting for sensors\n"
                f"\todometry: {self.odometry.has_received_odometry}\n"
                f"\tlidar_scan: {self._latest_scan is not None}\n"
                f"\tscan_publishers: {self.count_publishers('/scan')}"
            )
            self.publish_stop()
            return

        if self._bump_recovery is not None:
            self._run_bump_recovery()
            return

        current_position = self.odometry.get_position()
        current_orientation = self.odometry.get_orientation()
        print(
            "\n[debug] Control update\n"
            f"\tstate: {self.navigation_state}\n"
            f"\tposition: {current_position}\n"
            f"\torientation: {current_orientation:.3f}"
        )
        self._initialize_route(current_position, current_orientation)

        if self.has_reached_goal(current_position):
            self.navigation_state = "GOAL_REACHED"
            self.publish_stop()
            self.get_logger().info("Destination reached.")
            self._play_goal_sound()
            return

        avoidance = self.obstacle_avoidance
        if avoidance is None:
            self.publish_stop()
            return

        self.navigation_state = avoidance.update(
            current_position,
            current_orientation,
            self._latest_scan,
        )
        print(
            "\n[debug] Obstacle avoidance state\n"
            f"\t{self.navigation_state}"
        )
        if self.navigation_state == ObstacleAvoidance.BLOCKED:
            self.publish_stop()
            self.get_logger().error(
                "No clear bypass is visible; robot stopped."
            )
            return

        leg = avoidance.current_leg
        if leg is not None:
            self._run_leg(
                current_position,
                current_orientation,
                leg,
                avoidance,
            )
            return

        target = self._current_target()
        if target is None:
            print(
                "\n[debug] No navigation target is available\n"
                "\tstopping"
            )
            self.publish_stop()
            return
        print(f"\n[debug] Navigation target\n\ttarget: {target}")

        self.navigate_to_target(
            current_position,
            current_orientation,
            target,
        )

    def _new_recovery_phase(
        self,
        phase: str,
        start_orientation: float,
        start_position: tuple[float, float],
    ) -> dict:
        return {
            "phase": phase,
            "start_orientation": start_orientation,
            "start_position": start_position,
            "deadline": time.monotonic() + self.BUMP_PHASE_TIMEOUT_SECONDS,
        }

    def _run_bump_recovery(self) -> None:
        """Execute the bump escape maneuver one phase at a time."""
        recovery = self._bump_recovery
        if recovery is None:
            return

        phase = recovery["phase"]
        orientation = self.odometry.get_orientation()
        position = self.odometry.get_position()
        command = Twist()
        finished = False

        if phase in ("TURN_RIGHT", "TURN_LEFT"):
            direction = -1.0 if phase == "TURN_RIGHT" else 1.0
            yaw_delta = math.atan2(
                math.sin(orientation - recovery["start_orientation"]),
                math.cos(orientation - recovery["start_orientation"]),
            )
            progress = yaw_delta * direction
            if progress >= self.BUMP_TURN_ANGLE - self.BUMP_ANGLE_TOLERANCE:
                finished = True
            else:
                command.angular.z = direction * self.BUMP_ANGULAR_SPEED
        else:
            target_distance = (
                self.BUMP_ESCAPE_DISTANCE
                if phase == "DRIVE_ESCAPE"
                else self.BUMP_ADVANCE_DISTANCE
            )
            if math.dist(position, recovery["start_position"]) >= target_distance:
                finished = True
            else:
                command.linear.x = self.BUMP_LINEAR_SPEED

        if finished or time.monotonic() > recovery["deadline"]:
            next_phase = {
                "TURN_RIGHT": "DRIVE_ESCAPE",
                "DRIVE_ESCAPE": "TURN_LEFT",
                "TURN_LEFT": "DRIVE_ADVANCE",
            }.get(phase)
            if next_phase is None:
                print("\n[debug] Bump recovery maneuver complete.")
                self._bump_recovery = None
                self.publish_stop()
                return
            print(f"\n[debug] Bump recovery: {phase} done, entering {next_phase}.")
            self._bump_recovery = self._new_recovery_phase(
                next_phase,
                self.odometry.get_orientation(),
                self.odometry.get_position(),
            )
            command = Twist()

        print(
            "\n[debug] Bump recovery\n"
            f"\tphase: {phase}\n"
            f"\tlinear_x: {command.linear.x:.3f}\n"
            f"\tangular_z: {command.angular.z:.3f}"
        )
        if phase in ("TURN_RIGHT", "TURN_LEFT"):
            yaw_delta = math.atan2(
                math.sin(orientation - recovery["start_orientation"]),
                math.cos(orientation - recovery["start_orientation"]),
            )
            print(f"\t\tyaw_delta: {math.degrees(yaw_delta):.1f} deg")
        self.command_publisher.publish(command)

    def _initialize_route(
        self,
        current_position: tuple[float, float],
        current_orientation: float,
    ) -> None:
        if self.goal_position is not None:
            return

        goal_position = (
            current_position[0] + self.goal_distance * math.cos(current_orientation),
            current_position[1] + self.goal_distance * math.sin(current_orientation),
        )
        self.start_position = current_position
        self.start_orientation = current_orientation
        self.goal_position = goal_position
        print(
            "\n[debug] Route initialized\n"
            f"\tstart: {current_position}\n"
            f"\tgoal: {goal_position}\n"
            f"\tgoal_distance: {self.goal_distance:.3f}"
        )
        self.obstacle_avoidance = ObstacleAvoidance(
            current_position,
            goal_position,
        )
        self.navigation_state = ObstacleAvoidance.GO_TO_GOAL

    def _current_target(self) -> tuple[float, float] | None:
        if self.navigation_state == ObstacleAvoidance.GO_TO_GOAL:
            return self.goal_position
        return None

    def _run_leg(
        self,
        current_position: tuple[float, float],
        current_orientation: float,
        leg: tuple[str, float, float],
        avoidance: ObstacleAvoidance,
    ) -> None:
        """Execute one bypass maneuver leg: turn or drive a set distance."""
        phase, heading, distance = leg
        if self._leg_index != avoidance.leg_index:
            self._leg_index = avoidance.leg_index
            self._leg_start_position = current_position

        angle_error = math.atan2(
            math.sin(heading - current_orientation),
            math.cos(heading - current_orientation),
        )
        command = Twist()
        finished = False

        if phase.startswith("TURN"):
            if abs(angle_error) <= self.LEG_ANGLE_TOLERANCE:
                finished = True
            else:
                command.angular.z = self._clamp(
                    self.TURN_GAIN * angle_error,
                    -self.MAX_ANGULAR_SPEED,
                    self.MAX_ANGULAR_SPEED,
                )
        elif abs(angle_error) > self.TURN_IN_PLACE_THRESHOLD:
            command.angular.z = self._clamp(
                self.TURN_GAIN * angle_error,
                -self.MAX_ANGULAR_SPEED,
                self.MAX_ANGULAR_SPEED,
            )
        else:
            leg_forward = (math.cos(heading), math.sin(heading))
            start = self._leg_start_position or current_position
            progress = (
                (current_position[0] - start[0]) * leg_forward[0]
                + (current_position[1] - start[1]) * leg_forward[1]
            )
            remaining = distance - progress
            if remaining <= self.LEG_DISTANCE_TOLERANCE:
                finished = True
            else:
                command.linear.x = min(
                    self.MAX_LINEAR_SPEED,
                    max(0.1, remaining * 0.8),
                )
                command.angular.z = self._clamp(
                    self.TURN_GAIN * angle_error,
                    -self.MAX_ANGULAR_SPEED,
                    self.MAX_ANGULAR_SPEED,
                )

        if finished:
            avoidance.finish_leg()
            self.navigation_state = avoidance.state
            self.publish_stop()
            return

        print(
            "\n[debug] Maneuver leg\n"
            f"\tphase: {phase}\n"
            f"\theading: {heading:.3f}\n"
            f"\tdistance: {distance:.3f}\n"
            f"\tangle_error: {angle_error:.3f}\n"
            f"\tlinear_x: {command.linear.x:.3f}\n"
            f"\tangular_z: {command.angular.z:.3f}"
        )
        self.command_publisher.publish(command)

    def has_reached_goal(self, current_position: tuple[float, float]) -> bool:
        """Check whether the robot is physically within goal tolerance."""
        if self.goal_position is None:
            return False

        return math.dist(current_position, self.goal_position) <= self.GOAL_TOLERANCE

    def navigate_to_target(
        self,
        current_position: tuple[float, float],
        current_orientation: float,
        target: tuple[float, float],
    ) -> None:
        """Turn toward the goal, then drive toward it."""
        dx = target[0] - current_position[0]
        dy = target[1] - current_position[1]
        distance = math.hypot(dx, dy)
        target_tolerance = self.GOAL_TOLERANCE
        if distance <= target_tolerance:
            print(
                "\n[debug] Target reached within tolerance\n"
                f"\tdistance: {distance:.3f}\n"
                f"\ttolerance: {target_tolerance:.3f}"
            )
            self.publish_stop()
            return

        desired_heading = math.atan2(dy, dx)
        heading_error = math.atan2(
            math.sin(desired_heading - current_orientation),
            math.cos(desired_heading - current_orientation),
        )
        command = Twist()

        if abs(heading_error) > self.TURN_IN_PLACE_THRESHOLD:
            command.angular.z = self._clamp(
                self.TURN_GAIN * heading_error,
                -self.MAX_ANGULAR_SPEED,
                self.MAX_ANGULAR_SPEED,
            )
        else:
            command.linear.x = min(
                self.MAX_LINEAR_SPEED,
                max(self.MIN_LINEAR_SPEED, distance * 0.4),
            )
            command.angular.z = self._clamp(
                self.TURN_GAIN * heading_error,
                -self.MAX_ANGULAR_SPEED,
                self.MAX_ANGULAR_SPEED,
            )

        print(
            "\n[debug] Command\n"
            f"\ttarget: {target}\n"
            f"\tdistance: {distance:.3f}\n"
            f"\theading_error: {heading_error:.3f}\n"
            f"\tlinear_x: {command.linear.x:.3f}\n"
            f"\tangular_z: {command.angular.z:.3f}"
        )
        self.command_publisher.publish(command)

    def publish_stop(self) -> None:
        """Publish a zero-velocity command."""
        self.command_publisher.publish(Twist())

    def _play_goal_sound(self) -> None:
        """Play the victory melody when the destination is reached."""
        if self.audio_publisher is None or AudioNote is None or Duration is None:
            print("Goal reached! (Robot audio not available)")
            return

        try:
            if self.victory_melody == "ff":
                # Final Fantasy victory fanfare - first 10 notes (ascending scale then descend)
                # G4, A4, B4, C5, D5, E5, F#5, G5, F#5, E5
                notes = [
                    AudioNote(frequency=392, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # G4
                    AudioNote(frequency=440, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # A4
                    AudioNote(frequency=494, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # B4
                    AudioNote(frequency=523, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # C5
                    AudioNote(frequency=587, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # D5
                    AudioNote(frequency=659, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # E5
                    AudioNote(frequency=740, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # F#5
                    AudioNote(frequency=784, max_runtime=Duration(sec=0, nanosec=300_000_000)),  # G5 (longer)
                    AudioNote(frequency=740, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # F#5
                    AudioNote(frequency=659, max_runtime=Duration(sec=0, nanosec=300_000_000)),  # E5 (longer)
                ]
                print("Goal reached! Playing Final Fantasy victory fanfare on robot.")
            else:
                # Custom melody: C, C, C, C, Ab, Bb, C, Bb, C
                # 4th C, Ab, and Bb are quarter notes; last 3 are dotted eighth, eighth, quarter
                notes = [
                    AudioNote(frequency=523, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # C (eighth)
                    AudioNote(frequency=523, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # C (eighth)
                    AudioNote(frequency=523, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # C (eighth)
                    AudioNote(frequency=523, max_runtime=Duration(sec=0, nanosec=300_000_000)),  # C (quarter)
                    AudioNote(frequency=415, max_runtime=Duration(sec=0, nanosec=300_000_000)),  # Ab (quarter)
                    AudioNote(frequency=466, max_runtime=Duration(sec=0, nanosec=300_000_000)),  # Bb (quarter)
                    AudioNote(frequency=523, max_runtime=Duration(sec=0, nanosec=225_000_000)),  # C (dotted eighth)
                    AudioNote(frequency=466, max_runtime=Duration(sec=0, nanosec=150_000_000)),  # Bb (eighth)
                    AudioNote(frequency=523, max_runtime=Duration(sec=0, nanosec=300_000_000)),  # C (quarter)
                ]
                print("Goal reached! Playing custom victory melody on robot.")

            note_vector = AudioNoteVector(notes=notes)
            self.audio_publisher.publish(note_vector)
        except Exception as e:
            print(f"Goal reached! (Could not play robot sound: {e})")

    def shutdown_controller(self) -> None:
        """Stop the robot and destroy all controller-owned nodes."""
        if rclpy.ok():
            self.publish_stop()

        if self.control_timer is not None:
            self.control_timer.cancel()
            self.destroy_timer(self.control_timer)

        for node in (self.odometry, self):
            node.destroy_node()

    @staticmethod
    def _clamp(value: float, minimum: float, maximum: float) -> float:
        return max(minimum, min(maximum, value))
