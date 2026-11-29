import math
from dataclasses import dataclass

import rclpy

from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from geometry_msgs.msg import Twist


@dataclass(frozen=True)
class TrajectoryStep:
    name: str
    linear_velocity: float
    angular_velocity: float
    duration: float


class TrajectoryRunnerNode(Node):

    def __init__(self):
        super().__init__('trajectory_runner_node')

        self.declare_parameter('publish_rate', 20.0)

        self.declare_parameter('repeat', False)

        self.publish_rate = (
            self.get_parameter('publish_rate').value
        )

        self.repeat = (
            self.get_parameter('repeat').value
        )

        if (
            not math.isfinite(self.publish_rate)
            or self.publish_rate <= 0.0
        ):
            raise ValueError(
                'publish_rate must be finite and positive'
            )

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.steps = self.create_trajectory()

        self.current_step_index = 0

        self.step_start_time = None

        self.last_timestamp = None

        self.completed = False

        self.timer = self.create_timer(
            1.0 / self.publish_rate,
            self.timer_callback
        )

        self.get_logger().info(
            f'Trajectory loaded: {len(self.steps)} steps'
        )

        total_duration = sum(
            step.duration for step in self.steps
        )

        self.get_logger().info(
            f'Total duration: {total_duration:.2f} s'
        )

    def create_trajectory(self):

        return [
            TrajectoryStep(
                'Initial rest', 0.0, 0.0, 5.0
            ),

            TrajectoryStep(
                'Forward', 0.2, 0.0, 10.0
            ),

            TrajectoryStep(
                'Stop', 0.0, 0.0, 3.0
            ),

            TrajectoryStep(
                'Rotate left', 0.0, 0.5, 6.0
            ),

            TrajectoryStep(
                'Stop', 0.0, 0.0, 3.0
            ),

            TrajectoryStep(
                'Curve left', 0.2, 0.5, 6.0
            ),

            TrajectoryStep(
                'Stop', 0.0, 0.0, 3.0
            ),

            TrajectoryStep(
                'Rotate right', 0.0, -0.5, 6.0
            ),

            TrajectoryStep(
                'Stop', 0.0, 0.0, 3.0
            ),

            TrajectoryStep(
                'Curve right', 0.2, -0.5, 6.0
            ),

            TrajectoryStep(
                'Backward', -0.2, 0.0, 5.0
            ),

            TrajectoryStep(
                'Final rest', 0.0, 0.0, 5.0
            )
        ]

    def publish_velocity(
        self,
        linear_velocity,
        angular_velocity
    ):

        message = Twist()

        message.linear.x = float(linear_velocity)

        message.angular.z = float(angular_velocity)

        self.publisher.publish(message)

    def stop_robot(self):

        self.publish_velocity(0.0, 0.0)

    def log_current_step(self):

        step = self.steps[self.current_step_index]

        self.get_logger().info(
            f'Step {self.current_step_index + 1}'
            f'/{len(self.steps)}'
            f' | {step.name}'
            f' | Linear: {step.linear_velocity:.3f} m/s'
            f' | Angular: {step.angular_velocity:.3f} rad/s'
            f' | Duration: {step.duration:.2f} s'
        )

    def advance_step(self, now):

        self.current_step_index += 1

        if self.current_step_index >= len(self.steps):

            self.stop_robot()

            if not self.repeat:

                self.completed = True

                self.get_logger().info(
                    'Trajectory completed successfully'
                )

                return

            self.current_step_index = 0

            self.get_logger().info(
                'Restarting trajectory'
            )

        self.step_start_time = now

        self.log_current_step()

    def timer_callback(self):

        if self.completed:
            return

        now = self.get_clock().now()

        # Wait for the simulation clock.
        if now.nanoseconds == 0:
            return

        # Abort if simulation time moves backwards.
        if (
            self.last_timestamp is not None
            and now < self.last_timestamp
        ):
            self.stop_robot()

            self.completed = True

            self.get_logger().error(
                'Clock reset detected. Trajectory aborted.'
            )

            return

        self.last_timestamp = now

        # Wait until a subscriber is available.
        if self.step_start_time is None:

            if self.publisher.get_subscription_count() == 0:
                return

            self.step_start_time = now

            self.log_current_step()

        step = self.steps[self.current_step_index]

        elapsed = (
            now - self.step_start_time
        ).nanoseconds / 1e9

        if elapsed >= step.duration:

            self.advance_step(now)

            if self.completed:
                return

            step = self.steps[self.current_step_index]

        self.publish_velocity(
            step.linear_velocity,
            step.angular_velocity
        )


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = TrajectoryRunnerNode()

        while rclpy.ok() and not node.completed:

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:

        if node is not None:

            if rclpy.ok():
                node.stop_robot()

            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()