#!/usr/bin/env python3
"""Simple ROS2 action client to test `cartesian_pose_control` and `joint_position_control`.

Usage:
  - Ensure your action server node (`panda_control.py`) is running.
  - Run this script: `python3 test_action_client.py`.

The script adapts to a few common Goal field names (e.g. `pose`, `target_pose`,
`positions`, `joint_positions`, `joint_state`). If your action definitions use
different field names, update the assignment section accordingly.
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from franka_action.action import PoseAction, JointPosAction, JointTrajAction
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from panda_control import fr3_control_server

class TestActionClient(Node):
    def __init__(self):
        super().__init__('test_action_client')
        self.cart_client = ActionClient(self, PoseAction, 'cartesian_pose_control')
        self.joint_client = ActionClient(self, JointPosAction, 'joint_position_control')
        self.traj_client = ActionClient(self, JointTrajAction, 'joint_trajectory_control')

    def pose_feedback_cb(self, feedback_msg):
        # feedback_msg may have different structure depending on your Feedback message
        self.get_logger().info(f'Pose feedback: {feedback_msg}')

    def joint_feedback_cb(self, feedback_msg):
        self.get_logger().info(f'Joint feedback: {feedback_msg}')

    def send_pose_goal(self):
        if not self.cart_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Cartesian action server not available')
            return

        goal_msg = PoseAction.Goal()

        # Build a simple Pose target
        p = Pose()
        p.position.x = 0.6
        p.position.y = 0.0
        p.position.z = 0.5
        p.orientation.x = 1.0
        p.orientation.y = 0.0
        p.orientation.z = 0.0
        p.orientation.w = 0.0

        # Try common Goal field names; adapt if your action uses different names
        try:
            if hasattr(goal_msg, 'pose'):
                goal_msg.pose = p
            elif hasattr(goal_msg, 'target_pose'):
                goal_msg.target_pose.pose = p
            else:
                # If the Goal *is* a Pose type
                if isinstance(goal_msg, Pose):
                    goal_msg = p
                else:
                    self.get_logger().warning('Could not set Pose on goal message (unknown field).')
        except Exception as e:
            self.get_logger().error(f'Failed to populate pose goal: {e}')
            return

        send_goal_future = self.cart_client.send_goal_async(goal_msg, feedback_callback=self.pose_feedback_cb)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Pose goal rejected')
            return

        # Use the returned GoalHandle to request the result (some rclpy versions
        # expose `get_result_async` on the GoalHandle instead of the ActionClient).
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result().result
        self.get_logger().info(f'Pose goal result: {result}')

    def send_joint_goal(self):
        if not self.joint_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Joint action server not available')
            return

        goal_msg = JointPosAction.Goal()

        # Example: 7-DOF positions (update length to match your robot)
        positions = [0.0, -0.5, 0.0, -2.0, 0.0, 1.0, 0.2]

        try:
            if hasattr(goal_msg, 'positions'):
                goal_msg.positions = positions
            elif hasattr(goal_msg, 'joint_positions'):
                goal_msg.joint_positions = positions
            elif hasattr(goal_msg, 'joint_state'):
                js = JointState()
                js.position = positions
                goal_msg.joint_state = js
            else:
                # If the Goal accepts a plain iterable
                try:
                    # attempt generic assignment
                    for name in dir(goal_msg):
                        attr = getattr(goal_msg, name)
                        # skip dunder and callables
                except Exception:
                    self.get_logger().warning('Could not set joint positions on goal message (unknown field).')
        except Exception as e:
            self.get_logger().error(f'Failed to populate joint goal: {e}')
            return

        send_goal_future = self.joint_client.send_goal_async(goal_msg, feedback_callback=self.joint_feedback_cb)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Joint goal rejected')
            return

        # Use the returned GoalHandle to request the result.
        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result().result
        self.get_logger().info(f'Joint goal result: {result}')

    def send_trajectory_goal(self):
        if not self.traj_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Joint trajectory action server not available')
            return

        goal_msg = JointTrajAction.Goal()

        # Build a simple trajectory with two points
        traj = JointTrajectory()
        traj.joint_names = [f'joint{i+1}' for i in range(7)]

        p1 = JointTrajectoryPoint()
        p1.positions = [0.0] * 7
        p1.velocities = [0.0] * 7
        p1.time_from_start.sec = 1

        p2 = JointTrajectoryPoint()
        p2.positions = [0.1, -0.2, 0.0, -0.5, 0.0, 0.5, 0.1]
        p2.velocities = [0.0] * 7
        p2.time_from_start.sec = 3

        traj.points = [p1, p2]

        # Try common Goal field names
        try:
            if hasattr(goal_msg, 'trajectory'):
                goal_msg.trajectory = traj
            elif hasattr(goal_msg, 'joint_trajectory'):
                goal_msg.joint_trajectory = traj
            else:
                self.get_logger().warning('Could not set trajectory on goal message (unknown field).')
        except Exception as e:
            self.get_logger().error(f'Failed to populate trajectory goal: {e}')
            return

        send_goal_future = self.traj_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Trajectory goal rejected')
            return

        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result().result
        self.get_logger().info(f'Trajectory goal result: {result}')


def main(argv=None):
    rclpy.init(args=argv)
    node = TestActionClient()
    control_server = fr3_control_server()
    from threading import Thread
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor()
    executor.add_node(control_server)
    server_thread = Thread(target=executor.spin)
    server_thread.start()

    # control_server.robot.recover_from_errors()



    try:
        # node.get_logger().info('Sending pose goal...')
        # node.send_pose_goal()

        # node.get_logger().info('Sending joint goal...')
        # node.send_joint_goal()

        node.get_logger().info('Sending trajectory goal...')
        node.send_trajectory_goal()

    finally:
        executor.shutdown()
        node.destroy_node()
        control_server.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
