#!/usr/bin/env python3
"""
tsi_isaac_nav.goal_bridge_node
=============================

Owns the Nav2 NavigateToPose action on behalf of the web UI.

Why it exists
-------------
The web UI must be able to BOTH set a goal and reliably CANCEL it.
Publishing a PoseStamped to /goal_pose does NOT allow a clean cancel:
a /goal_pose goal is owned by bt_navigator INTERNALLY, and an outside
action client's cancel only affects goals THAT client sent. So a
/goal_pose-set goal could not be cancelled from outside at all -- the
web "STOP" only zeroed /cmd_vel briefly and the still-active goal
then resumed.

This node is the single owner of the goal:

  /web/goal  (PoseStamped)  --> [goal_bridge] --send_goal--> Nav2
  /web/cancel_goal (String) --> [goal_bridge] --cancel----> Nav2

It holds the goal handle, so cancel actually targets the live goal.
It also receives the action RESULT, so an unreachable / failed /
cancelled goal is reported on /web/nav_status instead of looping or
stopping silently.

Subscribes:
  /web/goal          geometry_msgs/PoseStamped  -- set a goal
  /web/cancel_goal   std_msgs/String            -- cancel current goal

Publishes:
  /web/nav_status    std_msgs/String  -- active / succeeded /
                                         failed / canceled

Action client:
  /navigate_to_pose  nav2_msgs/action/NavigateToPose
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

try:
    from nav2_msgs.action import NavigateToPose
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        'nav2_msgs not found. Install with: '
        'sudo apt install ros-$ROS_DISTRO-nav2-msgs'
    ) from exc

from action_msgs.msg import GoalStatus


class GoalBridgeNode(Node):

    def __init__(self):
        super().__init__('tsi_isaac_goal_bridge')

        self.declare_parameter('action_name',  'navigate_to_pose')
        self.declare_parameter('goal_topic',   'web/goal')
        self.declare_parameter('cancel_topic', 'web/cancel_goal')
        self.declare_parameter('status_topic', 'web/nav_status')

        action_name  = str(self.get_parameter('action_name').value)
        goal_topic   = str(self.get_parameter('goal_topic').value)
        cancel_topic = str(self.get_parameter('cancel_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)

        self._action = ActionClient(self, NavigateToPose, action_name)
        if not self._action.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn(
                f'Nav2 action server "{action_name}" not available yet. '
                f'Will retry when a goal is sent.'
            )

        # Handle of the goal currently in flight (None when idle).
        self._goal_handle = None
        # send_goal_async is asynchronous: there is a window between
        # sending a goal and _on_goal_response setting _goal_handle.
        # A cancel (STOP) arriving in that window would find
        # _goal_handle is None and do nothing -- the goal then
        # becomes active and is never cancelled. This flag records
        # "a cancel was requested"; _on_goal_response honours it the
        # moment the handle exists. _goal_pending marks that a goal
        # send is in flight.
        self._cancel_pending = False
        self._goal_pending = False

        self._status_pub = self.create_publisher(String, status_topic, 10)

        self.create_subscription(
            PoseStamped, goal_topic, self._on_goal, 10)
        self.create_subscription(
            String, cancel_topic, self._on_cancel_pulse, 10)

        self.get_logger().info(
            f'goal_bridge_node up. /{goal_topic} -> NavigateToPose; '
            f'/{cancel_topic} cancels; status on /{status_topic}.'
        )

    # ------------------------------------------------------------------ #
    # Goal setting                                                       #
    # ------------------------------------------------------------------ #

    def _on_goal(self, msg: PoseStamped) -> None:
        if not self._action.server_is_ready():
            if not self._action.wait_for_server(timeout_sec=0.5):
                self.get_logger().warn(
                    'Goal received but Nav2 action server not ready; '
                    'dropping.')
                self._publish_status('failed')
                return
        # If a goal is already in flight, cancel it first so we do not
        # leave an orphan goal running.
        if self._goal_handle is not None:
            self.get_logger().info('New goal supersedes the active one.')
            self._cancel_current()

        goal = NavigateToPose.Goal()
        goal.pose = msg
        self.get_logger().info(
            f'Sending Nav2 goal: x={msg.pose.position.x:.2f} '
            f'y={msg.pose.position.y:.2f} frame={msg.header.frame_id}'
        )
        # A fresh goal supersedes any stale cancel request.
        self._cancel_pending = False
        self._goal_pending = True
        send_future = self._action.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future) -> None:
        self._goal_pending = False
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().warn(f'send_goal failed: {exc}')
            self._cancel_pending = False
            self._publish_status('failed')
            return
        if not handle.accepted:
            self.get_logger().warn('Nav2 rejected the goal.')
            self._cancel_pending = False
            self._publish_status('failed')
            return
        self._goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._on_result)
        # If a cancel (STOP) arrived while the goal send was still in
        # flight, honour it NOW -- the handle finally exists. Without
        # this the goal would have slipped through the race and run
        # uncancelled.
        if self._cancel_pending:
            self._cancel_pending = False
            self.get_logger().info(
                'Cancel was requested before the goal handle existed; '
                'cancelling now.')
            self._cancel_current()
        else:
            self._publish_status('active')

    def _on_result(self, future) -> None:
        # The goal has reached a terminal state.
        self._goal_handle = None
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().warn(f'Result callback raised: {exc}')
            self._publish_status('failed')
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Navigation goal SUCCEEDED.')
            self._publish_status('succeeded')
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info('Navigation goal CANCELED.')
            self._publish_status('canceled')
        else:
            # ABORTED -- the BT exhausted its recovery retries and
            # gave up. The goal is genuinely unreachable.
            self.get_logger().warn(
                'Navigation goal FAILED (Nav2 gave up -- goal '
                'unreachable or recovery retries exhausted).')
            self._publish_status('failed')

    # ------------------------------------------------------------------ #
    # Cancel                                                             #
    # ------------------------------------------------------------------ #

    def _on_cancel_pulse(self, msg: String) -> None:
        if self._goal_handle is not None:
            # Normal case: goal is active, cancel it directly.
            self._cancel_current()
        elif self._goal_pending:
            # A goal send is in flight but the handle does not exist
            # yet. Record the cancel; _on_goal_response will honour
            # it as soon as the handle arrives. This closes the race
            # where STOP pressed right after a goal was set would
            # otherwise be lost and the goal run uncancelled.
            self._cancel_pending = True
            self.get_logger().info(
                'Cancel received while goal send still in flight; '
                'will cancel as soon as the goal is accepted.')
        else:
            self.get_logger().info('Cancel pulse: no active goal.')
            # Re-publish a terminal status so a web client waiting to
            # enable Resume is not left hanging when there was simply
            # nothing to cancel.
            self._publish_status('canceled')

    def _cancel_current(self) -> None:
        """Cancel the goal this node currently owns.

        Because goal_bridge SENT the goal, it owns the handle, so
        cancel_goal_async genuinely terminates the live navigation --
        unlike cancelling a /goal_pose goal from outside, which is a
        no-op. This is what makes the web STOP button actually stop.
        """
        handle = self._goal_handle
        if handle is None:
            return
        cancel_future = handle.cancel_goal_async()
        cancel_future.add_done_callback(self._on_cancel_done)

    def _on_cancel_done(self, future) -> None:
        try:
            resp = future.result()
        except Exception as exc:
            self.get_logger().warn(f'Cancel call raised: {exc}')
            return
        n = len(getattr(resp, 'goals_canceling', []) or [])
        if n > 0:
            self.get_logger().info('Goal cancellation accepted by Nav2.')
        else:
            self.get_logger().info(
                'Cancel requested but Nav2 reported nothing to cancel.')
        # The terminal status arrives via _on_result (CANCELED).

    def _publish_status(self, status: str) -> None:
        try:
            self._status_pub.publish(String(data=status))
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = GoalBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
