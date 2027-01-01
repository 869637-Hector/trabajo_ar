#!/usr/bin/env python3
import csv
import math
import rclpy
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Path, Odometry
from action_msgs.msg import GoalStatus, GoalStatusArray

class CTE_Error(ValueError):
    pass

msg_type = {
    "/odom": Odometry,
    "/amcl_pose": PoseWithCovarianceStamped
}

ERROR_STATUS = (
    GoalStatus.STATUS_ABORTED,
    GoalStatus.STATUS_CANCELED
)

def transform_point(tf, x, y, z):
    # Rotate (x, y, z) with the quaternion of the transform and add its translation
    q, t = tf.transform.rotation, tf.transform.translation
    # v' = v + 2w(q x v) + 2 q x (q x v)
    cx, cy, cz = q.y * z - q.z * y, q.z * x - q.x * z, q.x * y - q.y * x
    ccx, ccy = q.y * cz - q.z * cy, q.z * cx - q.x * cz
    return (x + 2 * (q.w * cx + ccx) + t.x,
            y + 2 * (q.w * cy + ccy) + t.y)


class CTE_Node(Node):

    def __init__(self):
        super().__init__('cte_node')

        # Parameters: ros2 run ... --ros-args -p output_file:=cte.csv -p pose_topic:=/amcl_pose
        output_file = self.declare_parameter("output_file", "").value
        pose_topic = self.declare_parameter("pose_topic", "/odom").value

        if pose_topic not in ["/odom", "/amcl_pose"]:
            raise CTE_Error(f"Invalid topic to compute CTE. Received {pose_topic}, expected \"/odom\" or \"/amcl_pose\"")

        self.pose_topic = pose_topic


        if not output_file:
            print("Output file not specified, results will not be saved.")
        self.output_file = output_file

        self.plan = None       # Original plan of the run (first plan received)
        self.plan_points = []  # (x, y) of the original plan
        self.plan_s = []       # Accumulated length along the plan at each point
        self.goal_id = None
        self.result = []
        self.done = Future()

        # TF to express the robot pose in the frame of the plan (map)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Subscribe to /plan to receive the plans
        self.plan_sub = self.create_subscription(
            Path,
            "/plan",
            self.new_plan_cb,
            1
        )
        print("Subscribed to /plan topic.")

        # Subscribe to know the status of the navigation
        self.goal_status_sub = self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self.status_cb,
            10
        )
        print("Subscribed to /navigate_to_pose/_action/status topic.")

        # Subscribe to get our position estimation
        self.pose_sub = self.create_subscription(
            msg_type[self.pose_topic],
            self.pose_topic,
            self.pose_cb,
            1
        )
        print(f"Subscribed to {self.pose_topic} topic.")
        print(f"Node ready: waiting for a new goal.")

    def compute_cross_track_error(self, px: float, py: float):
        # Minimum distance from the robot position to the segments of the original plan.
        # Also returns s: the length along the plan of the projected point (progress along the plan)
        points, cum = self.plan_points, self.plan_s

        if len(points) == 1:
            return math.hypot(px - points[0][0], py - points[0][1]), 0.0

        best, best_s = math.inf, 0.0
        for i, ((ax, ay), (bx, by)) in enumerate(zip(points, points[1:])):
            dx, dy = bx - ax, by - ay
            seg_len2 = dx * dx + dy * dy
            # Projection of the point onto the segment, clamped to [0, 1]
            t = 0.0 if seg_len2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg_len2))
            d = math.hypot(px - (ax + t * dx), py - (ay + t * dy))
            if d < best:
                best, best_s = d, cum[i] + t * (cum[i + 1] - cum[i])
        return best, best_s

    def pose_cb(self, msg):
        # Only compute while navigating towards our goal and with a plan
        if self.plan is None or not self.plan.poses or self.goal_id is None or self.done.done():
            return
        p = msg.pose.pose.position
        px, py = p.x, p.y

        # /odom is in the "odom" frame and the plan in "map": transform the position
        source, target = msg.header.frame_id, self.plan.header.frame_id
        if source != target:
            try:
                # Transform at the same instant as the pose, not the latest one
                tf = self.tf_buffer.lookup_transform(target, source, Time.from_msg(msg.header.stamp))
            except TransformException as e:
                self.get_logger().warn(f"Cannot transform {source} -> {target}: {e}", throttle_duration_sec=2.0)
                return
            px, py = transform_point(tf, p.x, p.y, p.z)

        cte, s = self.compute_cross_track_error(px, py)
        self.result.append((px, py, s, cte))

    def new_plan_cb(self, plan: Path):
        # Keep only the first plan of the run: the CTE is measured against the original plan,
        # ignoring the replans of Nav2. Launch one node per run, before sending the goal.
        if self.plan is not None or not plan.poses:
            return
        self.plan = plan
        self.plan_points = [(p.pose.position.x, p.pose.position.y) for p in plan.poses]
        self.plan_s = [0.0]
        for (ax, ay), (bx, by) in zip(self.plan_points, self.plan_points[1:]):
            self.plan_s.append(self.plan_s[-1] + math.hypot(bx - ax, by - ay))
        print(f"Original plan stored: {len(self.plan_points)} poses, {self.plan_s[-1]:.3f} m.")

    # Detects whether a navigation to a goal has been started
    def status_cb(self, msg: GoalStatusArray):
        if self.done.done():
            return
        for s in msg.status_list:
            gid = bytes(s.goal_info.goal_id.uuid)
            if self.goal_id is None:
                if s.status == GoalStatus.STATUS_EXECUTING:
                    self.goal_id = gid
            else:
                if self.goal_id != gid:
                    continue
                if s.status == GoalStatus.STATUS_SUCCEEDED:
                    self.done.set_result(True)
                elif s.status in ERROR_STATUS:
                    self.done.set_result(False)

    def save_results(self):
        if not self.result:
            print("No CTE values were computed.")
            return

        errors = [e for _, _, _, e in self.result]
        print(f"CTE samples: {len(errors)}  mean: {sum(errors) / len(errors):.4f} m  max: {max(errors):.4f} m")

        if self.output_file:
            with open(self.output_file, "w", newline="") as f:
                writer = csv.writer(f)  # comma separated by default
                writer.writerow(["kind", "x", "y", "s", "cte"])
                # Original plan (cte empty) followed by the robot trajectory
                writer.writerows(("plan", x, y, s, "") for (x, y), s in zip(self.plan_points, self.plan_s))
                writer.writerows(("robot", x, y, s, cte) for x, y, s, cte in self.result)
            print(f"Results saved in {self.output_file}")


def main():
    rclpy.init()
    node = CTE_Node()
    try:
        rclpy.spin_until_future_complete(node, node.done) # Callbacks are not executed without this
        print("Goal reached" if node.done.result() else "Navigation failed or was canceled")
    except KeyboardInterrupt:
        print("Interrupted")
    node.save_results()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
