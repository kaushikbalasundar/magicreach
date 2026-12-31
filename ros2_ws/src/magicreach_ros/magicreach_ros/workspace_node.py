"""ROS 2 Workspace Analysis & Live IK Node for MagicReach.

Publishes:
  - /magicreach/brief (std_msgs/String): 30-Second Decision Brief
  - /magicreach/analysis_json (std_msgs/String): Full metrics + envisioned configs JSON
  - /magicreach/ik_result (std_msgs/String): Latest live IK pose check result JSON
  - /magicreach/workspace_markers (visualization_msgs/MarkerArray): Target zone, obstacles,
    approach arrow, and color-coded workspace status markers for RViz2
  - /joint_states (sensor_msgs/JointState): Active joint pose for robot_state_publisher

Subscribes:
  - /magicreach/target_pose (geometry_msgs/PoseStamped): Solve live IK & move arm in RViz2
  - /magicreach/task_json (std_msgs/String): Dynamically update task constraints & re-analyze

Services:
  - /magicreach/reanalyze (std_srvs/Trigger): Trigger fresh analysis + returns 30s brief
"""

from __future__ import annotations

import json
import sys
from typing import Any, Optional

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from magicreach_ros import engine_bridge


class MagicReachWorkspaceNode(Node):
    def __init__(self) -> None:
        super().__init__("magicreach_workspace_node")

        # Declare ROS 2 parameters
        self.declare_parameter("arm_id", "ur5e")
        self.declare_parameter("urdf_path", "")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("target_center", [0.46, 0.0, 0.22])
        self.declare_parameter("target_size", [0.42, 0.34, 0.16])
        self.declare_parameter("approach_mode", "top-down")
        self.declare_parameter("max_tilt_deg", 35.0)
        self.declare_parameter("payload_kg", 1.2)
        self.declare_parameter("samples", 1200)
        self.declare_parameter("auto_optimize", True)
        self.declare_parameter("once", False)

        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.brief_pub = self.create_publisher(String, "/magicreach/brief", latched_qos)
        self.analysis_pub = self.create_publisher(String, "/magicreach/analysis_json", latched_qos)
        self.ik_pub = self.create_publisher(String, "/magicreach/ik_result", 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, "/magicreach/workspace_markers", latched_qos
        )
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)

        self.target_sub = self.create_subscription(
            PoseStamped, "/magicreach/target_pose", self._on_target_pose, 10
        )
        self.task_sub = self.create_subscription(
            String, "/magicreach/task_json", self._on_task_json, 10
        )
        self.reanalyze_srv = self.create_service(
            Trigger, "/magicreach/reanalyze", self._on_reanalyze
        )

        self._custom_task_json: Optional[str] = None
        self._joint_names: list[str] = []
        self._joint_positions: list[float] = []
        self._latest_brief: str = ""

        # Run initial workspace analysis immediately
        self.run_analysis()

        if not self.get_parameter("once").value:
            # Publish joint states at 10 Hz for robot_state_publisher / RViz2
            self.create_timer(0.1, self._publish_joint_states)

    def _get_params(self) -> dict[str, Any]:
        return {
            "arm_id": str(self.get_parameter("arm_id").value),
            "urdf_path": str(self.get_parameter("urdf_path").value),
            "frame_id": str(self.get_parameter("frame_id").value),
            "center": list(self.get_parameter("target_center").value),
            "size": list(self.get_parameter("target_size").value),
            "approach": str(self.get_parameter("approach_mode").value),
            "max_tilt_deg": float(self.get_parameter("max_tilt_deg").value),
            "payload_kg": float(self.get_parameter("payload_kg").value),
            "samples": int(self.get_parameter("samples").value),
            "auto_optimize": bool(self.get_parameter("auto_optimize").value),
        }

    def run_analysis(self) -> dict[str, Any]:
        p = self._get_params()
        self.get_logger().info(
            f"Analyzing MagicReach workspace for arm={p['arm_id']} "
            f"(approach={p['approach']}, payload={p['payload_kg']} kg)..."
        )

        analysis = engine_bridge.analyze_workspace(
            arm_id=p["arm_id"],
            urdf_path=p["urdf_path"],
            center=p["center"],
            size=p["size"],
            approach=p["approach"],
            max_tilt_deg=p["max_tilt_deg"],
            payload_kg=p["payload_kg"],
            samples=p["samples"],
            task_json=self._custom_task_json,
        )

        opt = None
        if p["auto_optimize"]:
            opt = engine_bridge.optimize_config(
                arm_id=p["arm_id"],
                urdf_path=p["urdf_path"],
                center=p["center"],
                size=p["size"],
                approach=p["approach"],
                max_tilt_deg=p["max_tilt_deg"],
                payload_kg=p["payload_kg"],
                task_json=self._custom_task_json,
            )

        summary = (opt or analysis).get("summary30s", {})
        brief_text = summary.get("plainTextBrief", "")
        self._latest_brief = brief_text

        # Populate joint names + solve initial pose at target centroid for RViz2
        joint_util = analysis.get("metrics", {}).get("jointUtilization", [])
        self._joint_names = [j["name"] for j in joint_util]
        center_pt = analysis.get("task", {}).get("targetZone", {}).get("center", p["center"])
        try:
            ik = engine_bridge.check_pose(
                center_pt,
                arm_id=p["arm_id"],
                urdf_path=p["urdf_path"],
                approach=p["approach"],
                max_tilt_deg=p["max_tilt_deg"],
                payload_kg=p["payload_kg"],
            )
            self._joint_positions = [float(v) for v in ik.get("jointAnglesRad", [])]
        except Exception:
            self._joint_positions = [0.0] * len(self._joint_names)

        # Publish brief, full JSON, and RViz2 markers
        self.brief_pub.publish(String(data=brief_text))
        payload = {"analysis": analysis, "optimization": opt}
        self.analysis_pub.publish(String(data=json.dumps(payload)))
        self._publish_markers(analysis, p["frame_id"])
        self._publish_joint_states()

        self.get_logger().info("\n" + brief_text)
        return payload

    def _publish_joint_states(self) -> None:
        if not self._joint_names:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self._joint_names
        msg.position = self._joint_positions[: len(self._joint_names)]
        self.joint_pub.publish(msg)

    def _publish_markers(self, analysis: dict[str, Any], frame_id: str) -> None:
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        task = analysis.get("task", {})
        tz = task.get("targetZone", {})
        center = tz.get("center", [0.45, 0.0, 0.22])
        size = tz.get("size", [0.4, 0.3, 0.16])
        verdict = analysis.get("metrics", {}).get("verdict", "viable")

        # 1. Target Zone Volume Marker
        tz_marker = Marker()
        tz_marker.header.frame_id = frame_id
        tz_marker.header.stamp = now
        tz_marker.ns = "magicreach_target"
        tz_marker.id = 0
        tz_marker.type = Marker.CUBE
        tz_marker.action = Marker.ADD
        tz_marker.pose.position.x = float(center[0])
        tz_marker.pose.position.y = float(center[1])
        tz_marker.pose.position.z = float(center[2])
        tz_marker.pose.orientation.w = 1.0
        tz_marker.scale.x = float(size[0])
        tz_marker.scale.y = float(size[1])
        tz_marker.scale.z = max(0.015, float(size[2]))
        if verdict == "optimal":
            tz_marker.color = ColorRGBA(r=0.06, g=0.73, b=0.51, a=0.28)
        elif verdict == "viable":
            tz_marker.color = ColorRGBA(r=0.22, g=0.74, b=0.97, a=0.28)
        else:
            tz_marker.color = ColorRGBA(r=0.96, g=0.62, b=0.04, a=0.28)
        arr.markers.append(tz_marker)

        # 2. Desired Approach Direction Arrow
        approach = task.get("approach", {})
        axis = approach.get("axis", [0.0, 0.0, -1.0])
        if approach.get("mode", "any") != "any":
            arrow = Marker()
            arrow.header.frame_id = frame_id
            arrow.header.stamp = now
            arrow.ns = "magicreach_approach"
            arrow.id = 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            start = Point(
                x=float(center[0] - axis[0] * 0.22),
                y=float(center[1] - axis[1] * 0.22),
                z=float(center[2] - axis[2] * 0.22),
            )
            end = Point(
                x=float(center[0] - axis[0] * 0.04),
                y=float(center[1] - axis[1] * 0.04),
                z=float(center[2] - axis[2] * 0.04),
            )
            arrow.points = [start, end]
            arrow.scale.x = 0.018
            arrow.scale.y = 0.036
            arrow.scale.z = 0.045
            arrow.color = ColorRGBA(r=0.98, g=0.75, b=0.14, a=0.95)
            arr.markers.append(arrow)

        # 3. Scene Obstacles
        for idx, obs in enumerate(task.get("obstacles", [])):
            om = Marker()
            om.header.frame_id = frame_id
            om.header.stamp = now
            om.ns = "magicreach_obstacles"
            om.id = 10 + idx
            om.type = Marker.CUBE
            om.action = Marker.ADD
            oc = obs.get("center", [0.0, 0.0, 0.0])
            osize = obs.get("size", [0.2, 0.2, 0.1])
            om.pose.position.x = float(oc[0])
            om.pose.position.y = float(oc[1])
            om.pose.position.z = float(oc[2])
            om.pose.orientation.w = 1.0
            om.scale.x = float(osize[0])
            om.scale.y = float(osize[1])
            om.scale.z = float(osize[2])
            if obs.get("kind") == "table":
                om.color = ColorRGBA(r=0.2, g=0.25, b=0.35, a=0.75)
            else:
                om.color = ColorRGBA(r=0.94, g=0.27, b=0.27, a=0.35)
            arr.markers.append(om)

        # 4. Floating 30-Second Brief Headline Text in RViz2
        txt = Marker()
        txt.header.frame_id = frame_id
        txt.header.stamp = now
        txt.ns = "magicreach_brief_text"
        txt.id = 99
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = float(center[0])
        txt.pose.position.y = float(center[1])
        txt.pose.position.z = float(center[2]) + float(size[2]) * 0.5 + 0.18
        txt.scale.z = 0.045
        txt.color = ColorRGBA(r=0.95, g=0.98, b=1.0, a=0.95)
        txt.text = self._latest_brief.splitlines()[0] if self._latest_brief else verdict.upper()
        arr.markers.append(txt)

        self.marker_pub.publish(arr)

    def _on_target_pose(self, msg: PoseStamped) -> None:
        p = self._get_params()
        target = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
        try:
            sol = engine_bridge.check_pose(
                target,
                arm_id=p["arm_id"],
                urdf_path=p["urdf_path"],
                approach=p["approach"],
                max_tilt_deg=p["max_tilt_deg"],
                payload_kg=p["payload_kg"],
            )
            self._joint_positions = [float(v) for v in sol.get("jointAnglesRad", [])]
            self._publish_joint_states()
            self.ik_pub.publish(String(data=json.dumps(sol)))
        except Exception as exc:
            self.get_logger().error(f"Live IK failed for {target}: {exc}")

    def _on_task_json(self, msg: String) -> None:
        self._custom_task_json = msg.data
        self.run_analysis()

    def _on_reanalyze(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        try:
            self.run_analysis()
            res.success = True
            res.message = self._latest_brief
        except Exception as exc:
            res.success = False
            res.message = str(exc)
        return res


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = MagicReachWorkspaceNode()
    try:
        if node.get_parameter("once").value:
            rclpy.spin_once(node, timeout_sec=0.1)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
