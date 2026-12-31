"""Unit and real rclpy integration tests for magicreach_ros."""

from __future__ import annotations

import json
import sys
import time
import zipfile
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from magicreach_ros import engine_bridge, urdf_exporter
from magicreach_ros.workspace_node import MagicReachWorkspaceNode


def test_validate_urdf_on_temp_urdf_and_zip_bundle(tmp_path: Path) -> None:
    xml = engine_bridge.export_urdf("seeed-rebot-b601")
    urdf_file = tmp_path / "rebot_b601.urdf"
    urdf_file.write_text(xml, encoding="utf-8")

    res_urdf = engine_bridge.validate_urdf(str(urdf_file))
    assert res_urdf["valid"] is True
    assert res_urdf["dof"] == 6
    assert res_urdf["baseLink"] == "base_link"
    assert res_urdf["tipLink"] == "tool0"
    assert len(res_urdf["activeJoints"]) == 6

    zip_file = tmp_path / "rebot_bundle.zip"
    with zipfile.ZipFile(zip_file, "w") as zf:
        zf.writestr("rebot_pkg/urdf/rebot.urdf", xml)
        zf.writestr("rebot_pkg/meshes/base.stl", b"\x00\x01\x02\x03")

    res_zip = engine_bridge.validate_urdf(str(zip_file))
    assert res_zip["valid"] is True
    assert res_zip["dof"] == 6
    assert res_zip["tipLink"] == "tool0"

    # Malformed URDF raises RuntimeError
    bad_file = tmp_path / "broken.urdf"
    bad_file.write_text("<not_a_robot/>", encoding="utf-8")
    with pytest.raises(RuntimeError):
        engine_bridge.validate_urdf(str(bad_file))


def test_urdf_exporter_writes_valid_urdf_file(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    out_file = tmp_path / "exported" / "kuka_med7.urdf"
    monkeypatch.setattr(
        sys,
        "argv",
        ["urdf_exporter", "--arm", "kuka-lbr-med-7", "--out", str(out_file)],
    )
    urdf_exporter.main()

    assert out_file.exists()
    content = out_file.read_text(encoding="utf-8")
    assert '<robot name="kuka-lbr-med-7">' in content
    assert "lbr_A1" in content

    validated = engine_bridge.validate_urdf(str(out_file))
    assert validated["valid"] is True
    assert validated["dof"] == 7


def _spin_until(executor: SingleThreadedExecutor, predicate, timeout_sec: float = 8.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if predicate():
            return True
        executor.spin_once(timeout_sec=0.05)
    return predicate()


def test_workspace_node_rclpy_topics_service_and_live_ik() -> None:
    """Spin real MagicReachWorkspaceNode and verify publishers, Trigger service, and live IK."""
    ros_args = [
        "--ros-args",
        "-p",
        "arm_id:=ur5e",
        "-p",
        "samples:=250",
        "-p",
        "auto_optimize:=false",
        "-p",
        "once:=false",
    ]
    rclpy.init(args=ros_args)
    ws_node = None
    observer = None
    executor = SingleThreadedExecutor()

    try:
        ws_node = MagicReachWorkspaceNode()
        observer = Node("magicreach_test_observer")

        received: dict[str, list] = {
            "brief": [],
            "analysis": [],
            "markers": [],
            "joints": [],
            "ik": [],
        }

        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        observer.create_subscription(
            String, "/magicreach/brief", lambda m: received["brief"].append(m.data), latched_qos
        )
        observer.create_subscription(
            String,
            "/magicreach/analysis_json",
            lambda m: received["analysis"].append(m.data),
            latched_qos,
        )
        observer.create_subscription(
            MarkerArray,
            "/magicreach/workspace_markers",
            lambda m: received["markers"].append(m),
            latched_qos,
        )
        observer.create_subscription(
            JointState, "/joint_states", lambda m: received["joints"].append(m), 10
        )
        observer.create_subscription(
            String, "/magicreach/ik_result", lambda m: received["ik"].append(m.data), 10
        )

        target_pub = observer.create_publisher(PoseStamped, "/magicreach/target_pose", 10)
        reanalyze_client = observer.create_client(Trigger, "/magicreach/reanalyze")

        executor.add_node(ws_node)
        executor.add_node(observer)

        # 1. Verify initial latched publications and periodic /joint_states
        assert _spin_until(
            executor,
            lambda: (
                len(received["brief"]) >= 1
                and len(received["analysis"]) >= 1
                and len(received["markers"]) >= 1
                and len(received["joints"]) >= 1
            ),
            timeout_sec=6.0,
        ), f"Missing initial ROS 2 messages: { {k: len(v) for k, v in received.items()} }"

        # Validate /magicreach/brief
        brief = received["brief"][-1]
        assert any(tag in brief for tag in ("[GO]", "[CONDITIONAL]", "[NO-GO]"))
        assert "Checks:" in brief

        # Validate /magicreach/analysis_json
        analysis_payload = json.loads(received["analysis"][-1])
        assert analysis_payload["analysis"]["robotId"] == "ur5e"
        assert len(analysis_payload["analysis"]["summary30s"]["checks"]) == 4

        # Validate /magicreach/workspace_markers (valid MarkerArray with target, arrow, obstacle, text)
        marker_array: MarkerArray = received["markers"][-1]
        assert len(marker_array.markers) >= 3
        marker_types = {m.type for m in marker_array.markers}
        assert Marker.CUBE in marker_types
        assert Marker.ARROW in marker_types
        assert Marker.TEXT_VIEW_FACING in marker_types
        assert all(m.header.frame_id == "base_link" for m in marker_array.markers)

        # Validate /joint_states
        js: JointState = received["joints"][-1]
        assert len(js.name) == 6
        assert len(js.position) == 6

        # 2. Verify /magicreach/target_pose -> /magicreach/ik_result live IK callback
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = "base_link"
        pose_msg.pose.position.x = 0.45
        pose_msg.pose.position.y = 0.10
        pose_msg.pose.position.z = 0.25
        pose_msg.pose.orientation.w = 1.0
        target_pub.publish(pose_msg)

        assert _spin_until(executor, lambda: len(received["ik"]) >= 1, timeout_sec=8.0)
        ik_result = json.loads(received["ik"][-1])
        assert ik_result["robotId"] == "ur5e"
        assert ik_result["reachable"] is True
        assert len(ik_result["jointAnglesRad"]) == 6
        assert ik_result["yoshikawaManipulability"] > 0

        # 3. Verify /magicreach/reanalyze Trigger service
        assert reanalyze_client.wait_for_service(timeout_sec=3.0)
        future = reanalyze_client.call_async(Trigger.Request())
        assert _spin_until(executor, lambda: future.done(), timeout_sec=10.0)
        srv_resp = future.result()
        assert srv_resp is not None
        assert srv_resp.success is True
        assert "Checks:" in srv_resp.message

    finally:
        executor.shutdown()
        if observer is not None:
            observer.destroy_node()
        if ws_node is not None:
            ws_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
