"""Tests for the MagicReach ROS 2 engine bridge and URDF exporter."""

from magicreach_ros import engine_bridge


def test_list_arms_and_export_urdf():
    data = engine_bridge.list_arms()
    assert data["count"] == 12
    ids = {a["id"] for a in data["arms"]}
    assert "ur5e" in ids
    assert "kuka-lbr-med-7" in ids
    assert "seeed-rebot-b601" in ids
    assert "lerobot-so101" in ids

    urdf = engine_bridge.export_urdf("seeed-rebot-b601")
    assert "<robot name=\"seeed-rebot-b601\">" in urdf
    assert "joint1" in urdf
    assert "/meshes/seeed-rebot-b601/" in urdf


def test_analyze_and_optimize_return_30s_brief():
    res = engine_bridge.analyze_workspace(
        arm_id="seeed-rebot-b601",
        center=[0.35, 0.0, 0.14],
        size=[0.30, 0.24, 0.12],
        approach="top-down",
        payload_kg=0.8,
        samples=400,
    )
    assert res["robotId"] == "seeed-rebot-b601"
    assert res["summary30s"]["decision"] in {"GO", "CONDITIONAL", "NO-GO"}
    assert len(res["summary30s"]["checks"]) == 4

    opt = engine_bridge.optimize_config(
        arm_id="kuka-lbr-med-7",
        center=[0.46, 0.0, 0.24],
        size=[0.34, 0.30, 0.18],
        approach="top-down",
        payload_kg=3.0,
    )
    assert opt["bestOverall"] is not None
    assert "Action:" in opt["summary30s"]["plainTextBrief"]


def test_check_pose_live_ik():
    sol = engine_bridge.check_pose([0.45, 0.10, 0.25], arm_id="ur5e", payload_kg=1.5)
    assert sol["reachable"] is True
    assert len(sol["jointAnglesRad"]) == 6
    assert sol["yoshikawaManipulability"] > 0
