"""Python bridge to the shared MagicReach TypeScript kinematics engine.

Ensures 100% mathematical & URDF parity between the 3D Web Studio, headless CLI,
and native ROS 2 nodes without duplicating kinematic solvers.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence


def find_magicreach_root() -> Path:
    """Locate the MagicReach repository root containing bin/magicreach.ts."""
    env_root = os.environ.get("MAGICREACH_ROOT")
    if env_root:
        p = Path(env_root).resolve()
        if (p / "bin" / "magicreach.ts").exists():
            return p

    # Walk upward from current file or cwd
    candidates = [Path(__file__).resolve(), Path.cwd().resolve()]
    for start in candidates:
        for parent in [start, *start.parents]:
            if (parent / "bin" / "magicreach.ts").exists():
                return parent

    raise FileNotFoundError(
        "Could not locate MagicReach root (bin/magicreach.ts). "
        "Set MAGICREACH_ROOT or run inside `pixi shell`."
    )


def _run_cli(args: Sequence[str], *, parse_json: bool = True) -> Any:
    root = find_magicreach_root()
    tsx_bin = root / "node_modules" / ".bin" / "tsx"
    if tsx_bin.exists():
        cmd = [str(tsx_bin), str(root / "bin" / "magicreach.ts"), *args]
    else:
        npx = shutil.which("npx") or "npx"
        cmd = [npx, "--no-install", "tsx", str(root / "bin" / "magicreach.ts"), *args]

    proc = subprocess.run(
        cmd,
        cwd=str(root),
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        err_msg = proc.stderr.strip() or proc.stdout.strip() or f"exit code {proc.returncode}"
        raise RuntimeError(f"MagicReach engine failed ({' '.join(args)}): {err_msg}")

    out = proc.stdout.strip()
    return json.loads(out) if parse_json else out


def list_arms() -> dict[str, Any]:
    """Return metadata for all 12 built-in industrial, medical, and hobbyist arms."""
    return _run_cli(["list-arms"])


def export_urdf(arm_id: str) -> str:
    """Return valid ROS 2 URDF XML for a built-in MagicReach arm."""
    return _run_cli(["export-urdf", "--arm", arm_id], parse_json=False)


def validate_urdf(urdf_path: str) -> dict[str, Any]:
    """Validate a custom .urdf or .zip bundle and return DOF/limits/chain info."""
    return _run_cli(["validate-urdf", "--urdf", urdf_path])


def analyze_workspace(
    *,
    arm_id: str = "ur5e",
    urdf_path: str = "",
    center: Optional[Sequence[float]] = None,
    size: Optional[Sequence[float]] = None,
    approach: str = "top-down",
    max_tilt_deg: float = 35.0,
    payload_kg: float = 1.2,
    samples: int = 1200,
    task_json: Optional[str] = None,
) -> dict[str, Any]:
    """Run workspace & reachability analysis and return full metrics + summary30s."""
    args: list[str] = ["analyze", "--samples", str(samples)]
    if urdf_path:
        args += ["--urdf", urdf_path]
    else:
        args += ["--arm", arm_id]

    tmp_path: Optional[str] = None
    try:
        if task_json:
            with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as tf:
                tf.write(task_json)
                tmp_path = tf.name
            args += ["--task", tmp_path]
        else:
            if center and len(center) == 3:
                args += ["--center", ",".join(str(v) for v in center)]
            if size and len(size) == 3:
                args += ["--size", ",".join(str(v) for v in size)]
            args += [
                "--approach",
                approach,
                "--max-tilt",
                str(max_tilt_deg),
                "--payload",
                str(payload_kg),
            ]
        return _run_cli(args)
    finally:
        if tmp_path and os.path.exists(tmp_path):
            os.unlink(tmp_path)


def optimize_config(
    *,
    arm_id: str = "ur5e",
    urdf_path: str = "",
    center: Optional[Sequence[float]] = None,
    size: Optional[Sequence[float]] = None,
    approach: str = "top-down",
    max_tilt_deg: float = 35.0,
    payload_kg: float = 1.2,
    task_json: Optional[str] = None,
) -> dict[str, Any]:
    """Envision optimal mountings, TCP brackets, and alternative arms."""
    args: list[str] = ["optimize-config"]
    if urdf_path:
        args += ["--urdf", urdf_path]
    else:
        args += ["--arm", arm_id]

    tmp_path: Optional[str] = None
    try:
        if task_json:
            with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as tf:
                tf.write(task_json)
                tmp_path = tf.name
            args += ["--task", tmp_path]
        else:
            if center and len(center) == 3:
                args += ["--center", ",".join(str(v) for v in center)]
            if size and len(size) == 3:
                args += ["--size", ",".join(str(v) for v in size)]
            args += [
                "--approach",
                approach,
                "--max-tilt",
                str(max_tilt_deg),
                "--payload",
                str(payload_kg),
            ]
        return _run_cli(args)
    finally:
        if tmp_path and os.path.exists(tmp_path):
            os.unlink(tmp_path)


def check_pose(
    target: Sequence[float],
    *,
    arm_id: str = "ur5e",
    urdf_path: str = "",
    approach: str = "top-down",
    max_tilt_deg: float = 35.0,
    payload_kg: float = 1.2,
) -> dict[str, Any]:
    """Solve live IK, manipulability, torque, and collision for a 3D target point."""
    args: list[str] = [
        "check-pose",
        "--target",
        ",".join(str(v) for v in target),
        "--approach",
        approach,
        "--max-tilt",
        str(max_tilt_deg),
        "--payload",
        str(payload_kg),
    ]
    if urdf_path:
        args += ["--urdf", urdf_path]
    else:
        args += ["--arm", arm_id]
    return _run_cli(args)
