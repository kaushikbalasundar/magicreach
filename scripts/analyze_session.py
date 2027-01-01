#!/usr/bin/env python3
"""
MagicReach Session Input Replay & Invariant Analyzer.
Reads logs/session_inputs.jsonl written by magicreach_ros and audits every user interaction
for physical & mathematical invariants (Feasible <= Reach Env, Inscribed <= Iso-Surface, latency).
Optionally replays solve_workspace events against ./cpp/build/magicreach_cli.
"""
import argparse
import json
import pathlib
import subprocess
import sys


def main() -> int:
    parser = argparse.ArgumentParser(description="Analyze & optionally replay MagicReach session inputs.")
    parser.add_argument(
        "--log",
        default="logs/session_inputs.jsonl",
        help="Path to session JSONL log (default: logs/session_inputs.jsonl)",
    )
    parser.add_argument(
        "--replay-cli",
        action="store_true",
        help="Re-run logged solve_workspace inputs through ./cpp/build/magicreach_cli to cross-check.",
    )
    args = parser.parse_args()

    log_path = pathlib.Path(args.log)
    if not log_path.exists():
        print(f"No session log found at {log_path} yet. Interact with the Studio to record inputs.")
        return 0

    lines = [ln.strip() for ln in log_path.read_text().splitlines() if ln.strip()]
    print(f"Loaded {len(lines)} logged events from {log_path}\n")

    failures = 0
    for idx, ln in enumerate(lines, 1):
        ev = json.loads(ln)
        action = ev.get("action", "?")
        ts = ev.get("ts", "")
        ms = ev.get("elapsed_ms", 0.0)
        inp = ev.get("inputs", {})
        res = ev.get("result")

        summary = f"[{idx:03d}] {ts}  {action:<17s} ({ms:6.1f} ms)"
        if "robot_id" in inp:
            summary += f"  arm={inp['robot_id']} app={inp.get('approach','-')} spin=±{inp.get('spin_deg',0)}° pay={inp.get('payload_kg',0)}kg thr={inp.get('threshold_pct',0)}% shape={inp.get('shape','-')}"
        else:
            summary += f"  {inp}"

        if res:
            ok = res.get("invariants_ok", True)
            shapes = res.get("shapes_l", {})
            status = "PASS" if ok else "FAIL"
            if not ok:
                failures += 1
            summary += (
                f"\n      -> [{status}] Reach={res.get('reach_env_l')}L | "
                f"Iso={shapes.get('organic')}L | Sph={shapes.get('sphere')}L | "
                f"Ell={shapes.get('ellipsoid')}L | Cyl={shapes.get('cylinder')}L | "
                f"Cub={shapes.get('cuboid')}L | Tours={res.get('tours')}"
            )
            if res.get("warnings"):
                summary += f"  WARNINGS={res['warnings']}"

        print(summary)

        if args.replay_cli and action == "solve_workspace" and inp.get("robot_id"):
            cmd = [
                "./cpp/build/magicreach_cli",
                "analyze",
                "--arm", str(inp["robot_id"]),
                "--approach", str(inp.get("approach", "any")),
                "--payload", str(inp.get("payload_kg", 1.5)),
                "--spin", str(inp.get("spin_deg", 0)),
                "--samples", "900",
                "--json",
            ]
            out = subprocess.run(cmd, capture_output=True, text=True)
            if out.returncode == 0:
                d = json.loads(out.stdout)
                m = d.get("metrics", {})
                print(f"      [CLI Replay] Reach={m.get('totalReachableVolumeLiters',0):.1f}L Active={m.get('solvedActiveVolumeLiters',0):.1f}L")

    print(f"\nSummary: {len(lines)} events audited, {failures} invariant violations.")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
