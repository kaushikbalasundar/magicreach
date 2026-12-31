"""Export any of the 12 MagicReach built-in robot arms as a ROS 2 URDF file."""

from __future__ import annotations

import argparse
from pathlib import Path

from magicreach_ros.engine_bridge import export_urdf


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Export a built-in MagicReach arm as a ROS 2 / MoveIt 2 URDF file."
    )
    parser.add_argument("--arm", default="ur5e", help="Built-in arm ID (e.g. ur5e, kuka-lbr-med-7, seeed-rebot-b601)")
    parser.add_argument("--out", default="", help="Optional output file path (prints to stdout if omitted)")
    args = parser.parse_args()

    xml = export_urdf(args.arm)
    if args.out:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(xml, encoding="utf-8")
        print(f"Wrote {args.arm} URDF to {out_path}")
    else:
        print(xml)


if __name__ == "__main__":
    main()
