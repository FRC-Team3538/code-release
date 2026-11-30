#!/usr/bin/env python3
"""
Mirror Choreo .traj files across the y-axis (left/right).

Reads config from traj_mirror_config.toml in the project root.
For each waypoint in params, updates:
  - y: new_y = field_width - current_y (both exp and val)
  - heading: multiplied by -1

Config format (TOML):
  choreo_path = "path/to/choreo"
  field_width = 8.0692
  field_height = 16.541
  [[mirrors]]
  source = "LB_foo.traj"
  output = "RB_foo.traj"
"""

import json
import sys
from pathlib import Path

try:
    import tomllib
except ImportError:
    import tomli as tomllib


def mirror_waypoint_param(wp: dict, field_width: float) -> dict:
    """Transform a params waypoint: y -> field_width - y, heading -> -heading."""
    result = dict(wp)
    if "y" in result and "val" in result["y"]:
        old_y = result["y"]["val"]
        new_y = field_width - old_y
        result["y"] = {
            "exp": f"{new_y} m",
            "val": new_y,
        }
    if "heading" in result and "val" in result["heading"]:
        old_h = result["heading"]["val"]
        new_h = -old_h
        result["heading"] = {
            "exp": f"{new_h} rad",
            "val": new_h,
        }
    return result


def mirror_snapshot_waypoint(wp: dict, field_width: float) -> dict:
    """Transform a snapshot waypoint (plain x, y, heading)."""
    result = dict(wp)
    if "y" in result:
        result["y"] = field_width - result["y"]
    if "heading" in result:
        result["heading"] = -result["heading"]
    return result


def mirror_trajectory_sample(sample: dict, field_width: float) -> dict:
    """Transform a trajectory sample (x, y, heading, vy, omega, etc.)."""
    result = dict(sample)
    if "y" in result:
        result["y"] = field_width - result["y"]
    if "heading" in result:
        result["heading"] = -result["heading"]
    if "vy" in result:
        result["vy"] = -result["vy"]
    if "omega" in result:
        result["omega"] = -result["omega"]
    if "ay" in result:
        result["ay"] = -result["ay"]
    if "alpha" in result:
        result["alpha"] = -result["alpha"]
    if "fy" in result:
        result["fy"] = [-v for v in result["fy"]]
    return result


def mirror_constraint(constraint: dict, field_width: float) -> dict:
    """Mirror KeepInRectangle and other constraints that reference field bounds."""
    result = dict(constraint)
    if constraint.get("data", {}).get("type") == "KeepInRectangle":
        props = result["data"].setdefault("props", {})
        if "y" in props:
            p = props["y"]
            if isinstance(p, dict) and "val" in p:
                p["val"] = 0  # y origin stays 0; h gives the extent
                if "exp" in p:
                    p["exp"] = "0 m"
        if "h" in props:
            # h is height, unchanged for y-mirror
            pass
    return result


def mirror_traj(data: dict, field_width: float) -> dict:
    """Mirror a full traj structure (params waypoints, snapshot, trajectory)."""
    out = json.loads(json.dumps(data))  # deep copy

    # params.waypoints
    if "params" in out and "waypoints" in out["params"]:
        out["params"]["waypoints"] = [
            mirror_waypoint_param(wp, field_width)
            for wp in out["params"]["waypoints"]
        ]
        if "constraints" in out["params"]:
            out["params"]["constraints"] = [
                mirror_constraint(c, field_width) for c in out["params"]["constraints"]
            ]

    # snapshot.waypoints
    if "snapshot" in out and "waypoints" in out["snapshot"]:
        out["snapshot"]["waypoints"] = [
            mirror_snapshot_waypoint(wp, field_width)
            for wp in out["snapshot"]["waypoints"]
        ]
        if "constraints" in out["snapshot"]:
            out["snapshot"]["constraints"] = [
                mirror_constraint(c, field_width) for c in out["snapshot"]["constraints"]
            ]

    # trajectory.samples
    if "trajectory" in out and "samples" in out["trajectory"]:
        out["trajectory"]["samples"] = [
            mirror_trajectory_sample(s, field_width)
            for s in out["trajectory"]["samples"]
        ]

    return out


def main() -> int:
    root = Path(__file__).resolve().parent
    config_path = root / "traj_mirror_config.toml"

    if not config_path.exists():
        print(f"Config not found: {config_path}", file=sys.stderr)
        return 1

    with open(config_path, "rb") as f:
        config = tomllib.load(f)

    choreo_path = root / config["choreo_path"]
    field_width = config["field_width"]
    mirrors = config["mirrors"]

    if "field_height" in config:
        # Available for reference; y-mirror uses field_width per user spec
        pass

    for m in mirrors:
        source_name = m["source"]
        output_name = m["output"]
        src = choreo_path / source_name
        dst = choreo_path / output_name

        if not src.exists():
            print(f"Source not found: {src}", file=sys.stderr)
            continue

        with open(src) as f:
            data = json.load(f)

        mirrored = mirror_traj(data, field_width)
        mirrored["name"] = Path(output_name).stem

        with open(dst, "w") as f:
            json.dump(mirrored, f, indent=1)

        print(f"Mirrored {source_name} -> {output_name}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
