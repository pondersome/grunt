"""Export a bag's RTK track for God's Eye View (the gev-robo robots layer).

Writes a `gev-robo/track@1` JSON file: one record per RTK fix, placed by the
fix's header stamp (measurement time, epoch ms), with WGS84 ellipsoid
heights of the antenna as the F9P reports them (`NavSatFix.altitude`;
checked against NavPVT `height` on the 2026-05-29 bag). Heading, ground
speed, carrier solution (fixed / float / none) and the receiver's accuracy
estimates come from the nearest NavPVT within PVT_MATCH_MS.

Times are header stamps, not bag log times: replay places the robot by
when the fix was measured. Most bags have the two within ~0.1 s; the
2026-07-03 11:08 bag's `fix_gated` stamps run ~1.3 s behind.

File layout:

    {
      "schema": "gev-robo/track@1",
      "robot": {"id": "grunt1", "name": "grunt1"},
      "source": {"bag": ..., "fixTopic": ..., "pvtTopic": ...},
      "heightReference": "WGS84-ellipsoid",
      "heightOf": "antenna",
      "startMs": ..., "endMs": ...,
      "fixes": [{"atMs", "lat", "lon", "altitudeM",
                 "courseDeg"?, "speedMps"?, "rtk", "hAccM"?, "vAccM"?}, ...]
    }

`rtk` is "fixed" / "float" / "none" from NavPVT, or, without a NavPVT
near, "fixed" when NavSatFix status is GBAS_FIX (2) and "unknown" else.

Run via:
    python -m grunt_analysis.track_export <bag_dir> [--out FILE]
    # straight into a gev-robo checkout's track folder, updating its index:
    python -m grunt_analysis.track_export <bag_dir> \\
        --into <gev-robo>/public/robo-data/tracks
"""
from __future__ import annotations

import argparse
import bisect
import json
import sys
from pathlib import Path
from typing import Iterable, Optional

from .bag import discover_mcap

SCHEMA = "gev-robo/track@1"
# A NavPVT this close to a fix's stamp describes that fix.
PVT_MATCH_MS = 250.0
CARRIER = {0: "none", 1: "float", 2: "fixed"}
NAVSATFIX_GBAS_FIX = 2


def carrier_of(flags: int) -> str:
    """NavPVT `flags` carrier-solution bits (6-7) as a name."""
    return CARRIER.get((flags & 0xC0) >> 6, "none")


def build_track(fixes: Iterable[tuple], pvts: Iterable[tuple], *,
                robot_id: str, bag_name: str, fix_topic: str,
                pvt_topic: str) -> dict:
    """Assemble a track document.

    Args:
        fixes: `(stamp_ms, lat, lon, altitude_m, navsatfix_status)`.
        pvts: `(t_ms, heading_deg, g_speed_mps, carrier, h_acc_m, v_acc_m)`,
            `t_ms` on the same clock as the fix stamps.

    Fixes are sorted by stamp; a repeated stamp keeps the first.
    """
    pvts = sorted(pvts, key=lambda p: p[0])
    pvt_t = [p[0] for p in pvts]
    records = []
    last = None
    for stamp, lat, lon, alt, status in sorted(fixes, key=lambda f: f[0]):
        if stamp == last:
            continue
        last = stamp
        rec = {
            "atMs": round(stamp, 1),
            "lat": round(lat, 9),
            "lon": round(lon, 9),
            "altitudeM": round(alt, 3),
        }
        pvt = _nearest(pvts, pvt_t, stamp)
        if pvt is not None:
            _, heading, speed, carrier, h_acc, v_acc = pvt
            rec.update({
                "courseDeg": round(heading, 2),
                "speedMps": round(speed, 3),
                "rtk": carrier,
                "hAccM": round(h_acc, 3),
                "vAccM": round(v_acc, 3),
            })
        else:
            rec["rtk"] = "fixed" if status == NAVSATFIX_GBAS_FIX else "unknown"
        records.append(rec)
    if not records:
        raise ValueError(f"no fixes on {fix_topic} in {bag_name}")
    return {
        "schema": SCHEMA,
        "robot": {"id": robot_id, "name": robot_id},
        "source": {"bag": bag_name, "fixTopic": fix_topic, "pvtTopic": pvt_topic},
        "heightReference": "WGS84-ellipsoid",
        "heightOf": "antenna",
        "startMs": records[0]["atMs"],
        "endMs": records[-1]["atMs"],
        "fixes": records,
    }


def _nearest(pvts: list, pvt_t: list, stamp: float) -> Optional[tuple]:
    i = bisect.bisect_left(pvt_t, stamp)
    near = [k for k in (i - 1, i) if 0 <= k < len(pvts)]
    if not near:
        return None
    k = min(near, key=lambda k: abs(pvt_t[k] - stamp))
    return pvts[k] if abs(pvt_t[k] - stamp) <= PVT_MATCH_MS else None


def read_rtk(bag_dir: str | Path, robot_id: str = "grunt1",
             fix_topic: Optional[str] = None) -> tuple[list, list, str, str]:
    """Fixes and NavPVTs of a bag, as `build_track` takes them.

    `fix_topic` defaults to `/<robot>/rtk/fix`, falling back to
    `/<robot>/rtk/fix_gated` when the bag has no raw fixes.
    """
    from mcap_ros2.reader import read_ros2_messages

    mcap = discover_mcap(bag_dir)
    ns = f"/{robot_id}"
    pvt_topic = f"{ns}/rtk/navpvt"
    candidates = [fix_topic] if fix_topic else [f"{ns}/rtk/fix", f"{ns}/rtk/fix_gated"]
    fixes = {t: [] for t in candidates}
    pvts = []
    for m in read_ros2_messages(mcap, topics=[*candidates, pvt_topic]):
        msg = m.ros_msg
        if m.channel.topic == pvt_topic:
            # NavPVT has no header: its log time stands in for the stamp.
            pvts.append((m.log_time_ns / 1e6, msg.heading * 1e-5,
                         msg.g_speed * 1e-3, carrier_of(msg.flags),
                         msg.h_acc * 1e-3, msg.v_acc * 1e-3))
        elif m.channel.topic in fixes:
            stamp = msg.header.stamp.sec * 1e3 + msg.header.stamp.nanosec / 1e6
            fixes[m.channel.topic].append(
                (stamp, msg.latitude, msg.longitude, msg.altitude,
                 msg.status.status))
    chosen = next((t for t in candidates if fixes[t]), candidates[0])
    return fixes[chosen], pvts, chosen, pvt_topic


def add_to_index(tracks_dir: Path, file_name: str) -> Path:
    """List `file_name` in the folder's `index.json` (created if missing)."""
    index_path = tracks_dir / "index.json"
    index = {"tracks": []}
    if index_path.exists():
        index = json.loads(index_path.read_text())
        index.setdefault("tracks", [])
    if file_name not in index["tracks"]:
        index["tracks"].append(file_name)
    index_path.write_text(json.dumps(index, indent=2) + "\n")
    return index_path


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Export a bag's RTK track for GEV")
    p.add_argument("bag_dir", help="bag directory or .mcap file")
    where = p.add_mutually_exclusive_group()
    where.add_argument("--out", help="output file (default: <bag>/<bag>_<robot>.json)")
    where.add_argument("--into", help="a gev-robo tracks folder: write there "
                       "and list the file in its index.json")
    p.add_argument("--robot", default="grunt1", help="robot namespace (default grunt1)")
    p.add_argument("--fix-topic", help="NavSatFix topic (default /<robot>/rtk/fix, "
                   "else /<robot>/rtk/fix_gated)")
    args = p.parse_args(argv)

    bag_dir = Path(args.bag_dir)
    bag_name = bag_dir.stem if bag_dir.is_file() else bag_dir.name
    file_name = f"{bag_name}_{args.robot}.json"
    fixes, pvts, fix_topic, pvt_topic = read_rtk(bag_dir, args.robot, args.fix_topic)
    try:
        doc = build_track(fixes, pvts, robot_id=args.robot, bag_name=bag_name,
                          fix_topic=fix_topic, pvt_topic=pvt_topic)
    except ValueError as e:
        print(e, file=sys.stderr)
        return 1

    if args.into:
        out = Path(args.into) / file_name
    elif args.out:
        out = Path(args.out)
    else:
        out = (bag_dir if bag_dir.is_dir() else bag_dir.parent) / file_name
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, separators=(",", ":")))

    n = len(doc["fixes"])
    fixed = sum(r["rtk"] == "fixed" for r in doc["fixes"])
    print(f"{n} fixes from {fix_topic}, "
          f"{(doc['endMs'] - doc['startMs']) / 1000:.0f} s, "
          f"{100 * fixed / n:.0f}% fixed"
          f"{'' if pvts else ' (no navpvt: quality from NavSatFix status)'}"
          f" -> {out}")
    if args.into:
        print(f"listed in {add_to_index(out.parent, file_name)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
