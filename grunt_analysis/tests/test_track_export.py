"""Track export for GEV: NavPVT matching, RTK quality, document shape."""
import json

from grunt_analysis.track_export import (
    SCHEMA, add_to_index, build_track, carrier_of)

T0 = 1_779_220_000_000.0  # epoch ms


def _build(fixes, pvts):
    return build_track(fixes, pvts, robot_id="grunt1", bag_name="bag",
                       fix_topic="/grunt1/rtk/fix", pvt_topic="/grunt1/rtk/navpvt")


def test_carrier_bits():
    assert carrier_of(0x00) == "none"
    assert carrier_of(0x40) == "float"
    assert carrier_of(0x80) == "fixed"
    assert carrier_of(0x81) == "fixed"  # other flag bits ignored


def test_fix_takes_nearest_pvt_within_window():
    fixes = [
        (T0 + 200, 32.678, -96.9225, 188.0, 2),
        (T0, 32.677, -96.9225, 187.9, 2),       # out of order: sorted
        (T0, 32.677, -96.9225, 187.9, 2),       # repeated stamp: dropped
        (T0 + 5_000, 32.679, -96.9225, 188.1, 0),
    ]
    pvts = [
        (T0 + 10, 12.5, 0.5, "fixed", 0.014, 0.02),
        (T0 + 190, 13.0, 0.6, "float", 0.03, 0.05),
    ]
    doc = _build(fixes, pvts)
    assert doc["schema"] == SCHEMA
    assert doc["heightReference"] == "WGS84-ellipsoid"
    recs = doc["fixes"]
    assert [r["atMs"] for r in recs] == [T0, T0 + 200, T0 + 5_000]
    assert recs[0]["rtk"] == "fixed" and recs[0]["courseDeg"] == 12.5
    assert recs[1]["rtk"] == "float" and recs[1]["hAccM"] == 0.03
    # No NavPVT within 250 ms: quality from NavSatFix status (0 = plain fix).
    assert recs[2]["rtk"] == "unknown" and "courseDeg" not in recs[2]
    assert doc["startMs"] == T0 and doc["endMs"] == T0 + 5_000


def test_without_navpvt_status_2_reads_as_fixed():
    doc = _build([(T0, 1.0, 2.0, 3.0, 2), (T0 + 1, 1.0, 2.0, 3.0, 0)], [])
    assert [r["rtk"] for r in doc["fixes"]] == ["fixed", "unknown"]


def test_no_fixes_is_an_error():
    try:
        _build([], [])
    except ValueError:
        return
    raise AssertionError("expected ValueError")


def test_index_lists_each_file_once(tmp_path):
    add_to_index(tmp_path, "a.json")
    add_to_index(tmp_path, "b.json")
    add_to_index(tmp_path, "a.json")
    assert json.loads((tmp_path / "index.json").read_text()) == {
        "tracks": ["a.json", "b.json"]}
