"""Audit recorded requests against guidance handoffs without affecting flight control."""
import argparse
from decimal import Decimal
import json
import math
from pathlib import Path
import re
import sqlite3

from collision_avoidance.msg import ManeuverCoordination
from rclpy.serialization import deserialize_message


def handoffs(folder, vehicle):
    path = folder / f"guidance_{vehicle}.log"
    intervals = []
    for line in path.open(errors="replace"):
        m = re.search(r"^\[\w+\] \[([\d.]+)\].*?orbit command handoff (avoidance|nominal)", line)
        if not m:
            continue
        stamp = int(Decimal(m[1]) * 10**9)
        if m[2] == "avoidance":
            if intervals and intervals[-1][1] is None:
                raise ValueError(f"Duplicate handoff on {vehicle}")
            intervals.append([stamp, None])
        elif not intervals or intervals[-1][1] is not None:
            raise ValueError(f"Unmatched release on {vehicle}")
        else:
            intervals[-1][1] = stamp
    return intervals


def audit(root, tag):
    folder = root / "log" / tag
    bag = root / "rosbag" / tag
    if not (bag / "metadata.yaml").is_file():
        raise ValueError("Wait for bag finalization")
    db = sqlite3.connect((bag / f"{tag}_0.db3").resolve().as_uri() + "?mode=ro", uri=True)
    topics = dict(db.execute("select id,name from topics where name like '%/maneuver_selection_decision'"))
    if len(topics) != 5:
        raise ValueError("Expected the five decision topics")
    vehicles = []
    for vehicle in range(5):
        spans = handoffs(folder, vehicle)
        ids = [k for k, name in topics.items() if f"/px4_{vehicle}/" in name]
        if len(ids) != 1:
            raise ValueError("Missing decision topic")
        previous = False
        previous_request = False
        nominal = {}
        events = []
        requests = []
        reentry = 0
        minimum = None
        count = valid = mismatch = inhibited = 0
        evaluated = masked = blocked = 0
        activation_without_request = negative_no_start = 0
        for stamp, buf in db.execute("select timestamp,data from messages where topic_id=? order by timestamp,id", ids):
            d = deserialize_message(buf, ManeuverCoordination)
            if d.vehicle_id != vehicle:
                raise ValueError("Topic and vehicle disagree")
            count += 1
            evaluated += int(d.formation_evaluated)
            masked += int(bool(d.formation_inhibited_threat_mask))
            blocked += int(d.formation_inhibit)
            approved = (d.coordination_qualified and d.ownship_candidate_valid
                        and d.selected_candidate_valid_mask == 31 and math.isfinite(d.ad_m))
            if approved:
                valid += 1
                if not previous:
                    minimum = d.ad_m if minimum is None else min(minimum, d.ad_m)
                    # A negative logged AD is a screen for review. The message
                    # does not carry the complete internal sample-valid mask.
                    if d.ad_m < 0 and not d.activation_requested:
                        if d.formation_allow_new_activation:
                            negative_no_start += 1
                        else:
                            inhibited += 1
                if (d.post_release_evaluated and d.post_release_evaluation_timestamp_us
                        and math.isfinite(d.post_release_minimum_ad_m)):
                    nominal.setdefault(d.post_release_evaluation_timestamp_us,
                                       (d.post_release_minimum_ad_m, d.activation_requested))
            if (previous != d.activation_requested) != (d.activation_just_started or d.activation_just_ended):
                mismatch += 1
            if d.activation_just_started:
                events.append(dict(wall_ns=stamp, start_us=d.activation_timestamp_us,
                                   local=d.local_activation_request_timestamp_us == d.activation_timestamp_us,
                                   ad_m=d.ad_m, requested=d.command_execution_requested))
            if d.activation_requested and not d.command_execution_requested:
                activation_without_request += 1
            if d.command_execution_requested and not previous_request:
                requests.append([stamp, None])
            if previous_request and not d.command_execution_requested:
                requests[-1][1] = stamp
            previous = d.activation_requested
            previous_request = d.command_execution_requested
        if not count:
            raise ValueError(f"No decision records on {vehicle}")
        for (_, end), (start, _) in zip(spans, spans[1:]):
            reentry += int(0 <= start - end <= 250_000_000)
        # Use overlap rather than comparing counts. An immediate release and
        # re-entry can share one uninterrupted output override. Receive time
        # may trail the in-process handoff. Keep nonmatches for review.
        def overlaps(a, b):
            return max(a[0], b[0]) < min(a[1] or math.inf, b[1] or math.inf)
        unmatched = [i for i, req in enumerate(requests) if not any(overlaps(req, s) for s in spans)]
        extra = [i for i, s in enumerate(spans) if not any(overlaps(s, req) for req in requests)]
        vehicles.append(dict(vehicle=vehicle, messages=count, valid=valid, invalid=count-valid,
                             table_evaluations=evaluated, table_masked=masked, table_blocked=blocked,
                             min_entry_ad_m=minimum, edge_mismatches=mismatch, starts=events,
                             eligible_negative_without_activation=negative_no_start,
                             inhibited_negative=inhibited, active_without_execution_request=activation_without_request,
                             request_windows_ns=requests, guidance_windows_ns=spans,
                             requests_without_overlapping_guidance=unmatched,
                             guidance_without_overlapping_request=extra, reentries_le_250ms=reentry,
                             active_at_end=previous, nominal_evaluations=len(nominal),
                             nominal_min_m=min((a for a,_ in nominal.values()), default=None),
                             negative_nominal_us=[t for t,(a,_) in nominal.items() if a < 0],
                             negative_nominal_inactive_us=[t for t,(a,on) in nominal.items() if a < 0 and not on]))
    db.close()
    return dict(tag=tag, vehicles=vehicles)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("tag")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = audit(args.root, args.tag)
    args.output.write_text(json.dumps(result, allow_nan=False, indent=2)+"\n")
