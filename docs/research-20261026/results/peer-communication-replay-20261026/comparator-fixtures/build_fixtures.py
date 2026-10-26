"""Build synthetic off/on fixture pairs for compare_arms.py self-checks.

The fixtures are hand-written small traces; they are comparator test data only
and must never be reported as replay or localization results.
"""

import json
import os
import shutil


HERE = os.path.dirname(os.path.abspath(__file__))


def state_record(line, seq, kind, phase, x):
    return {
        "rec": "state",
        "line": line,
        "seq": seq,
        "kind": kind,
        "phase": phase,
        "state": {
            "sim_time_us": line * 1000,
            "x": x,
            "y": 0.5,
            "z": 1.25,
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.1,
            "vx": 0.0,
            "vy": 0.0,
            "vz": 0.0,
            "covariance": [0.02 if r == c else 0.0 for r in range(7) for c in range(7)],
            "xy_valid": True,
            "xy_structural_valid": True,
            "flow_valid": False,
            "z_valid": True,
            "mode": "TOF_MAP",
        },
        "report": None,
    }


def control_record(line, cache, fresh):
    return {
        "rec": "control",
        "line": line,
        "t_us": line * 1000,
        "state_time_us": line * 1000,
        "cache": cache,
        "fresh": fresh,
        "stale": 0,
        "nearest_m": 0.8 if fresh else None,
        "intention": {
            "sim_time_us": line * 1000,
            "mode": "NAVIGATE",
            "vx": 0.1,
            "vy": 0.0,
            "vz": 0.0,
            "yaw_rate": 0.0,
            "target_yaw_error": 0.0,
            "target_range_m": 0.0,
            "target_valid": False,
            "avoidance_active": False,
            "safe_to_arm": True,
            "waypoint_valid": True,
            "waypoint_index": 0,
            "source": "ESTIMATE",
        },
    }


def base_summary(arm):
    summary = {
        "arm": arm,
        "gyro_calls": 10,
        "flow_calls": 2,
        "height_calls": 2,
        "tof_calls": 3,
        "tof_suppressed": 0,
        "estimate_rows": 3,
        "baro_evaluated": 10,
        "sequence_gaps": 0,
        "implicit_advances": 0,
        "state_time_regressions": 0,
        "ground_reset_ticks": 0,
        "comparison_records": 17,
        "records_ideal": 17,
        "records_over_1e-6": 0,
        "fields_over_1e-9": 0,
        "state_trace_records": 3,
        "exact_field_mismatches": {},
        "local_input_checksum_fnv1a64": "0123456789abcdef",
        "control_slots": 2,
    }
    if arm == "on":
        summary.update({
            "peer_messages_loaded": 6,
            "peer_delivered": 5,
            "peer_parse_ok": 5,
            "peer_parse_fail": 0,
            "peer_cache_final": 1,
            "peer_canonical_value_mismatch": 0,
            "control_fresh_peer_slots": 2,
            "control_avoidance_slots": 0,
        })
    else:
        summary.update({
            "peer_messages_loaded": 0,
            "peer_delivered": 0,
            "peer_parse_ok": 0,
            "peer_parse_fail": 0,
            "peer_cache_final": 0,
            "peer_canonical_value_mismatch": 0,
            "control_fresh_peer_slots": 0,
            "control_avoidance_slots": 0,
        })
    return summary


def write_arm(directory, summary, states, controls):
    os.makedirs(directory, exist_ok=True)
    with open(os.path.join(directory, "state-trace.jsonl"), "w", encoding="utf-8", newline="\n") as handle:
        for record in states + controls:
            handle.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")
    with open(os.path.join(directory, "summary.json"), "w", encoding="utf-8", newline="\n") as handle:
        json.dump(summary, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


def build_case(name, mutate_on_summary=None, mutate_on_state=None):
    root = os.path.join(HERE, "fixtures", name)
    if os.path.isdir(root):
        shutil.rmtree(root)
    off_states = [state_record(1, 1, "gyro", "after_baro", 0.25),
                  state_record(2, 2, "tof", "after", 0.25),
                  state_record(3, -1, "estimate", "publish", 0.25)]
    on_states = [state_record(1, 1, "gyro", "after_baro", 0.25),
                 state_record(2, 2, "tof", "after", 0.25),
                 state_record(3, -1, "estimate", "publish", 0.25)]
    on_summary = base_summary("on")
    if mutate_on_summary:
        mutate_on_summary(on_summary)
    if mutate_on_state:
        mutate_on_state(on_states)
    on_cache = on_summary["peer_cache_final"]
    on_fresh = 1 if on_summary["control_fresh_peer_slots"] > 0 else 0
    write_arm(os.path.join(root, "off"), base_summary("off"),
              off_states, [control_record(1, 0, 0), control_record(3, 0, 0)])
    write_arm(os.path.join(root, "on"), on_summary,
              on_states, [control_record(1, on_cache, on_fresh), control_record(3, on_cache, on_fresh)])


def main():
    def drop_peer(summary):
        for key in ("peer_messages_loaded", "peer_delivered", "peer_parse_ok", "peer_cache_final",
                    "control_fresh_peer_slots"):
            summary[key] = 0

    def nonempty_exact_map(summary):
        summary["exact_field_mismatches"] = {"P.0.0": 2}

    def drop_records_ideal(summary):
        del summary["records_ideal"]

    def string_exact_map(summary):
        summary["exact_field_mismatches"] = "{}"

    def short_record_totals(summary):
        summary["records_ideal"] = summary["comparison_records"] - 1

    build_case("empty-on-injection", mutate_on_summary=drop_peer)
    build_case("single-state-line-diff", mutate_on_state=lambda states: states.__setitem__(
        1, state_record(2, 2, "tof", "after", 0.2500000000000001)))
    build_case("nonempty-exact-mismatch", mutate_on_summary=nonempty_exact_map)
    build_case("missing-summary-field", mutate_on_summary=drop_records_ideal)
    build_case("wrong-type-exact-mismatch", mutate_on_summary=string_exact_map)
    build_case("records-not-fully-compared", mutate_on_summary=short_record_totals)
    build_case("control-should-pass")
    print("fixtures written to", os.path.join(HERE, "fixtures"))


if __name__ == "__main__":
    main()
