#!/usr/bin/env python3
"""Validate fixed-storage A/B results without treating throughput totals as semantics."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import struct


ROOT = Path(__file__).resolve().parent
FULL = ROOT.parent / "session-fixed-storage-20261103T054346"


def load(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def double_bits(value: float) -> str:
    return struct.pack(">d", float(value)).hex()


def values_equal(left: object, right: object) -> bool:
    if isinstance(left, float) or isinstance(right, float):
        if not isinstance(left, (int, float)) or not isinstance(right, (int, float)):
            return False
        return double_bits(left) == double_bits(right)
    if isinstance(left, list) and isinstance(right, list):
        return len(left) == len(right) and all(
            values_equal(a, b) for a, b in zip(left, right)
        )
    if isinstance(left, dict) and isinstance(right, dict):
        return left.keys() == right.keys() and all(
            values_equal(left[key], right[key]) for key in left
        )
    return left == right


def frame_results(document: dict) -> dict[str, dict]:
    rows = document["seven"]["observed"]
    if len(rows) != 7:
        raise RuntimeError(f"expected seven observed rows, got {len(rows)}")
    result = {}
    for row in rows:
        frame = row["frame"]
        if frame in result:
            raise RuntimeError(f"duplicate frame result: {frame}")
        result[frame] = row
    return result


def compare_semantic_sync(sync_receipt: dict) -> dict:
    control = frame_results(load(ROOT / "control.json"))
    candidate = frame_results(load(ROOT / "candidate.json"))
    if set(control) != set(candidate):
        raise RuntimeError("A/B frame ID sets differ")

    fields = [
        "npu_detections",
        "selected_class_id",
        "selected_color_id",
        "selected_size",
        "selected_score",
        "pnp",
        "pnp_body_m",
        "frame_valid",
        "npu",
        "error",
    ]
    rows = []
    mismatch_count = 0
    for frame in sorted(control):
        left = control[frame]
        right = candidate[frame]
        mismatches = []
        checks = 0
        for field in fields:
            field_checks = 1
            if field == "pnp":
                field_checks = 1 + len(left[field]["position_camera_m"]) + 1 + len(
                    left[field]["corners"]
                ) * 2
            elif field == "pnp_body_m":
                field_checks = 3
            elif field == "selected_score":
                field_checks = 1
            checks += field_checks
            if not values_equal(left[field], right[field]):
                mismatches.append(field)
        mismatch_count += len(mismatches)
        input_name = frame
        input_key = f"frame_{Path(frame).stem}"
        rows.append(
            {
                "input_ppm": input_name,
                "input_sha256": sync_receipt["inputs"][input_key]["sha256"],
                "control_sequence": left["sequence"],
                "candidate_sequence": right["sequence"],
                "fields_compared": checks,
                "mismatches": mismatches,
                "selected": {
                    "class_id": left["selected_class_id"],
                    "color_id": left["selected_color_id"],
                    "size": left["selected_size"],
                    "score_bits": double_bits(left["selected_score"]),
                },
                "pnp_valid": left["pnp"]["valid"],
                "position_camera_m_bits": [
                    double_bits(value) for value in left["pnp"]["position_camera_m"]
                ],
                "reprojection_error_px_bits": double_bits(
                    left["pnp"]["reprojection_error_px"]
                ),
                "corners": left["pnp"]["corners"],
                "pnp_body_m_bits": [
                    double_bits(value) for value in left["pnp_body_m"]
                ],
                "error": left["error"],
                "world_status": "not generated in synchronous gate (pose_valid=false)",
            }
        )
    return {
        "status": "pass" if mismatch_count == 0 else "fail",
        "alignment": "exact input PPM filename and source SHA-256, never completion ordinal",
        "frame_count": len(rows),
        "mismatch_count": mismatch_count,
        "fields": rows,
        "source_control_sha256": sync_receipt["runs"][0]["local_output"]["sha256"],
        "source_candidate_sha256": sync_receipt["runs"][1]["local_output"]["sha256"],
        "world_note": (
            "The reviewed synchronous correctness probe uses pose_valid=false, so world "
            "projection is not part of this PnP field gate. Full-chain world_valid is "
            "validated separately as a polled-result invariant."
        ),
    }


def semantic_throughput_projection(document: dict) -> dict:
    npu = document["npu_pipeline"]
    return {
        "completed_ticks": document["completed_ticks"],
        "skipped_ticks": document["skipped_ticks"],
        "stopped_early": document["stopped_early"],
        "mission_phase_counts": document["mission_phase_counts"],
        "recorded_pose_count": document["recorded_pose_count"],
        "valid_tof_cells": document["valid_tof_cells"],
        "outcome_reasons": document["outcome_reasons"],
        "decoded_candidates": npu["decoded_candidates"],
        "detected": npu["detected"],
        "detected_without_valid_pnp": npu["detected_without_valid_pnp"],
        "pnp_selector_calls": npu["pnp_selector_calls"],
        "pnp_valid": npu["pnp_valid"],
        "pnp_valid_by_class_id": npu["pnp_valid_by_class_id"],
        "world_projection_calls": npu["world_projection_calls"],
        "world_valid": npu["world_valid"],
        "errors": npu["errors"],
        "error_reasons": npu["error_reasons"],
    }


def review_full_runs() -> dict:
    receipt = load(FULL / "receipt.json")
    runs = []
    throughput_fields_differing = set()
    projections = []
    for record in receipt["runs"]:
        document = load(Path(record["result_path"]))
        npu = document["npu_pipeline"]
        class_sum = sum(int(value) for _class_id, value in npu["pnp_valid_by_class_id"])
        checks = {
            "errors_zero": npu["errors"] == 0,
            "fatal_zero": document["vision_pipeline"]["fatal"] == 0,
            "submit_rejected_zero": npu["submit_rejected"] == 0,
            "submit_busy_zero": document["vision_pipeline"]["submit_busy"] == 0,
            "stale_zero": npu["stale"] == 0,
            "future_zero": npu["future"] == 0,
            "deadline_misses_zero": document["deadline_misses"] == 0,
            "skipped_ticks_zero": document["skipped_ticks"] == 0,
            "stopped_early_false": document["stopped_early"] is False,
            "worker_completed_ge_polled": npu["worker_completed"] >= npu["polled"],
            "detected_eq_selector_calls": npu["detected"] == npu["pnp_selector_calls"],
            "pnp_partition": npu["detected"]
            == npu["pnp_valid"] + npu["detected_without_valid_pnp"],
            "world_calls_eq_pnp_valid": npu["world_projection_calls"]
            == npu["pnp_valid"],
            "world_partition": npu["pnp_valid"]
            == npu["world_valid"] + npu["pnp_valid_without_world"],
            "class_counts_sum_to_pnp_valid": class_sum == npu["pnp_valid"],
            "pnp_stage_samples_eq_polled": npu["stage_ms"]["npu_pnp_ms"]["samples"]
            == npu["polled"],
            "world_stage_samples_eq_polled": npu["stage_ms"]["npu_world_ms"]["samples"]
            == npu["polled"],
            "frame_age_samples_eq_polled": record["metrics"]["frame_age_ms"]["samples"]
            == npu["polled"],
        }
        projection = semantic_throughput_projection(document)
        projections.append(projection)
        runs.append(
            {
                "schedule_index": record["schedule_index"],
                "case": record["case"],
                "run": record["run"],
                "exit_status": record["exit_status"],
                "stderr_empty": record["stderr"] == "",
                "completed_frame_fps": record["metrics"]["completed_frame_fps"],
                "polled_fps": record["metrics"]["polled_fps"],
                "completed_frame_fps_definition": (
                    "worker_completed / sample_elapsed_s"
                ),
                "polled_fps_definition": (
                    "polled_results / sample_elapsed_s"
                ),
                "worker_completed": npu["worker_completed"],
                "polled": npu["polled"],
                "unpolled_completed": npu["worker_completed"] - npu["polled"],
                "detected": npu["detected"],
                "pnp_selector_calls": npu["pnp_selector_calls"],
                "pnp_valid": npu["pnp_valid"],
                "pnp_valid_by_class_id": npu["pnp_valid_by_class_id"],
                "world_projection_calls": npu["world_projection_calls"],
                "world_valid": npu["world_valid"],
                "pnp_stage_samples": npu["stage_ms"]["npu_pnp_ms"]["samples"],
                "world_stage_samples": npu["stage_ms"]["npu_world_ms"]["samples"],
                "frame_age_ms": record["metrics"]["frame_age_ms"],
                "checks": checks,
                "all_checks_pass": all(checks.values()),
            }
        )
    for keys in projections[0]:
        if len({json.dumps(row[keys], sort_keys=True) for row in projections}) != 1:
            throughput_fields_differing.add(keys)
    cases = {}
    for case in ("control", "candidate"):
        selected = [row for row in runs if row["case"] == case]
        cases[case] = {
            "runs": len(selected),
            "completed_frame_fps": {
                "values": [row["completed_frame_fps"] for row in selected],
                "mean": sum(row["completed_frame_fps"] for row in selected) / len(selected),
            },
            "polled_fps": {
                "values": [row["polled_fps"] for row in selected],
                "mean": sum(row["polled_fps"] for row in selected) / len(selected),
            },
        }
    return {
        "source_receipt": str(FULL / "receipt.json"),
        "source_receipt_sha256": sha256(FULL / "receipt.json"),
        "original_status": receipt["status"],
        "original_error": receipt["error"],
        "original_semantic_hash_validation": (
            "invalid for cross-throughput equality: semantic_output includes totals that "
            "depend on worker_completed/polled counts"
        ),
        "throughput_dependent_fields_observed_different_across_runs": sorted(
            throughput_fields_differing
        ),
        "runs": runs,
        "all_invariants_pass": all(row["all_checks_pass"] for row in runs),
        "case_summary": cases,
        "scheduling_dependent_measurements": {
            "world": [
                {
                    "case": row["case"],
                    "run": row["run"],
                    "pnp_valid": row["pnp_valid"],
                    "world_projection_calls": row["world_projection_calls"],
                    "world_valid": row["world_valid"],
                    "scope": "per-polled-result counts; world coordinates are not stored in the full-chain JSON",
                }
                for row in runs
            ],
            "frame_age_ms": [
                {
                    "case": row["case"],
                    "run": row["run"],
                    "p50_ms": row["frame_age_ms"]["p50_ms"],
                    "p95_ms": row["frame_age_ms"]["p95_ms"],
                    "max_ms": row["frame_age_ms"]["max_ms"],
                    "samples": row["frame_age_ms"]["samples"],
                    "scope": "polled results; exposure-time to consumption-age distribution",
                }
                for row in runs
            ],
        },
    }


def main() -> int:
    sync_receipt = load(ROOT / "semantic-sync-receipt.json")
    semantic = compare_semantic_sync(sync_receipt)
    full = review_full_runs()
    result = {
        "semantic_sync_gate": semantic,
        "full_pipeline_invariant_review": full,
    }
    output = ROOT / "validation-summary.json"
    output.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "semantic_gate_status": semantic["status"],
                "frame_count": semantic["frame_count"],
                "mismatch_count": semantic["mismatch_count"],
                "full_invariants_pass": full["all_invariants_pass"],
                "control_completed_fps_mean": full["case_summary"]["control"][
                    "completed_frame_fps"
                ]["mean"],
                "control_polled_fps_mean": full["case_summary"]["control"][
                    "polled_fps"
                ]["mean"],
                "candidate_completed_fps_mean": full["case_summary"]["candidate"][
                    "completed_frame_fps"
                ]["mean"],
                "candidate_polled_fps_mean": full["case_summary"]["candidate"][
                    "polled_fps"
                ]["mean"],
                "output": str(output),
                "output_sha256": sha256(output),
            },
            ensure_ascii=False,
        )
    )
    return 0 if semantic["status"] == "pass" and full["all_invariants_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
