#!/usr/bin/env python3
"""Score Candidate C strategy1 against historical BF16, relative to the reference only."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any, Iterable

import numpy as np


FEATURES = 21
CANDIDATES = 6300
RAW_FLOAT_COUNT = FEATURES * CANDIDATES
FEATURE_GROUPS = {
    "color": (0, 4),
    "class": (4, 13),
    "keypoint": (13, 21),
}
IDENTITY_FIELDS = ("class_id", "color_id", "size")
CATEGORY_KEYS = (
    "both_no_target",
    "both_selected_valid",
    "one_side_invalid",
    "both_invalid",
    "ambiguous",
    "same_associated_selected",
    "different_selected",
    "same_identity_association_unconfirmed",
    "one_side_no_target",
    "both_missing_selected",
    "anomalous",
    "missing_selected_fields",
)
OUTCOME_KEYS = (
    "incomplete_artifacts",
    "both_no_target",
    "one_side_no_target",
    "both_missing_selected",
    "anomalous_selected",
    "missing_selected_fields",
    "ambiguous_identity",
    "both_invalid",
    "one_side_invalid",
    "same_associated_selected",
    "different_selected",
    "same_identity_association_unconfirmed",
    "other_unresolved",
)
GROUP_EXPECTED_COUNTS = {
    "calibration": 64,
    "fixed7": 7,
    "development14": 14,
    "prior_evaluation14": 14,
    "new_evaluation14": 14,
    "remainder_not_in_known_subsets": 1571,
}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, value: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".part")
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


def distribution(values: Iterable[float]) -> dict[str, Any]:
    array = np.asarray(list(values), dtype=np.float64)
    if array.size == 0:
        return {
            "count": 0,
            "mean": None,
            "p50": None,
            "p95": None,
            "max": None,
            "nonfinite_count": 0,
        }
    finite = np.isfinite(array)
    finite_values = array[finite]
    if finite_values.size == 0:
        return {
            "count": int(array.size),
            "mean": None,
            "p50": None,
            "p95": None,
            "max": None,
            "nonfinite_count": int(array.size - finite_values.size),
        }
    return {
        "count": int(array.size),
        "mean": float(np.mean(finite_values)),
        "p50": float(np.percentile(finite_values, 50)),
        "p95": float(np.percentile(finite_values, 95)),
        "max": float(np.max(finite_values)),
        "nonfinite_count": int(array.size - finite_values.size),
    }


def bbox_from_points(points: list[list[float]]) -> dict[str, float]:
    xs = [float(point[0]) for point in points]
    ys = [float(point[1]) for point in points]
    return {
        "left": math.floor(min(xs)),
        "top": math.floor(min(ys)),
        "right": math.floor(max(xs)) + 1,
        "bottom": math.floor(max(ys)) + 1,
    }


def detection_box(detection: dict[str, Any]) -> dict[str, float]:
    if "bbox" in detection:
        left, top, width, height = detection["bbox"]
        return {
            "left": float(left),
            "top": float(top),
            "right": float(left + width),
            "bottom": float(top + height),
        }
    return bbox_from_points(detection["points"])


def iou(lhs: dict[str, Any], rhs: dict[str, Any]) -> float:
    left_box = lhs.get("_box") or detection_box(lhs)
    right_box = rhs.get("_box") or detection_box(rhs)
    left = max(left_box["left"], right_box["left"])
    top = max(left_box["top"], right_box["top"])
    right = min(left_box["right"], right_box["right"])
    bottom = min(left_box["bottom"], right_box["bottom"])
    if right <= left or bottom <= top:
        return 0.0
    intersection = (right - left) * (bottom - top)
    lhs_area = (left_box["right"] - left_box["left"]) * (
        left_box["bottom"] - left_box["top"]
    )
    rhs_area = (right_box["right"] - right_box["left"]) * (
        right_box["bottom"] - right_box["top"]
    )
    denominator = lhs_area + rhs_area - intersection
    return 0.0 if denominator <= 0 else intersection / denominator


def identity_key(detection: dict[str, Any] | None) -> tuple[int, int, int] | None:
    if detection is None:
        return None
    values = [detection.get(field) for field in IDENTITY_FIELDS]
    if any(type(value) is not int or value < 0 for value in values):
        return None
    return tuple(values)


def prepare_detections(report: dict[str, Any]) -> list[dict[str, Any]]:
    detections = []
    for order, original in enumerate(report.get("detections", [])):
        detection = dict(original)
        detection["_order"] = order
        detection["_box"] = detection_box(detection)
        pnp = detection.get("pnp")
        detection["_pnp"] = pnp if isinstance(pnp, dict) else None
        detections.append(detection)
    return detections


def selected_object(
    report: dict[str, Any], detections: list[dict[str, Any]]
) -> dict[str, Any] | None:
    selected = report.get("selected")
    if isinstance(selected, dict):
        result = dict(selected)
        rank = result.get("detection_rank")
        if isinstance(rank, int) and 0 <= rank < len(detections):
            nested = detections[rank].get("_pnp")
            if isinstance(nested, dict):
                for field, value in nested.items():
                    result.setdefault(field, value)
        return result
    pnp = report.get("pnp")
    if isinstance(pnp, dict):
        return dict(pnp)
    return None


def selected_detection_order(
    selected: dict[str, Any] | None, detections: list[dict[str, Any]]
) -> int | None:
    if selected is None:
        return None
    rank = selected.get("detection_rank")
    if isinstance(rank, int) and 0 <= rank < len(detections):
        return rank
    key = identity_key(selected)
    matches = [
        detection["_order"]
        for detection in detections
        if identity_key(detection) == key
    ]
    return matches[0] if len(matches) == 1 else None


def selected_status(
    selected: dict[str, Any] | None,
    selected_order: int | None,
    detections: list[dict[str, Any]],
) -> dict[str, Any]:
    if selected is None:
        return {
            "status": "missing_selected_fields",
            "identity_count": 0,
            "valid": False,
            "key": None,
        }
    if "valid" not in selected:
        return {
            "status": "missing_selected_fields",
            "identity_count": 0,
            "valid": False,
            "key": None,
        }
    key = identity_key(selected)
    identity_count = (
        sum(identity_key(item) == key for item in detections)
        if key is not None
        else 0
    )
    valid = bool(selected.get("valid", False))
    if not valid:
        if not detections:
            status = "no_detection"
        elif key is None or identity_count == 0:
            status = "no_valid_selected"
        elif identity_count != 1:
            status = "ambiguous_identity"
        else:
            status = "invalid_pnp"
    elif key is None or identity_count == 0 or selected_order is None:
        status = "anomalous_valid_selected"
    elif identity_count != 1:
        status = "ambiguous_identity"
    else:
        status = "unique_valid"
    return {
        "status": status,
        "identity_count": identity_count,
        "valid": valid,
        "key": list(key) if key is not None else None,
    }


def associate_detections(
    reference: list[dict[str, Any]], candidate: list[dict[str, Any]]
) -> list[dict[str, Any]]:
    unmatched = set(range(len(candidate)))
    pairs = []
    for reference_item in reference:
        eligible = []
        for candidate_index in sorted(unmatched):
            candidate_item = candidate[candidate_index]
            if (
                candidate_item.get("class_id") != reference_item.get("class_id")
                or candidate_item.get("color_id") != reference_item.get("color_id")
            ):
                continue
            overlap = iou(reference_item, candidate_item)
            if overlap > 0:
                eligible.append((overlap, candidate_index))
        if not eligible:
            continue
        overlap, candidate_index = max(
            eligible, key=lambda entry: (entry[0], -entry[1])
        )
        unmatched.remove(candidate_index)
        pairs.append(
            {
                "reference_order": reference_item["_order"],
                "candidate_order": candidate[candidate_index]["_order"],
                "reference": reference_item,
                "candidate": candidate[candidate_index],
                "iou": overlap,
            }
        )
    return pairs


def keypoint_metrics(
    reference: dict[str, Any], candidate: dict[str, Any]
) -> dict[str, Any]:
    single_coordinate = []
    euclidean = []
    for reference_point, candidate_point in zip(
        reference["points"], candidate["points"]
    ):
        dx = float(candidate_point[0]) - float(reference_point[0])
        dy = float(candidate_point[1]) - float(reference_point[1])
        single_coordinate.extend((abs(dx), abs(dy)))
        euclidean.append(math.hypot(dx, dy))
    return {
        "single_coordinate_abs_px": single_coordinate,
        "single_coordinate_max_abs_px": max(single_coordinate),
        "euclidean_px": euclidean,
        "euclidean_rms_px": math.sqrt(
            sum(value * value for value in euclidean) / len(euclidean)
        ),
        "euclidean_p50_px": float(np.percentile(euclidean, 50)),
        "euclidean_p95_px": float(np.percentile(euclidean, 95)),
        "euclidean_max_px": max(euclidean),
    }


def translation_pnp_metrics(
    reference: dict[str, Any] | None, candidate: dict[str, Any] | None
) -> dict[str, Any] | None:
    if not reference or not candidate:
        return None
    if not bool(reference.get("valid", False)) or not bool(
        candidate.get("valid", False)
    ):
        return None
    reference_tvec = reference.get("tvec_camera_m") or reference.get(
        "position_camera_m"
    )
    candidate_tvec = candidate.get("tvec_camera_m") or candidate.get(
        "position_camera_m"
    )
    if reference_tvec is None or candidate_tvec is None:
        return None
    reference_array = np.asarray(reference_tvec, dtype=np.float64)
    candidate_array = np.asarray(candidate_tvec, dtype=np.float64)
    if reference_array.shape != (3,) or candidate_array.shape != (3,):
        return None
    if not np.all(np.isfinite(reference_array)) or not np.all(
        np.isfinite(candidate_array)
    ):
        return None
    delta = candidate_array - reference_array
    reference_range = float(np.linalg.norm(reference_array))
    candidate_range = float(np.linalg.norm(candidate_array))
    los_angle_deg = None
    if (
        reference_range > 0
        and candidate_range > 0
        and math.isfinite(reference_range)
        and math.isfinite(candidate_range)
    ):
        cross_norm = float(np.linalg.norm(np.cross(reference_array, candidate_array)))
        dot = float(np.dot(reference_array, candidate_array))
        los_angle_deg = math.degrees(math.atan2(cross_norm, dot))
    return {
        "tvec_norm_delta_m": float(np.linalg.norm(delta)),
        "xy_delta_m": float(math.hypot(delta[0], delta[1])),
        "depth_delta_m": float(abs(delta[2])),
        "reference_range_m": reference_range,
        "candidate_range_m": candidate_range,
        "los_angle_deg": los_angle_deg,
        "relative_range": (
            float(np.linalg.norm(delta) / reference_range)
            if reference_range > 0 and math.isfinite(reference_range)
            else None
        ),
        "reprojection_error_signed_delta_px": (
            float(candidate["reprojection_error_px"])
            - float(reference["reprojection_error_px"])
            if "reprojection_error_px" in candidate
            and "reprojection_error_px" in reference
            else None
        ),
        "reprojection_error_abs_delta_px": (
            abs(
                float(candidate["reprojection_error_px"])
                - float(reference["reprojection_error_px"])
            )
            if "reprojection_error_px" in candidate
            and "reprojection_error_px" in reference
            else None
        ),
    }


def so3_angle_rad(
    reference: list[list[float]] | None,
    candidate: list[list[float]] | None,
) -> float | None:
    if reference is None or candidate is None:
        return None
    reference_array = np.asarray(reference, dtype=np.float64)
    candidate_array = np.asarray(candidate, dtype=np.float64)
    if reference_array.shape != (3, 3) or candidate_array.shape != (3, 3):
        return None
    if not np.all(np.isfinite(reference_array)) or not np.all(
        np.isfinite(candidate_array)
    ):
        return None
    relative = reference_array.T @ candidate_array
    cosine = float(np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0))
    return math.acos(cosine)


def pnp_metrics(
    reference: dict[str, Any], candidate: dict[str, Any]
) -> dict[str, Any] | None:
    translation = translation_pnp_metrics(reference, candidate)
    if translation is None:
        return None
    angle = so3_angle_rad(
        reference.get("rotation_camera_from_object"),
        candidate.get("rotation_camera_from_object"),
    )
    translation["rotation_so3_rad"] = angle
    translation["rotation_so3_deg"] = (
        math.degrees(angle) if angle is not None else None
    )
    translation["rotation_available"] = angle is not None
    return translation


def load_tensor(path: Path) -> np.ndarray:
    if path.suffix == ".npz":
        with np.load(path) as data:
            key = next(iter(data.files))
            value = data[key]
    else:
        value = np.fromfile(path, dtype="<f4")
    array = np.asarray(value, dtype=np.float32)
    if array.size != RAW_FLOAT_COUNT:
        raise RuntimeError(
            f"tensor {path} has {array.size} float32 values, expected {RAW_FLOAT_COUNT}"
        )
    return array.reshape(FEATURES, CANDIDATES)


def tensor_group_metrics(
    reference: np.ndarray, candidate: np.ndarray
) -> dict[str, Any]:
    result = {}
    for name, (begin, end) in FEATURE_GROUPS.items():
        difference = np.abs(
            candidate[begin:end].astype(np.float64)
            - reference[begin:end].astype(np.float64)
        )
        values = difference.reshape(-1)
        finite = np.isfinite(values)
        finite_values = values[finite]
        result[name] = {
            "feature_rows": [begin, end],
            "value_count": int(values.size),
            "nonfinite_count": int(values.size - finite_values.size),
            "mean_abs_diff": (
                float(np.mean(finite_values)) if finite_values.size else None
            ),
            "p99_abs_diff": (
                float(np.percentile(finite_values, 99))
                if finite_values.size
                else None
            ),
            "max_abs_diff": (
                float(np.max(finite_values)) if finite_values.size else None
            ),
        }
    reference_bits = reference.reshape(-1).view(np.uint32)
    candidate_bits = candidate.reshape(-1).view(np.uint32)
    result["all"] = {
        "value_count": int(reference_bits.size),
        "bitwise_equal_count": int(np.count_nonzero(reference_bits == candidate_bits)),
        "bitwise_different_count": int(
            np.count_nonzero(reference_bits != candidate_bits)
        ),
    }
    return result


def compact_detection(detection: dict[str, Any]) -> dict[str, Any]:
    return {
        key: value
        for key, value in detection.items()
        if not key.startswith("_")
    }


def frame_outcome(
    reference_detections: list[dict[str, Any]],
    candidate_detections: list[dict[str, Any]],
    reference_selected: dict[str, Any] | None,
    candidate_selected: dict[str, Any] | None,
    reference_selected_status: dict[str, Any],
    candidate_selected_status: dict[str, Any],
    reference_selected_order: int | None,
    candidate_selected_order: int | None,
    pairs: list[dict[str, Any]],
) -> dict[str, Any]:
    reference_empty = not reference_detections
    candidate_empty = not candidate_detections
    reference_unique = reference_selected_status["status"] == "unique_valid"
    candidate_unique = candidate_selected_status["status"] == "unique_valid"
    reference_valid_field = bool(
        reference_selected and reference_selected.get("valid", False)
    )
    candidate_valid_field = bool(
        candidate_selected and candidate_selected.get("valid", False)
    )
    reference_invalid = reference_selected_status["status"] in {
        "invalid_pnp",
        "no_valid_selected",
    }
    candidate_invalid = candidate_selected_status["status"] in {
        "invalid_pnp",
        "no_valid_selected",
    }

    counts = {
        "both_no_target": (
            reference_empty
            and candidate_empty
            and reference_selected_status["status"] == "no_detection"
            and candidate_selected_status["status"] == "no_detection"
        ),
        "both_selected_valid": reference_valid_field and candidate_valid_field,
        "one_side_invalid": int(reference_invalid) + int(candidate_invalid) == 1,
        "both_invalid": reference_invalid and candidate_invalid,
        "ambiguous": any(
            status["status"] == "ambiguous_identity"
            for status in (reference_selected_status, candidate_selected_status)
        ),
        "same_associated_selected": False,
        "different_selected": False,
        "same_identity_association_unconfirmed": False,
        "one_side_no_target": (
            (
                reference_empty
                and reference_selected_status["status"] == "no_detection"
                and not candidate_empty
            )
            or (
                candidate_empty
                and candidate_selected_status["status"] == "no_detection"
                and not reference_empty
            )
        ),
        "both_missing_selected": (
            reference_selected is None
            and candidate_selected is None
            and not (reference_empty and candidate_empty)
        ),
        "anomalous": any(
            status["status"] == "anomalous_valid_selected"
            for status in (reference_selected_status, candidate_selected_status)
        ),
        "missing_selected_fields": any(
            status["status"] == "missing_selected_fields"
            for status in (reference_selected_status, candidate_selected_status)
        ),
    }

    if reference_unique and candidate_unique:
        reference_identity = identity_key(reference_selected)
        candidate_identity = identity_key(candidate_selected)
        if reference_identity != candidate_identity:
            outcome = "different_selected"
            counts["different_selected"] = True
        else:
            selected_pair = next(
                (
                    pair
                    for pair in pairs
                    if pair["reference_order"] == reference_selected_order
                    and pair["candidate_order"] == candidate_selected_order
                ),
                None,
            )
            if selected_pair is None:
                outcome = "same_identity_association_unconfirmed"
                counts["same_identity_association_unconfirmed"] = True
            else:
                outcome = "same_associated_selected"
                counts["same_associated_selected"] = True
    elif counts["ambiguous"]:
        outcome = "ambiguous_identity"
    elif counts["anomalous"]:
        outcome = "anomalous_selected"
    elif counts["missing_selected_fields"]:
        outcome = "missing_selected_fields"
    elif reference_empty and candidate_empty:
        outcome = "both_no_target"
    elif reference_empty or candidate_empty:
        outcome = "one_side_no_target"
    elif (
        reference_selected is None
        and candidate_selected is None
    ):
        outcome = "both_missing_selected"
    elif reference_invalid and candidate_invalid:
        outcome = "both_invalid"
    elif reference_invalid or candidate_invalid:
        outcome = "one_side_invalid"
    else:
        outcome = "other_unresolved"

    denominator = (
        counts["same_associated_selected"]
        + counts["different_selected"]
        + counts["same_identity_association_unconfirmed"]
    )
    return {
        "outcome": outcome,
        "counts": counts,
        "both_valid_unique_denominator": bool(denominator),
    }


class PnpAccumulator:
    def __init__(self) -> None:
        self.status_counts: Counter[str] = Counter()
        self.tvec: list[float] = []
        self.xy: list[float] = []
        self.depth: list[float] = []
        self.relative_range: list[float] = []
        self.reprojection_signed: list[float] = []
        self.reprojection_abs: list[float] = []
        self.rotation_degrees: list[float] = []
        self.los_degrees: list[float] = []

    def add_status(self, status: str) -> None:
        self.status_counts[status] += 1

    def add(self, metrics: dict[str, Any]) -> None:
        self.tvec.append(metrics["tvec_norm_delta_m"])
        self.xy.append(metrics["xy_delta_m"])
        self.depth.append(metrics["depth_delta_m"])
        if metrics["relative_range"] is not None:
            self.relative_range.append(metrics["relative_range"])
        if metrics["reprojection_error_signed_delta_px"] is not None:
            self.reprojection_signed.append(
                metrics["reprojection_error_signed_delta_px"]
            )
        if metrics["reprojection_error_abs_delta_px"] is not None:
            self.reprojection_abs.append(metrics["reprojection_error_abs_delta_px"])
        if metrics["rotation_so3_deg"] is not None:
            self.rotation_degrees.append(metrics["rotation_so3_deg"])
        if metrics.get("los_angle_deg") is not None:
            self.los_degrees.append(metrics["los_angle_deg"])

    def result(self) -> dict[str, Any]:
        return {
            "status_counts": dict(sorted(self.status_counts.items())),
            "valid_pair_count": len(self.tvec),
            "tvec_norm_delta_m": distribution(self.tvec),
            "xy_delta_m": distribution(self.xy),
            "depth_delta_m": distribution(self.depth),
            "relative_range": distribution(self.relative_range),
            "reprojection_error_signed_delta_px": distribution(
                self.reprojection_signed
            ),
            "reprojection_error_abs_delta_px": distribution(self.reprojection_abs),
            "rotation_so3_deg": distribution(self.rotation_degrees),
            "camera_los_angle_deg": distribution(self.los_degrees),
        }


class GroupAccumulator:
    def __init__(self) -> None:
        self.frame_count = 0
        self.incomplete_frame_count = 0
        self.outcomes: Counter[str] = Counter()
        self.category_counts: Counter[str] = Counter()
        self.reference_detection_count = 0
        self.candidate_detection_count = 0
        self.matched_detection_count = 0
        self.size_mismatch_count = 0
        self.unmatched_reference_count = 0
        self.unmatched_candidate_count = 0
        self.score_differences: list[float] = []
        self.keypoint_single: list[float] = []
        self.keypoint_euclidean: list[float] = []
        self.associated_pnp = PnpAccumulator()
        self.selected_pnp = PnpAccumulator()

    def add(self, frame: dict[str, Any]) -> None:
        self.frame_count += 1
        if frame.get("execution_status") != "complete":
            self.incomplete_frame_count += 1
        self.outcomes[frame["comparison"]["outcome"]] += 1
        for name, value in frame["comparison"]["counts"].items():
            if value:
                self.category_counts[name] += 1
        association = frame["association"]
        self.reference_detection_count += association["reference_detection_count"]
        self.candidate_detection_count += association["candidate_detection_count"]
        self.matched_detection_count += association["matched_detection_count"]
        self.size_mismatch_count += sum(
            bool(pair.get("size_mismatch", False)) for pair in association["pairs"]
        )
        self.unmatched_reference_count += association["unmatched_reference_count"]
        self.unmatched_candidate_count += association["unmatched_candidate_count"]
        for pair in association["pairs"]:
            self.score_differences.append(pair["score_abs_diff"])
            keypoints = pair["keypoint"]
            self.keypoint_single.extend(keypoints["single_coordinate_abs_px"])
            self.keypoint_euclidean.extend(keypoints["euclidean_px"])
            pair_pnp = pair.get("pnp", {"status": "missing"})
            self.associated_pnp.add_status(pair_pnp["status"])
            if pair_pnp["status"] == "matched":
                self.associated_pnp.add(pair_pnp)
        pnp = frame["pnp"]
        if pnp.get("status") == "matched":
            self.selected_pnp.add(pnp)
        self.selected_pnp.add_status(pnp["status"])

    def add_incomplete(self) -> None:
        self.frame_count += 1
        self.incomplete_frame_count += 1
        self.outcomes["incomplete_artifacts"] += 1

    def result(self) -> dict[str, Any]:
        same = self.category_counts["same_associated_selected"]
        different = self.category_counts["different_selected"]
        unconfirmed = self.category_counts["same_identity_association_unconfirmed"]
        conditioned = same + different + unconfirmed
        return {
            "frames": self.frame_count,
            "incomplete_frames": self.incomplete_frame_count,
            "selected_outcomes": {
                name: self.outcomes.get(name, 0) for name in OUTCOME_KEYS
            },
            "category_counts": {
                name: self.category_counts.get(name, 0) for name in CATEGORY_KEYS
            },
            "selected_target_match_over_all_frames": same,
            "selected_target_match_rate_over_all_frames": (
                same / self.frame_count if self.frame_count else None
            ),
            "both_valid_unique_denominator": conditioned,
            "selected_target_match_rate_when_both_valid_unique": (
                same / conditioned if conditioned else None
            ),
            "association": {
                "reference_detection_count": self.reference_detection_count,
                "candidate_detection_count": self.candidate_detection_count,
                "matched_detection_count": self.matched_detection_count,
                "unmatched_reference_count": self.unmatched_reference_count,
                "unmatched_candidate_count": self.unmatched_candidate_count,
                "size_mismatch_count": self.size_mismatch_count,
            },
            "score_abs_diff": distribution(self.score_differences),
            "keypoint_single_coordinate_abs_px": distribution(self.keypoint_single),
            "keypoint_euclidean_px": {
                **distribution(self.keypoint_euclidean),
                "rms": (
                    float(
                        math.sqrt(
                            np.mean(
                                np.square(
                                    np.asarray(self.keypoint_euclidean, dtype=np.float64)
                                )
                            )
                        )
                    )
                    if self.keypoint_euclidean
                    else None
                ),
            },
            "pnp": {
                "associated_all": self.associated_pnp.result(),
                "selected_associated": self.selected_pnp.result(),
            },
        }


def legacy_identity(selected: dict[str, Any] | None) -> list[int] | None:
    if selected is None or not bool(selected.get("valid", False)):
        return None
    return [int(selected[field]) for field in IDENTITY_FIELDS]


def score_frame(
    frame_manifest: dict[str, Any],
    reference_report: dict[str, Any],
    candidate_report: dict[str, Any],
    reference_tensor_path: Path | None,
    candidate_tensor_path: Path | None,
) -> dict[str, Any]:
    reference_detections = prepare_detections(reference_report)
    candidate_detections = prepare_detections(candidate_report)
    reference_selected = selected_object(reference_report, reference_detections)
    candidate_selected = selected_object(candidate_report, candidate_detections)
    reference_selected_order = selected_detection_order(
        reference_selected, reference_detections
    )
    candidate_selected_order = selected_detection_order(
        candidate_selected, candidate_detections
    )
    reference_status = selected_status(
        reference_selected, reference_selected_order, reference_detections
    )
    candidate_status = selected_status(
        candidate_selected, candidate_selected_order, candidate_detections
    )
    pairs = associate_detections(reference_detections, candidate_detections)
    outcome = frame_outcome(
        reference_detections,
        candidate_detections,
        reference_selected,
        candidate_selected,
        reference_status,
        candidate_status,
        reference_selected_order,
        candidate_selected_order,
        pairs,
    )

    serialized_pairs = []
    for pair in pairs:
        keypoints = keypoint_metrics(pair["reference"], pair["candidate"])
        pair_pnp_reference = pair["reference"].get("_pnp")
        pair_pnp_candidate = pair["candidate"].get("_pnp")
        pair_pnp_metrics = pnp_metrics(
            pair_pnp_reference, pair_pnp_candidate
        ) if isinstance(pair_pnp_reference, dict) and isinstance(
            pair_pnp_candidate, dict
        ) else None
        if pair_pnp_metrics is not None:
            pair_pnp_status = "matched"
            pair_pnp = pair_pnp_metrics
        elif not isinstance(pair_pnp_reference, dict) or not isinstance(
            pair_pnp_candidate, dict
        ):
            pair_pnp_status = "missing"
            pair_pnp = {}
        elif not bool(pair_pnp_reference.get("valid", False)) and not bool(
            pair_pnp_candidate.get("valid", False)
        ):
            pair_pnp_status = "both_invalid"
            pair_pnp = {}
        else:
            pair_pnp_status = "one_side_invalid"
            pair_pnp = {}
        serialized_pairs.append(
            {
                "reference_order": pair["reference_order"],
                "candidate_order": pair["candidate_order"],
                "reference_candidate_index": pair["reference"].get("candidate_index"),
                "candidate_candidate_index": pair["candidate"].get(
                    "candidate_index"
                ),
                "reference_rank": pair["reference"].get("rank"),
                "candidate_rank": pair["candidate"].get("rank"),
                "class_id": int(pair["reference"]["class_id"]),
                "color_id": int(pair["reference"]["color_id"]),
                "reference_size": int(pair["reference"]["size"]),
                "candidate_size": int(pair["candidate"]["size"]),
                "size_mismatch": (
                    int(pair["reference"]["size"])
                    != int(pair["candidate"]["size"])
                ),
                "iou": pair["iou"],
                "score_reference": float(pair["reference"]["score"]),
                "score_candidate": float(pair["candidate"]["score"]),
                "score_abs_diff": abs(
                    float(pair["candidate"]["score"])
                    - float(pair["reference"]["score"])
                ),
                "keypoint": keypoints,
                "pnp": {
                    "status": pair_pnp_status,
                    **pair_pnp,
                },
            }
        )

    pnp_result: dict[str, Any] = {
        "status": "not_eligible",
        "rotation_source": (
            "diagnostic rotation_camera_from_object from a repeated IPPE solve "
            "using the same parameters, bit-checked against the production tvec, "
            "reprojection RMS, and corners; not a direct production API output"
        ),
    }
    if outcome["outcome"] == "same_associated_selected":
        metrics = pnp_metrics(reference_selected, candidate_selected)
        if metrics is None:
            pnp_result["status"] = "invalid_selected_pnp"
        else:
            pnp_result["status"] = "matched"
            pnp_result.update(metrics)

    tensor_metrics = None
    if reference_tensor_path is not None and candidate_tensor_path is not None:
        reference_tensor = load_tensor(reference_tensor_path)
        candidate_tensor = load_tensor(candidate_tensor_path)
        tensor_metrics = tensor_group_metrics(reference_tensor, candidate_tensor)

    return {
        "frame": frame_manifest["frame"],
        "group_flags": frame_manifest["group_flags"],
        "input": {
            "rgb_sha256": frame_manifest["rgb_sha256"],
            "f32_tensor_sha256": frame_manifest["f32_tensor_sha256"],
        },
        "reference": {
            "decode_ok": bool(reference_report.get("decode_ok")),
            "decode_error": reference_report.get("decode_error"),
            "selected_field_present": "selected" in reference_report,
            "raw_selected": reference_report.get("selected"),
            "selected": reference_selected,
            "selected_detection_order": reference_selected_order,
            "selected_status": reference_status,
            "detections": [
                compact_detection(detection) for detection in reference_detections
            ],
        },
        "candidate": {
            "decode_ok": bool(candidate_report.get("decode_ok")),
            "decode_error": candidate_report.get("decode_error"),
            "selected_field_present": "selected" in candidate_report,
            "raw_selected": candidate_report.get("selected"),
            "selected": candidate_selected,
            "selected_detection_order": candidate_selected_order,
            "selected_status": candidate_status,
            "detections": [
                compact_detection(detection) for detection in candidate_detections
            ],
        },
        "legacy_selected_identity": {
            "reference": legacy_identity(reference_selected),
            "candidate": legacy_identity(candidate_selected),
            "same": legacy_identity(reference_selected)
            == legacy_identity(candidate_selected),
        },
        "association": {
            "reference_detection_count": len(reference_detections),
            "candidate_detection_count": len(candidate_detections),
            "matched_detection_count": len(pairs),
            "unmatched_reference_count": len(reference_detections) - len(pairs),
            "unmatched_candidate_count": len(candidate_detections) - len(pairs),
            "pairs": serialized_pairs,
        },
        "comparison": outcome,
        "pnp": pnp_result,
        "tensor_fidelity": tensor_metrics,
        "absolute_precision_claim": False,
    }


def find_file(directory: Path, frame: int, suffixes: tuple[str, ...]) -> Path | None:
    for suffix in suffixes:
        path = directory / f"frame_{frame:06d}{suffix}"
        if path.is_file():
            return path
    return None


def write_jsonl(path: Path, records: Iterable[dict[str, Any]]) -> None:
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        for record in records:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")


def validate_manifest(manifest: dict[str, Any]) -> Counter[str]:
    if manifest.get("frame_count") != 1684:
        raise RuntimeError("manifest frame_count must be 1684")
    frames = manifest.get("frames")
    if not isinstance(frames, list) or len(frames) != 1684:
        raise RuntimeError("manifest must contain exactly 1684 frame records")
    indices = [row.get("frame") for row in frames if isinstance(row, dict)]
    if len(indices) != 1684 or len(set(indices)) != 1684:
        raise RuntimeError("manifest frame indices must be 1684 unique integers")
    if indices != list(range(1684)):
        raise RuntimeError("manifest frame indices must be exactly 0..1683 in order")

    counts: Counter[str] = Counter()
    expected_flags = set(GROUP_EXPECTED_COUNTS)
    for row in frames:
        flags = row.get("group_flags")
        if not isinstance(flags, dict):
            raise RuntimeError(f"frame {row['frame']} has no group_flags object")
        if set(flags) != expected_flags:
            raise RuntimeError(
                f"frame {row['frame']} has group flags {sorted(flags)}, "
                f"expected {sorted(expected_flags)}"
            )
        if any(type(flags[name]) is not bool for name in expected_flags):
            raise RuntimeError(f"frame {row['frame']} has a non-boolean group flag")
        remainder_name = "remainder_not_in_known_subsets"
        known_true = any(
            flags[name] for name in expected_flags if name != remainder_name
        )
        if flags[remainder_name] != (not known_true):
            raise RuntimeError(
                f"frame {row['frame']} remainder flag disagrees with known subsets"
            )
        for name in expected_flags:
            if row.get(name) != flags[name]:
                raise RuntimeError(
                    f"frame {row['frame']} duplicate flag {name} is inconsistent"
                )
            if flags[name]:
                counts[name] += 1

    actual = {name: counts[name] for name in GROUP_EXPECTED_COUNTS}
    if actual != GROUP_EXPECTED_COUNTS:
        raise RuntimeError(
            f"manifest group counts {actual} != expected {GROUP_EXPECTED_COUNTS}"
        )
    if sum(actual.values()) != 1684:
        raise RuntimeError("current known subsets must be disjoint and cover 1684 frames")
    return counts


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--results-root", type=Path, required=True)
    parser.add_argument("--reference-label", default="baseline_bf16")
    parser.add_argument("--candidate-label", default="candidate_c_strategy1")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--only-group",
        choices=(
            "calibration",
            "fixed7",
            "development14",
            "prior_evaluation14",
            "new_evaluation14",
            "remainder_not_in_known_subsets",
        ),
        help="score one frozen group; omit to score all 1684 frames",
    )
    args = parser.parse_args()

    manifest_path = args.manifest.resolve()
    manifest = read_json(manifest_path)
    manifest_counts = validate_manifest(manifest)
    reference_dir = args.results_root / args.reference_label
    candidate_dir = args.results_root / args.candidate_label
    args.output_dir.mkdir(parents=True, exist_ok=True)
    frame_output_dir = args.output_dir / "frames"
    frame_output_dir.mkdir(parents=True, exist_ok=True)

    groups = {
        "calibration": GroupAccumulator(),
        "fixed7": GroupAccumulator(),
        "development14": GroupAccumulator(),
        "prior_evaluation14": GroupAccumulator(),
        "new_evaluation14": GroupAccumulator(),
        "remainder_not_in_known_subsets": GroupAccumulator(),
        "all_frames": GroupAccumulator(),
    }
    selected_records = []
    detection_records = []
    raw_records = []
    missing = Counter()
    failed = Counter()
    missing_records = []
    failed_records = []
    result_frames = []
    fixed7_legacy = {}
    request_expected = Counter()
    request_scored = Counter()
    request_complete = Counter()
    requested_frames = []

    for frame_manifest in manifest["frames"]:
        frame = int(frame_manifest["frame"])
        if args.only_group and not frame_manifest["group_flags"][args.only_group]:
            continue
        requested_frames.append(frame)
        request_expected["all_frames"] += 1
        for group in GROUP_EXPECTED_COUNTS:
            if frame_manifest["group_flags"][group]:
                request_expected[group] += 1
        reference_json = find_file(reference_dir, frame, (".helper.json", ".json"))
        candidate_json = find_file(candidate_dir, frame, (".helper.json", ".json"))
        reference_tensor = find_file(reference_dir, frame, (".raw.bin", ".bin", ".npz"))
        candidate_tensor = find_file(candidate_dir, frame, (".raw.bin", ".bin", ".npz"))
        absent = []
        if reference_json is None:
            missing["reference_json"] += 1
            absent.append("reference_json")
        if candidate_json is None:
            missing["candidate_json"] += 1
            absent.append("candidate_json")
        if reference_tensor is None:
            missing["reference_tensor"] += 1
            absent.append("reference_tensor")
        if candidate_tensor is None:
            missing["candidate_tensor"] += 1
            absent.append("candidate_tensor")
        if absent:
            missing_records.append(
                {
                    "frame": frame,
                    "group_flags": frame_manifest["group_flags"],
                    "manifest_record": frame_manifest,
                    "missing": absent,
                }
            )
        if reference_json is None or candidate_json is None:
            failure = {
                "frame": frame,
                "group_flags": frame_manifest["group_flags"],
                "manifest_record": frame_manifest,
                "status": "not_scored",
                "missing": absent,
            }
            write_json(
                args.output_dir / "failures" / f"frame_{frame:06d}.json",
                failure,
            )
            failed["missing_required_json"] += 1
            for group, accumulator in groups.items():
                if group == "all_frames" or frame_manifest["group_flags"][group]:
                    accumulator.add_incomplete()
            continue
        try:
            frame_result = score_frame(
                frame_manifest,
                read_json(reference_json),
                read_json(candidate_json),
                reference_tensor,
                candidate_tensor,
            )
        except Exception as error:
            failed_records.append(
                {
                    "frame": frame,
                    "group_flags": frame_manifest["group_flags"],
                    "manifest_record": frame_manifest,
                    "status": "failed",
                    "error": f"{type(error).__name__}: {error}",
                    "missing": absent,
                }
            )
            write_json(
                args.output_dir / "failures" / f"frame_{frame:06d}.json",
                failed_records[-1],
            )
            failed["scoring_exception"] += 1
            for group, accumulator in groups.items():
                if group == "all_frames" or frame_manifest["group_flags"][group]:
                    accumulator.add_incomplete()
            continue
        frame_result["execution_status"] = "incomplete" if absent else "complete"
        frame_result["missing_artifacts"] = absent
        write_json(frame_output_dir / f"frame_{frame:06d}.json", frame_result)
        result_frames.append(frame_result)
        request_scored["all_frames"] += 1
        if not absent:
            request_complete["all_frames"] += 1
        for group, accumulator in groups.items():
            if group == "all_frames" or frame_manifest["group_flags"][group]:
                accumulator.add(frame_result)
        for group in GROUP_EXPECTED_COUNTS:
            if frame_manifest["group_flags"][group]:
                request_scored[group] += 1
                if not absent:
                    request_complete[group] += 1
        selected_records.append(
            {
                "frame": frame,
                "group_flags": frame_manifest["group_flags"],
                "outcome": frame_result["comparison"]["outcome"],
                "category_counts": frame_result["comparison"]["counts"],
                "reference_status": frame_result["reference"]["selected_status"],
                "candidate_status": frame_result["candidate"]["selected_status"],
                "reference_selected": frame_result["reference"]["selected"],
                "candidate_selected": frame_result["candidate"]["selected"],
                "legacy_selected_identity": frame_result[
                    "legacy_selected_identity"
                ],
                "pnp": frame_result["pnp"],
            }
        )
        for pair in frame_result["association"]["pairs"]:
            detection_records.append(
                {
                    "frame": frame,
                    "group_flags": frame_manifest["group_flags"],
                    **pair,
                }
            )
        if frame_result["tensor_fidelity"] is not None:
            raw_records.append(
                {
                    "frame": frame,
                    "group_flags": frame_manifest["group_flags"],
                    **frame_result["tensor_fidelity"],
                }
            )
        if frame in (842, 1100):
            fixed7_legacy[str(frame)] = {
                "reference": frame_result["legacy_selected_identity"]["reference"],
                "candidate": frame_result["legacy_selected_identity"]["candidate"],
                "same": frame_result["legacy_selected_identity"]["same"],
            }

    write_jsonl(args.output_dir / "selected-frames.jsonl", selected_records)
    write_jsonl(args.output_dir / "matched-detections.jsonl", detection_records)
    write_jsonl(args.output_dir / "raw-fidelity.jsonl", raw_records)
    write_jsonl(args.output_dir / "missing-results.jsonl", missing_records)
    write_jsonl(args.output_dir / "failed-results.jsonl", failed_records)

    coverage_groups = {}
    for group in (*GROUP_EXPECTED_COUNTS, "all_frames"):
        expected = request_expected[group]
        scored = request_scored[group]
        complete = request_complete[group]
        coverage_groups[group] = {
            "expected_frames": expected,
            "scored_frames": scored,
            "complete_frames": complete,
            "missing_or_incomplete_frames": expected - complete,
            "coverage_complete": expected == complete,
        }
    complete_run = (
        len(result_frames) == len(requested_frames)
        and not missing_records
        and not failed_records
    )

    aggregate = {
        "schema_version": 1,
        "status": "complete" if complete_run else "incomplete",
        "manifest": {
            "path": str(manifest_path),
            "sha256": sha256_file(manifest_path),
        },
        "results_root": str(args.results_root.resolve()),
        "reference_label": args.reference_label,
        "candidate_label": args.candidate_label,
        "only_group": args.only_group,
        "expected_frame_count": len(requested_frames),
        "scored_frame_count": len(result_frames),
        "complete_frame_count": request_complete["all_frames"],
        "missing_results": dict(sorted(missing.items())),
        "missing_frame_indices": [row["frame"] for row in missing_records],
        "missing_result_count": len(missing_records),
        "failed_results": dict(sorted(failed.items())),
        "failed_frame_count": len(failed_records),
        "failed_frame_indices": [row["frame"] for row in failed_records],
        "coverage": coverage_groups,
        "manifest_validation": {
            "frame_indices": "exact 0..1683, unique, ordered",
            "group_counts": dict(manifest_counts),
            "group_flags_valid": True,
        },
        "groups": {name: accumulator.result() for name, accumulator in groups.items()},
        "legacy_original_gate_context": {
            "scope": "fixed7 and development14 only; no deployment gate",
            "candidate_strategy1_critical_frames": fixed7_legacy,
            "historical_v2_gate_recomputation": (
                "not_evaluated because this run does not include a fresh v2 replay"
            ),
            "historical_original_c_result": {
                "model_sha256": "c86887e0852f0bcfd86975868409557c4ec80b69abf64cca40a362f9cb020113",
                "selection_receipt": (
                    "work/npu-aim-fps-20261102/quantization-target-shift/"
                    "candidate-c.selection-receipt.json"
                ),
                "all_five_gates_pass": True,
            },
        },
        "rotation_metadata": {
            "field": "rotation_camera_from_object",
            "metric": "SO(3) geodesic angle in degrees",
            "source": (
                "diagnostic R from a repeated IPPE solve using the same parameters "
                "and bit-checked against the production tvec, reprojection RMS, "
                "and corners"
            ),
            "production_api_output": False,
            "missing_policy": "count as unavailable; never infer rotation from rvec differences",
        },
        "precision_pass": None,
        "precision_status": "not_assessed",
        "absolute_gate": None,
        "absolute_accuracy_claim": False,
        "interpretation": (
            "All differences and agreements are relative to historical BF16. "
            "Positive-IoU associations and selected agreements are not physical ground truth."
        ),
    }
    write_json(args.output_dir / "aggregate.json", aggregate)
    print(json.dumps(aggregate, ensure_ascii=False, indent=2))
    if not complete_run:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
