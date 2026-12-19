# Candidate C strategy1 full-video fidelity contract

## Scope

Compare all `1684` frames of `armor_plates.mp4` at `640x480`, `24 fps`:

- reference: historical BF16 `dab544c5…`
- candidate: Candidate C strategy1 `60c11309…`
- path root: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\candidate-c-accuracy-acceptance`

All reported differences are relative to the BF16 reference. The run does not establish absolute aiming accuracy, true detections, true class/color labels, or a deployment precision pass.

## Frozen input

- Source video SHA-256: `a1e2f8ba8aeed2843bd5e6b6aa6f75aab7089eb061dc8baf0eee2c904c4e8c1d`.
- Decode library: `opencv-python 5.0.0`, FFMPEG backend.
- Decode order: sequential `VideoCapture.read()` for frame indices `0..1683`; no seeking or frame sampling.
- Canonical frame: RGB24 `HxWxC`, contiguous, exactly `640x480x3`, `921600` bytes.
- Network datum: RGB NCHW float32 `[1,3,480,640]`, bilinear resize, centered `640x480` letterbox with fill `124`, values divided by `255.0`.
- Stored data: lossless RGB24 frame files plus per-frame RGB and preprocessed float32 SHA-256 values. Full float32 tensors are regenerated from RGB and are not stored.

Machine-readable files:

- `protocol/full-video-protocol.json`
- `data/full-video-manifest.json`
- `data/freeze-receipt-v3.json`
- `data/frames/frame_XXXXXX.rgb`

The manifest records every frame and independent flags for:

- `calibration` (`64`)
- `fixed7` (`7`)
- `development14` (`14`)
- `prior_evaluation14` (`14`)
- `new_evaluation14` (`14`)
- `remainder_not_in_known_subsets` (`1571`)

Flags are not inferred from model output. `remainder_not_in_known_subsets` is true only when every named group flag is false. The five current named subsets are disjoint and cover `113` frames; the current remainder contains the other `1571` frames.

## Detection and association

- Preserve every post-decode detection after score/color/NMS filtering, order/rank, score, class, color, size, available grid/candidate index, four keypoints, bbox, and selected PnP.
- Score threshold is `0.5`; NMS IoU threshold is `0.2`.
- Pair detections with the same class and color and positive bbox IoU.
- Pair one-to-one. Reference detections are visited in order; each uses the unmatched candidate with maximum IoU. Equal IoU uses lower candidate order.
- Size is retained and reported as `reference_size`, `candidate_size`, and `size_mismatch`; it is not removed from the association record.
- Positive-IoU association is a reference-relative heuristic. Unmatched candidate detections are reported as reference-relative new/extra detections, not physical false positives; unmatched reference detections are not physical ground-truth misses.

## Selected identity and denominators

The selected key is `(class_id, color_id, size)`. Selected success requires:

1. the key occurs exactly once among all post-decode detections on each side after score/color/NMS filtering and before allowed-class and PnP selection;
2. both selected PnP results are valid;
3. both selected detections are the same positive-IoU one-to-one associated pair.

Every frame has one mutually exclusive outcome:

- `both_no_target`
- `one_side_no_target`
- `both_missing_selected`
- `ambiguous_identity`
- `both_invalid`
- `one_side_invalid`
- `same_associated_selected`
- `different_selected`
- `same_identity_association_unconfirmed`
- `other_unresolved`

`both_no_target` is never a selected-target match. The scorer reports both:

- selected matches divided by all frames in the group;
- selected matches divided by frames where both selected identities are valid and unique.

`both_no_target` remains in the all-frame denominator and is excluded from `both_valid_unique_denominator`.

## Continuous metrics

- Detection score: absolute difference for every associated pair; mean, p50, p95, max.
- Keypoint: all single-coordinate absolute differences using the original metric; Euclidean corner distance RMS, p50, p95, max in pixels.
- PnP at detection level: every one-to-one associated pair with both PnP results valid contributes to an `associated_all` summary.
- PnP at selection level: a separate `selected_associated` summary uses only `same_associated_selected`. Both summaries report norm tvec, XY norm, depth absolute difference, norm tvec divided by finite positive reference range, signed/absolute reprojection-error differences, and camera LOS angle difference.
- Camera LOS angle difference is `atan2(norm(t_ref × t_cand), dot(t_ref, t_cand))` in degrees. It is recorded only for the same associated target when both tvec norms are finite and greater than zero, with mean, p50, p95, and max. It describes aiming-direction difference and is separate from armor SO(3) orientation difference.
- Different selected objects are counted separately and are not included in PnP geometry errors.

`rotation_camera_from_object` is a diagnostic matrix from a repeated IPPE solve using the same parameters, bit-checked against the production tvec, reprojection RMS, and corners. It is not a direct production API output. Its SO(3) geodesic angle is reported when both matrices exist; missing rotation remains `unavailable` and is never replaced by an rvec component difference. Armor orientation difference is not camera LOS aiming-direction difference, and a large SO(3) difference does not by itself establish a large aiming-direction error.

## Fixed 14-frame reproduction

The pre-frozen `new_evaluation14` frames must be evaluated before the full clip:

`0, 26, 280, 320, 680, 720, 822, 862, 1080, 1120, 1380, 1420, 1580, 1620`

The scorer command is:

```powershell
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath 'D:\Robomaster code\drone\work\npu-aim-fps-20261102\candidate-c-accuracy-acceptance'
python scoring/score_full_video.py `
  --manifest data/full-video-manifest.json `
  --results-root board/sessions/<session>/runs `
  --only-group new_evaluation14 `
  --output-dir scoring/results-14
if ($LASTEXITCODE -ne 0) { throw "scorer failed: $LASTEXITCODE" }
```

The historical five selection gates remain scoped to the original fixed seven plus development fourteen and original Candidate C `c86887e0…`. They are not promoted into full-clip deployment gates. A fresh full-clip run without v2 records `not_evaluated` for the v2-relative gates; no historical v2 value is extrapolated to strategy1.

## Full clip

Omit `--only-group` after the 14-frame reproduction is accepted. The scorer walks manifest frames `0..1683`, records every group and denominator, and writes:

- `frames/frame_XXXXXX.json`: complete detections, selected records, association, PnP, and raw tensor metrics;
- `selected-frames.jsonl`: one selected-outcome record per frame;
- `matched-detections.jsonl`: every one-to-one association;
- `raw-fidelity.jsonl`: color/class/keypoint tensor differences per frame;
- `aggregate.json`: grouped and all-frame summaries.

Every requested frame remains in its group denominator. A missing helper JSON or raw tensor marks the run `incomplete`, preserves the complete manifest record and failure index, and returns exit code `2`; incomplete frames are never used to reduce a rate denominator.

No absolute tolerance or precision pass threshold is defined. `precision_pass` is `null`, `precision_status` is `not_assessed`, and `absolute_gate` is `null`.
