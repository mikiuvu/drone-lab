# Companion sensor configuration

The generated model uses the Gazebo x500 flight model or the standalone
generated_micro reference model. The micro model is physical and dynamic,
but its motor and airframe parameters are reference values and are not tuned
to DM-FC01.

## Generate models

Default structure sensing uses a 20 degree downward ToF pitch:

~~~text
python3 simulation/models/generate_sensor_models.py --dynamics micro
~~~

For takeoff bootstrap, generate a separate horizontal ToF variant:

~~~text
python3 simulation/models/generate_sensor_models.py \
  --dynamics micro \
  --output simulation/models/generated_micro_horizontal \
  --tof-pitch-down-deg 0
~~~

The output directory is part of the model identity. Do not overwrite a
running 20 degree model with the horizontal variant.

## Frames and pixels

World coordinates use ENU. Vehicle and sensor coordinates use FLU: +X is
forward, +Y is left, and +Z is up. ToF pitch is a positive rotation about +Y,
so 20 means the optical axis points downward. The three ToF yaw angles are
0, +120, and -120 degrees. The ToF origin is outside the micro body at:

~~~text
sensor 0: ( 0.055000,  0.000000, -0.017000) m
sensor 1: (-0.027500,  0.047631, -0.017000) m
sensor 2: (-0.027500, -0.047631, -0.017000) m
~~~

Each ToF stream is an 8x8 axial depth image with 45 degree horizontal and
vertical FOV. Indexing is row major. For row r and column c, the unit ray
in the sensor frame is proportional to:

~~~text
x = 1
y = (1 - 2*(c + 0.5)/8) * tan(22.5 degrees)
z = (1 - 2*(r + 0.5)/8) * tan(22.5 degrees)
~~~

The returned distance is the axial X distance, not the Euclidean ray length.
The RGB camera uses +X as its forward view. Convert FLU body coordinates to
the usual optical convention with:

~~~text
(x_optical, y_optical, z_optical) = (-y_body, -z_body, x_body)
~~~

## Runtime streams

Run the gateway with the repository runtime directory:

~~~text
/home/devcontainers/drone-sim/build-sensors/sensor_gateway \
  --runtime-dir "/mnt/d/Robomaster code/drone/simulation/runtime"
~~~

UDP observation ports are 16000 + vehicle. Depth callbacks convert and send
inside the transport callback, so the ToF UDP path is unchanged.

Color frames go through a per-vehicle latest-frame slot. The transport callback
copies the message, replaces that vehicle's pending frame and returns; a single
worker thread converts and publishes simulation/runtime/camera_i.ppm and
camera_i.json with atomic replacement. A newer frame replaces a pending frame
that the worker has not taken yet, so a slow disk can skip intermediate frames
but cannot grow a per-vehicle queue. `frame_seq` increments only for frames the
worker actually processes. The PPM header and the JSON both carry `frame_seq`
and `sim_time_us`; they are two separate replacements, so a reader must check
both identities and reject a pair whose identifiers differ. A failed write
leaves that file's previous content in place, which is why an interrupted
publish can pair a new PPM with an older JSON until the next frame.

## Camera pipeline regression test

`simulation/tests/test_sensor_gateway_camera_pipeline.py` blocks the first
large PPM write with a FIFO, publishes two more color frames, and checks that
depth observations keep arriving, the latest slot replaces the middle frame,
and the final PPM and JSON identities match. It needs `gz.transport13` and
`gz.msgs10` in the Python environment:

~~~powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @(
  '--exec', '/usr/bin/python3',
  '/mnt/d/Robomaster code/drone/simulation/tests/test_sensor_gateway_camera_pipeline.py',
  '--gateway', '/home/devcontainers/drone-sim/build-sensors/sensor_gateway',
  '--root', '/home/devcontainers/drone-sim/work/camera-pipeline-regression-001'
)
& wsl.exe @wslArgs
$taskExit = $LASTEXITCODE
if ($taskExit -ne 0) { throw "camera pipeline regression exit $taskExit" }
~~~

`--root` is required, must not exist, and must be on a Linux filesystem
because the test creates a FIFO there. The test writes `fixture-report.json`
inside that directory and leaves the directory in place; pass `--report` to
place the report elsewhere. Exit status 0 means every check passed.

The height_assist record is a scalar ENU world Z assistance value
with source SIM_HEIGHT_ASSIST; it does not contain x, y, yaw, or velocity.

## Image timing diagnostics

Set both variables to record per-callback image timing; leave them unset for
normal runs:

~~~text
DRONE_RECORD_IMAGE_TIMING=1
DRONE_IMAGE_TIMING_PATH=/tmp/run_image_timing.log
~~~

The file is created exclusively (`fopen` mode `wx`): if the path already exists,
the diagnostic stays off and the gateway prints one notice. It never truncates,
overwrites, or appends to an existing file, so two runs cannot share one log.
Without `DRONE_IMAGE_TIMING_PATH` the diagnostic also stays off. Message flow
and UDP output are unchanged in both cases.

Each depth callback writes one line:

~~~text
tof veh=0 sen=1 hdr_sim_us=1783000 callback_seq=42 tid=9 ev=frame t_entry=... t_conv=... t_send0=... t_send1=... rc=1 reason=ok
~~~

Each processed color frame writes one line. The timestamps before the worker
takes the frame belong to the transport callback thread, the rest to the worker:

~~~text
cam veh=0 hdr_sim_us=1783000 callback_seq=42 frame_seq=42 tid=9 tid_worker=11 ev=frame t_entry=... t_copy=... t_submit=... t_deq=... t_conv0=... t_conv1=... t_ppm0=... t_ppm1=... t_json0=... t_json1=... slot_replaced=0 rc=1 reason=ok
~~~

`t_entry` is read at callback entry, `t_copy` after the message copy, and
`t_submit` after the frame is swapped into the slot. `t_deq` and every later
stage are read by the worker. `tid` identifies the callback thread and
`tid_worker` the worker thread. `slot_replaced` counts frames overwritten in
that vehicle's slot since the previous processed frame, and is the direct
evidence for a replacement. Frames overwritten in the slot or dropped at
shutdown never reach the worker and write no line, so their `callback_seq` is
skipped; the counter is assigned only to frames that enter a slot, and the
summary's `replaced_before_process` and `dropped_at_stop` count the frames
without lines. Conversion failures and processing exceptions still write a row
(`rc=0`, reason `convert_fail`, `exception` or `exception_unknown`) with every
stage after the failure left 0. `frame_seq` is 0 on those rows because no
complete frame was published.

`callback_seq` is a diagnostic counter per depth topic (vehicle and sensor).
It increments for every depth callback that writes a line, including early
exits and failures, and is 0 when the diagnostic is off. `frame_seq` is the
production camera sequence carried in the PPM and JSON metadata. `t_*` are
`std::chrono::steady_clock` microseconds on the WSL host, read at the stage
where they appear (entry, conversion and send for depth; entry, copy, submit,
dequeue, PPM and JSON writes for color), not when the line is written. Stages
that were not reached are 0. `hdr_sim_us` is the image header capture time in
simulation microseconds. Failures keep their own line with `reason` set to
`not_8x8`, `convert_fail`, `runtime_dir_fail`, `ppm_write_fail`,
`json_write_fail`, `exception`, `exception_unknown`, `send_fail` (a
precondition such as an invalid socket or address, no `sendto` attempted), or
`send_fail_errno=<n>` (the errno of a failed `sendto`).

The gateway does not subscribe to `/clock`, so it has no wall-to-simulation
mapping: `hdr_sim_us` (simulation) and `t_*` (steady clock) must not be
subtracted. Report the two cadences separately: the interval between
consecutive `t_entry` values and the interval between their `hdr_sim_us`
values, per topic. The two intervals differ by the simulation rate, which
changes during a run, so a difference between the cadences does not by itself
show that a delivery queue grows or drains. Without a synchronized mapping
this log neither gives an absolute capture-to-callback delay nor diagnoses
receive-queue backlog on its own.

With `DRONE_RECORD_TOF_INPUT=1` the runner takes three steady-clock timestamps
for each ToF datagram: `recv_wall_us` immediately after `recvfrom` returns,
`receive_wall_us` after the first JSON parse and the vehicle/stamp check
(`obs_rx`), and `submit_wall_us` after the full 64-cell decode and the
pending-queue submit. `processing_wall_us` stays at the fusion entry. The
same-clock differences mean:

- `t_send0` to `t_send1` brackets the gateway's `sendto` call, and
  `recv_wall_us` is a single read on the receiver's steady clock. Both
  processes share the same WSL host steady-clock time base, but the `sendto`
  return, the receiver's execution and the two clock reads are not
  coordinated: the receiver can run after `sendto` returns and before the
  sender reads `t_send1`. The paired difference is therefore bounded by
  `[recv_wall_us - t_send1, recv_wall_us - t_send0]`; the lower bound can be
  negative because of process scheduling and the order of the two clock reads,
  which is not time reversal, and it must not be clamped to 0. The bound still
  covers UDP transport, the kernel receive queue and receive-loop dispatch,
  which are not separated because the runner uses a plain `recvfrom` without
  `SO_TIMESTAMPNS`; it is not a network-only latency.
- `receive_wall_us - recv_wall_us`: first JSON parse and header check.
- `submit_wall_us - receive_wall_us`: kind dispatch, the second parse of the
  64-cell payload and the enqueue.
- `processing_wall_us - submit_wall_us`: wait in the latest-slot queue.

The latest slot holds at most one pending frame per direction. That bound
covers only the application slot; a backlog in the kernel receive queue or
delayed receive-loop turns is not excluded by it. With the switch off the
runner does not read the clock inside the receive call and writes none of the
extra fields. flow_input and height_input rows keep only the post-parse
`receive_wall_us`, so they cannot separate parse time from arrival.

The gateway log is held by a shared pointer captured in each subscription
callback, so the file stays open until the last in-flight callback releases
it; the close-time summary (`lines`, `write_failures`, `status=ok|incomplete`)
prints when that destructor runs. The gateway does not rely on
`Node::Unsubscribe` to wait for callbacks; the shared reference is the lifetime
mechanism. Normal runs are stopped by the process manager, which skips
destructors; per-line flushing is what keeps the evidence. A write failure
increments `write_failures`, prints one stderr notice, and does not throw,
change frame validity, or alter the UDP send path.

Stopping the color channel prints one summary line with `started`,
`completed`, `failed`, `replaced_before_process`, `dropped_at_stop` and
`rejected`, followed by a per-reason breakdown when `failed` is non-zero. Every
started frame ends as either completed or failed. Frames still pending at stop
are dropped and counted, never reported as published. A frame whose processing
throws is counted as `failed`, is not retried, and the worker continues with
later frames.

Enabled runs add one `snprintf`, one `fwrite`, and one `fflush` per image under
a short log mutex, with per-line flushing so a killed run keeps its evidence.
Treat enabled runs as observation-affected and do not compare them frame by
frame with runs that had the diagnostic off.
