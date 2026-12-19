# 四机 SITL 验收：陀螺仪 yaw 增量候选物理判定未通过

对 commit `a1a7645`（陀螺仪 yaw 增量隔离 PX4 航向参考变化）执行一次默认四机 SITL 验收，
未通过真值物理判定。

## 运行

`run_20261026_005735`，mission `team_contact`，4 机，Gazebo 刚体物理，map `rmuc_2027.json`，
220 sim s 上限。sim_seconds=143.488，flight_elapsed_s=139.02。四机完成接触
（`completed=[0,1,2,3]`）后于降落阶段超时：`phase=ABORTED`，
`reason=降落阶段超时，等待着地停机反馈`。

退出码：`bounded_trial=0`、`verify_shutdown=0`（`manager_stopped=true`、`alive=[]`）、
`pgrep=1`（无残留）、`collect=0`、`physical_validation=1`（源码约定 1 = 物理判定不通过）。

## 真值物理判定（XY 0.05 m / Z 0.035 m / truth age 0.2 s）

`passed=false`，`failures=[mission_not_complete, vehicle_0_truth_home_not_confirmed]`。
四机触压 301.6799 / 307.2031 / 306.3587 / 309.862 N 全部达标，无机间接触对
（`drone_contact_pair_samples=0`），无 `unrecoverable`。归位真值误差：

| 机 | XY 误差 m | Z 误差 m | truth age s | 判定 |
| --- | --- | --- | --- | --- |
| 0 | 0.095785 | 0.039991 | 0.027 | 不通过 |
| 1 | 0.017120 | 0.000999 | 0.027 | 通过 |
| 2 | 0.046128 | 0.000999 | 0.027 | 通过 |
| 3 | 0.018388 | 0.000995 | 0.027 | 通过 |

## 采集

raw 字节保留在 `work/landing-gyro-yaw-20261026/`：运行目录 `run_20261026_005735`
（33 文件，261707255 B）与 WSL PX4 目录 `wsl-px4/run_20261026_005735`（652 文件，128135473 B，
含 4 份 ULog），合计 685 文件 389842728 B，未复制进本目录。

`collect-manifest.json` 是采集脚本的复制清单，覆盖运行目录全部文件与 PX4 目录 20 个直接文件，
共 53 文件；`px4_N/etc` 与 `px4_N/test_data` 在源目录是符号链接目录，copytree 解引用后复制，
脚本的 `rglob` 不跟随符号链接，因此这 632 个文件不在该清单内。`raw-file-sha256.txt` 独立列出
保留字节的全部 685 文件（bytes + SHA-256）；`raw-verify.txt` 记录与原始源目录（`find -L`
解引用）的逐文件比对：`destination_files=685 source_files=685 missing=0 extra=0
sha256_mismatch=0 result=match`。

## 文件

- `as-run-evidence.txt`：commit、4 源码与二进制/地图 SHA-256、trial/verify/validation 命令与结果。
- `bounded_trial.json`、`team_status.json`：trial 报告与团队状态（`ABORTED` 及原因）。
- `team-physical-validation.json`：触压、归位误差与失败项。
- `logs/`：trial、verify_shutdown、pgrep、physical validation、collect 的原始 stdout/stderr 与 `exitcodes.txt`。
- `collect-manifest.json`、`raw-file-sha256.txt`、`raw-verify.txt`：raw 集合与逐字节校验记录。
- `scripts/`：`run-trial.ps1`、`wsl-capture.ps1`、`collect_run.py`、`verify-raw-bytes.ps1`。
- `manifest.json`：本目录逐文件 bytes 与 SHA-256，并引用 raw 的 work 路径与校验记录。
