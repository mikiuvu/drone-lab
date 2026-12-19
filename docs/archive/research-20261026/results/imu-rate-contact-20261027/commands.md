# 分析命令与依赖

以下命令重建三臂的离线分析路径。每条 WSL 调用使用参数数组经 `wsl.exe -d Ubuntu-22.04 --exec` 提交，不经过 bash 字符串包装；每个原生命令检查真实退出码。脚本只读取已存在的 ULog 和 probe，不启动仿真、不构建、不重采样。

## 路径与参数

| 项 | 值 |
|---|---|
| 仓库 | `D:\Robomaster code\drone` |
| 工具根 | `/mnt/d/Robomaster code/drone/work/uwb-free-validation-20261026/native-failsafe-review/imu-rate-validation-tools/tools` |
| ULog 解析 Python | `/mnt/d/Robomaster code/drone/work/uwb-free-validation-20261026/flight/tools/pyulog-venv/bin/python` |
| 窗口脚本 | `/mnt/d/Robomaster code/drone/work/uwb-free-validation-20261026/native-failsafe-review/imu-rate-trials-after-npu-commit/window_residual_analysis.py` |

两个阶段的 `window_residual_analysis.py` 副本逐字节相同，SHA-256 为 `2fca66698d425d105992a689604e930ce167f5bc556be24901ebc38c89157b31`。该版本只在首末端点一致、连续、长度一致且区间全部有限时把 `covers_request` 置为真；缺口、重复或非有限区间会保留为 `inconclusive`。

| 臂 | period (us) | impact (us) | probe | ULog |
|---|---:|---:|---|---|
| `250-original` | 4000 | 20722000 | `.../imu-rate-trials/arms/250-original/logs/wsl-local/impulse-probe.jsonl` | `.../run_20261027_031851/px4_0/log/2026-10-26/19_19_10.ulg` |
| `1000-original` | 1000 | 20984000 | `.../imu-rate-trials-after-npu-commit/arms/1000-original/logs/wsl-local/impulse-probe.jsonl` | `.../run_20261027_032723/px4_0/log/2026-10-26/19_27_36.ulg` |
| `1000-equal-density` | 1000 | 21766000 | `.../imu-rate-trials-after-npu-commit/arms/1000-equal-density/logs/wsl-local/impulse-probe.jsonl` | `.../run_20261027_033428/px4_0/log/2026-10-26/19_34_42.ulg` |

省略号路径均以 `D:\Robomaster code\drone\work\uwb-free-validation-20261026\native-failsafe-review` 或 `simulation\runtime` 为根；完整原始路径、大小和 SHA 见 `evidence/manifest.json`。

`evidence/manifest.json` 记录的是采集时路径；三份原始 probe 和三份完整 probe gate 已归档并 Prune。下列读取 `<PROBE>` 或完整 gate 的复核前，先恢复归档并核对 manifest 的 SHA/bytes：

```powershell
$ErrorActionPreference = 'Stop'
$repo = 'D:\Robomaster code\drone'
$receipt = Join-Path $repo '.ai-archive\20261027-044501-e00498c0.json'
$restore = & 'C:\Users\liu\.codex\tools\ai-archive\Invoke-AiArchive.ps1' -Action restore -Receipt $receipt
$restore
```

下文 `<OUT>` 是本次复核新建的空输出目录。它不能指向任一臂原 `analysis/`、原始 `logs/` 或报告 `evidence/`；原始 probe、gate、window 和 native JSON 只读。每个臂和复核轮次使用唯一 `<RUN_ID>`，先执行下列目录门；目标已存在任何文件或目录时立即拒绝，不能用已有目录承接新输出。

```powershell
$ErrorActionPreference = 'Stop'
$reviewWin = 'D:\Robomaster code\drone\work\uwb-free-validation-20261026\return-flow-review\imu-window-audit\review-outputs\<ARM>-<RUN_ID>'
if (Test-Path -LiteralPath $reviewWin) { throw "review output already exists: $reviewWin" }
$null = [System.IO.Directory]::CreateDirectory($reviewWin)
$outWsl = '/mnt/d/Robomaster code/drone/work/uwb-free-validation-20261026/return-flow-review/imu-window-audit/review-outputs/<ARM>-<RUN_ID>'
```

下列命令中的 `<OUT>` 即上一步创建的 `$outWsl`。`1000-original` 的 ULog topic 在分析窗内呈 8 个原生分段，滚动 100 ms 统计使用其中 24988 条 1 ms 区间，具体分段见该臂 `analysis/window.json` 的 `continuity` 和本报告说明。

## 探针门

```powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @('/usr/bin/python3', '<TOOLS>/analyze_probe_compat.py', '<PROBE>',
             '--expected-imu-period-us', '<PERIOD>',
             '--output', ($outWsl + '/probe-gate.json'))
wsl.exe -d Ubuntu-22.04 --exec @wslArgs
if ($LASTEXITCODE -ne 0) { throw "probe gate exit=$LASTEXITCODE" }
```

`<PERIOD>` 为 4000 或 1000。完整 gate 的输出为 5.6–22.6 MB，报告目录只保留字段摘要和原始 SHA/bytes。

## 单步与相位

```powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @('<PYULOG_PY>', '<TOOLS>/step_impulse_analysis.py', '<PROBE>',
             '--expected-imu-period-us', '<PERIOD>',
             '--event-start-us', '<IMPACT_MINUS_4000>',
             '--event-end-us', '<IMPACT_PLUS_8000>',
             '--output', ($outWsl + '/step.json'))
wsl.exe -d Ubuntu-22.04 --exec @wslArgs
if ($LASTEXITCODE -ne 0) { throw "step exit=$LASTEXITCODE" }
```

## 12 ms 与 100 ms 对齐窗

```powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @('<PYULOG_PY>', '<WINDOW_SCRIPT>', '<ULOG>', '<PROBE>',
             '--impact-us', '<IMPACT>', '--window-us', '100000',
             '--output', ($outWsl + '/window.json'))
wsl.exe -d Ubuntu-22.04 --exec @wslArgs
if ($LASTEXITCODE -ne 0) { throw "window exit=$LASTEXITCODE" }
```

`window.json` 的 `event.aligned.short_window` 和 `event.aligned.long_window` 给出本报告使用的 12 ms 与 100 ms 同端点累计。`requested` 组保留在原 JSON 中，只有状态 `ok` 的窗参与比较；`250-original` 的 requested 窗为 `inconclusive`，不替代 aligned 数据。

## 原生短窗与长窗

```powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @('<PYULOG_PY>', '<TOOLS>/ulog_native_window.py', '<ULOG>', '<PROBE>',
             '--center-us', '<IMPACT_PLUS_2000>', '--half-span-us', '6000',
             '--cumulative-start-us', '<IMPACT_MINUS_4000>',
             '--output', ($outWsl + '/native-short.json'))
wsl.exe -d Ubuntu-22.04 --exec @wslArgs
if ($LASTEXITCODE -ne 0) { throw "native short exit=$LASTEXITCODE" }

$wslArgs = @('<PYULOG_PY>', '<TOOLS>/ulog_native_window.py', '<ULOG>', '<PROBE>',
             '--center-us', '<IMPACT_PLUS_46000>', '--half-span-us', '50000',
             '--cumulative-start-us', '<IMPACT_MINUS_4000>',
             '--output', ($outWsl + '/native-long.json'))
wsl.exe -d Ubuntu-22.04 --exec @wslArgs
if ($LASTEXITCODE -ne 0) { throw "native long exit=$LASTEXITCODE" }
```

`native-short.json` / `native-long.json` 是 requested 端点的原生复核，不是 aligned 12/100 ms 的替代；报告主表从 `window.json` 读取 aligned 数值，并从 `native-*.json` 读取 `sensor_combined` 行数、`vehicle_imu` 行数和逐段端点。

## 工具 SHA

| 文件 | SHA-256 |
|---|---|
| `analyze_probe_compat.py` | `c854cccdb0b9c76b165ddc827dc3c30333b9c49504640af601acd3a4f2892e9c` |
| `step_impulse_analysis.py` | `926a7931df8a2035d73fc6077d0b74bc5468d5e5dae0941c653d57dd44786114` |
| `ulog_native_window.py` | `d410273018956389280360f40b5b5135d1ea429b66102939907723f698f43206` |
| `window_residual_analysis.py` | `2fca66698d425d105992a689604e930ce167f5bc556be24901ebc38c89157b31` |
| `prepare-probe-world.py` | `cd7820ff1dfd64f4a6a0a4011550e08906b25f7030fe52c1c1d4db40f103f07e` |

`prepare-probe-world.py` 用于派生 probe world；本报告不重新派生或改写模型。完整源文件的路径和 SHA 见 `evidence/manifest.json`。
