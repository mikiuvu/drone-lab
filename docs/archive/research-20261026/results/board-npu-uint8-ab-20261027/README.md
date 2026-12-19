# 板端 NPU UINT8 输入 A/B 负载对比

2026-10-27 · 同 ELF、两模型文件回放对照 · 各 20 s

## 范围

检测链路在板端按固定帧回放运行：NPU 前处理 → 推理 → 输出复制 → 解码 → 选靶 PnP → world 投影，同时驱动三路 ToF、四车任务调度与记录姿态回放。这条视觉链产生本机目标观测，与独立定位估计器并发运行；world 投影结果不进入本机位置估计。

A 臂为基线 quantinput 模型 `infantry_v8n_cv181x_BF16_quantinput.cvimodel`（`dab544c5…`，model-A），B 臂为候选模型 `infantry_v8n_cv181x_BF16_dwconv_fusedid.cvimodel`（`cc601073…`，model-B）。B 模型的输入张量已核为 `images_raw`、fmt=uint8、qscale=1、zero_point=0、rgb-planar（`docs/research-20261026/results/board-npu-full-chain-20261027/README.md` 第 13 节）；A 的输入张量没有同等记录。本实验按两条已配置模型路径测量运行负载，未读取模型元数据，不据此推断两模型的内部精度差异。

两臂共用同一 ELF、同一 7 帧固定 PPM、同一 records 姿态、同一地形夹具与同一套 reference 内外参。两臂配置 105 行逐行比较，只有第 6 行 `model_path` 不同（[npu-vision-A.json](npu-vision-A.json)、[npu-vision-B.json](npu-vision-B.json)）。

地形夹具是 RMUC2026 时期的 raw `terrain_fixed.f32`，内外参为 `benchmark_reference_calibration` 参考标定。下述数字是该夹具上的计算负载，不表示当前 RMUC2027 场景的现场成本，也不作为实物定位精度。

## 运行条件

| 项 | 值 |
| --- | --- |
| 板端目录 | `/root/codex-bench/uint8-input-ab-20261026T210334Z` |
| 运行顺序 | 5 s 只读基线 → A 20 s → B 20 s，各一次 |
| 相机 / ToF | 24 Hz / 每路 15 Hz，`paced`，20 s 窗口 |
| 宿主观测超时 | 单臂 60 s，未触发（实测 20.99 s / 20.89 s） |
| 外部 ELF | `algorithm_load_test`，`02b9057c0ec6aacb029dc5e9291efda016c1826ca657435e96e41c3630ce38f8`，690 424 B |
| CVI runtime | `/usr/bin/lib/libcviruntime.so`，`805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f`，两臂 maps 均解析到该文件 |
| 模型 A / B | `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88`（7 664 408 B）/ `cc6010734f6c9d636671f75d9585f1ea9d4100d42e4fa405cf898af8af68adda`（7 730 328 B） |
| 地形 / 姿态 | `06a8d137e7f78831a339144f720cbb2b97404b2edbb3bb2ba1f9759a22920742`（4 460 508 B）/ `434676823c2793466884e1330b233e8a4c25a4d0d7e551d8a5795ac870e0e95f`（356 942 B） |
| 上传校验 | 18 个文件逐个 SHA-256 与字节数同 receipt 一致，板上复核通过（[upload-manifest.json](upload-manifest.json)、[receipt.json](receipt.json)） |
| 5 s 基线 | 整机 CPU busy 4.23%，MemAvailable ≥ 84 284 KiB，`thermal0` 最高 62.625 °C（[baseline.tsv](baseline.tsv)） |
| 板端标识 | boot_id `ba9d0ef2-8154-4b4e-bfaa-fa662bb9c73b`，始末一致；宿主时间 2026-10-27 05:04:41 → 05:05:47（UTC+08:00） |

LD_LIBRARY_PATH、线程数、帧数、传感器速率、帧目录、PPM 读取路径两臂相同；配置只替换 `model_path`。

上传前的本机副本在 `work\uwb-free-validation-20261026\board\full-chain-next\uint8-input-ab-next\20261026T210334Z\stage\`，18 个文件与该副本逐字节一致，这是本机侧的比对；`receipt.json` 的 `board_sha_verified` 是板端对同一 18 个文件各自计算的 SHA-256，属于另一组来源不同的校验，两者不互相替代。

## 真实退出状态

| 步骤 | exit | 情况 |
| --- | --- | --- |
| 首次 wrapper（bundled Python 3.12） | 1 | 入口 `import paramiko` 失败，未执行任何板端操作（[run.stderr.log](run.stderr.log)） |
| 第二次 wrapper（Python 3.13 + paramiko 5.0.0） | 1 | 两臂执行完成、receipt 写出（`ok=true`）后，组装对比结果时 `KeyError: 'A'` 退出（[run2.stderr.log](run2.stderr.log)），板端结果不受影响 |
| 独立汇总 `summarize_ab.py` | 0 | 由同一批原始 JSON 生成 [compare.json](compare.json) |
| 板端 A 进程 / 监控 | 0 / 0 | 自然结束于 20 s 窗口（[A.exit.txt](A.exit.txt)、[A.monitor.tsv](A.monitor.tsv)） |
| 板端 B 进程 / 监控 | 0 / 0 | 自然结束于 20 s 窗口（[B.exit.txt](B.exit.txt)、[B.monitor.tsv](B.monitor.tsv)） |

两臂 stderr 为空，`errors=0`、`error_reasons={}`，无 stale/future/failed 结果；测后无残留 `algorithm_load_test` 或 `monitor.sh` 进程。

## 结果

计数（polled 样本范围）：

| 指标 | A（基线 quantinput） | B（候选 uint8 输入） | 差 |
| --- | ---: | ---: | ---: |
| 吞吐（completed/s，polled/s） | 6.650 | 6.900 | +3.76% |
| polled / worker completed | 133 / 133 | 138 / 138 | +5 |
| worker submitted / accepted / rejected | 480 / 480 / 0 | 480 / 480 / 0 | 0 |
| pending 槽替换 / result 替换 | 345 / 0 | 340 / 0 | −5 |
| detected | 133 | 138 | +5 |
| decoded candidates | 383 | 400 | +17 |
| PnP 选择调用 / 有效 | 133 / 133 | 138 / 138 | +5 |
| world 投影调用 / 有效 | 133 / 133 | 138 / 138 | +5 |
| detected 无有效 PnP / 有效 PnP 无 world | 0 / 0 | 0 / 0 | 0 |
| PnP 有效按 class_id（class3 / class4） | 116 / 17 | 122 / 16 | +6 / −1 |
| 姿态快照（快照 / 有效 / 无效；80 ms 最近匹配） | 1000 / 480 / 0 | 1000 / 480 / 0 | 0 |

阶段耗时，单位 ms，样本为 polled 结果：

| 阶段 | A（基线 quantinput）mean | B（候选 uint8 输入）mean | 差 | A p50 / p95 / p99 / max | B p50 / p95 / p99 / max |
| --- | ---: | ---: | ---: | --- | --- |
| frame compute（整帧服务时间） | 149.83 | 144.03 | −3.87% | 140.64 / 183.17 / 189.48 / 208.96 | 137.18 / 187.24 / 189.84 / 194.15 |
| NPU 前处理 | 19.48 | 11.53 | −40.8% | 14.69 / 39.12 / 39.78 / 49.87 | 8.25 / 33.14 / 36.90 / 37.69 |
| NPU 推理 | 112.15 | 117.04 | +4.36% | 112.03 / 112.63 / 112.68 / 112.71 | 116.78 / 117.97 / 118.60 / 118.72 |
| 输出复制 | 0.531 | 0.534 | +0.7% | 0.520 / 0.562 / 0.598 / 0.751 | 0.522 / 0.585 / 0.607 / 0.625 |
| 解码 | 1.931 | 1.591 | −17.6% | 1.318 / 7.310 / 7.427 / 7.442 | 1.324 / 3.681 / 5.640 / 7.311 |
| 选靶 PnP | 2.743 | 2.017 | −26.5% | 1.509 / 7.500 / 9.661 / 12.563 | 1.424 / 6.411 / 7.645 / 12.146 |
| world 投影 | 0.0135 | 0.0131 | −3.0% | 0.0128 / 0.0134 / 0.0140 / 0.1008 | 0.0130 / 0.0134 / 0.0137 / 0.0139 |

原始 JSON 未记录 p90（值为 null），此处不列。

帧龄（polled 结果交付时的端到端帧龄）：

| 指标 | A | B |
| --- | ---: | ---: |
| mean | 176.84 ms | 169.93 ms |
| p50 / p95 / p99 / max | 180 / 210 / 220 / 250 ms | 170 / 220 / 230 / 240 ms |

资源（监控窗口 20.5 s，35 个采样）：

| 指标 | A | B |
| --- | ---: | ---: |
| 进程 CPU（getrusage，窗口占比） | 30.29% | 27.06% |
| 进程 CPU（外侧轮询采样） | 32.20%（6.60 s） | 29.22%（5.99 s） |
| 整机 CPU busy | 42.12% | 38.45% |
| VmHWM | 21 664 KiB | 21 368 KiB |
| statm RSS 峰值 | 16 876 KiB | 16 720 KiB |
| MemAvailable 最低 | 72 956 KiB | 72 956 KiB |
| thermal0 最高 | 67.169 °C | 68.917 °C |
| loadavg1 最高 | 3.42 | 3.65 |

## 判读

吞吐从 6.650 Hz 升到 6.900 Hz（+3.76%），两臂都远低于相机 24 fps 与 15 fps 要求，并且全部 polled 帧同时超出 15 fps 和 24 fps 的服务时间预算与帧龄预算（A 133/133，B 138/138）。本实验不构成截止时间达标结论。

B 候选臂的推理阶段更慢（112.15 → 117.04 ms，+4.36%），前处理与解码更快（−40.8% / −17.6%），整帧服务时间 149.83 → 144.03 ms。推理变慢与预处理变快的机制未在本实验内区分。

A、B 为顺序单次各一臂，B 臂热态更高（`thermal0` 最高：基线 62.6 °C，A 67.2 °C，B 68.9 °C），温度与执行顺序构成混淆。这些差值只描述本次测量，不支持模型优劣、精度或功耗结论。

class3 / class4 计数是夹具上 polled 结果的观测数量，不证明真实物理尺寸比例，也不构成检测或定位精度证据。既有 7 固定帧输出 bitwise 等价先验没有被本实验重做。

## 证据

文件索引（与原始产物逐字节一致；目录 `.gitattributes` 设为 `* -text`，按原样存储）：

| 文件 | 字节 | 内容 |
| --- | ---: | --- |
| [A.json](A.json) | 25 104 | A 臂原始输出 |
| [B.json](B.json) | 25 092 | B 臂原始输出 |
| [A.metrics.json](A.metrics.json) | 8 469 | A 臂计数/耗时/资源整理 |
| [B.metrics.json](B.metrics.json) | 8 447 | B 臂计数/耗时/资源整理 |
| [compare.json](compare.json) | 21 392 | A/B 对比、预算判定 |
| [receipt.json](receipt.json) | 24 241 | 上传/SHA/两臂执行/测后检查 |
| [verification.json](verification.json) | 3 328 | 复核记录：退出码、上传校验、脚本与证据 SHA |
| [baseline.tsv](baseline.tsv) | 845 | 5 s 只读基线 |
| [A.monitor.tsv](A.monitor.tsv) | 3 135 | A 臂 0.5 s 资源采样 |
| [B.monitor.tsv](B.monitor.tsv) | 3 140 | B 臂 0.5 s 资源采样 |
| [A.command.txt](A.command.txt) | 318 | A 臂实际命令 |
| [B.command.txt](B.command.txt) | 318 | B 臂实际命令 |
| [A.maps.txt](A.maps.txt) | 489 | A 臂 runtime 映射 |
| [B.maps.txt](B.maps.txt) | 489 | B 臂 runtime 映射 |
| [A.exit.txt](A.exit.txt) | 2 | A 臂进程退出码 |
| [B.exit.txt](B.exit.txt) | 2 | B 臂进程退出码 |
| [run.stderr.log](run.stderr.log) | 249 | 首次 wrapper 失败原因 |
| [run2.stderr.log](run2.stderr.log) | 335 | 第二次 wrapper 后处理失败原因 |
| [upload-manifest.json](upload-manifest.json) | 4 411 | 18 个上传文件清单 |
| [npu-vision-A.json](npu-vision-A.json) | 2 839 | A 臂配置 |
| [npu-vision-B.json](npu-vision-B.json) | 2 839 | B 臂配置 |
| [npu-vision-reference-source.json](npu-vision-reference-source.json) | 2 202 | 参考标定来源配置 |
| [frames-manifest.json](frames-manifest.json) | 2 931 | 7 帧清单与像素 SHA |
| [summarize_ab.py](summarize_ab.py) | 5 274 | 独立汇总脚本 |

以下原始产物按路径与 SHA 索引，不复制到本目录：

| 产物 | SHA-256 | 字节 |
| --- | --- | ---: |
| `run_ab.py`（执行脚本，含认证回退默认值，不发布） | `8662fa41ff880f0bedc7ea4e565a3f96508db7d59291027442b26edaebad726d` | 35 725 |
| `algorithm_load_test` | `02b9057c0ec6aacb029dc5e9291efda016c1826ca657435e96e41c3630ce38f8` | 690 424 |
| `model-A.cvimodel` | `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` | 7 664 408 |
| `model-B.cvimodel` | `cc6010734f6c9d636671f75d9585f1ea9d4100d42e4fa405cf898af8af68adda` | 7 730 328 |
| `terrain_fixed.f32` | `06a8d137e7f78831a339144f720cbb2b97404b2edbb3bb2ba1f9759a22920742` | 4 460 508 |
| `poses.json` | `434676823c2793466884e1330b233e8a4c25a4d0d7e551d8a5795ac870e0e95f` | 356 942 |
| `frames/frame_000006.ppm` | `dba75dfee0e06cac017e0815849728d8c66f73b160462e5c002a4da19aab2ef1` | 921 629 |
| `frames/frame_000300.ppm` | `3ab82383bef85eb90c7f69b63597d209540fefddb79ff5fc058db7e47e97b463` | 921 631 |
| `frames/frame_000700.ppm` | `74209a6e17ad73f2727fa7df014331b664d0063f548413603cb322b2556d9150` | 921 631 |
| `frames/frame_000842.ppm` | `142d622fed74d5a9861100c23de42baf4b35735d39dec5667c071d9ee3946f9d` | 921 631 |
| `frames/frame_001100.ppm` | `51a731a287d7d4dd6728b24915c829ce178cc9a2918c78ccc113b405073e2721` | 921 632 |
| `frames/frame_001400.ppm` | `9743932d8b73c4f9b6439d16ac93b16bec3b212dfcae670430a9d9558690c860` | 921 632 |
| `frames/frame_001600.ppm` | `684d92f8206cc6b8d9368ff2804f1451fe283c3221557dbe21bc6ef6860b44bb` | 921 632 |
| `A.stdout.txt` | `f6176387471ba64a99eae0e5d0577d2a30c9583f543c751ff14dafc9fc20768d` | 25 246 |
| `B.stdout.txt` | `2faee3f70a565bd4c9cf4783b1818be09ca2c69ba912a8dfe40579cf00037d9a` | 25 249 |

本机原始目录：`D:\Robomaster code\drone\work\uwb-free-validation-20261026\board\full-chain-next\uint8-input-ab-next\20261026T210334Z`（板端同一批文件在 `/root/codex-bench/uint8-input-ab-20261026T210334Z/`）。同目录 `stage/` 保存上传前副本，18 个文件已与本机副本逐字节核对；板端侧对应结果见 `receipt.json` 的 `board_sha_verified`。

`run_ab.py` 读取环境变量 `NANO_SSH_PASSWORD` 作为 SSH 口令并带回退默认值，未收录于本目录；复现时先设置该变量。

## 复现

```powershell
$ErrorActionPreference = 'Stop'
$python = 'C:\Users\liu\scoop\apps\python313\current\python.exe'
$workdir = 'D:\Robomaster code\drone\work\uwb-free-validation-20261026\board\full-chain-next\uint8-input-ab-next'
$newTag = '20261027T120000Z'
$env:NANO_SSH_PASSWORD = '<口令由运行者提供>'
Push-Location $workdir
try {
  $stderrPath = Join-Path $workdir "run-$newTag.stderr.log"
  & $python .\run_ab.py 'D:\Robomaster code\drone' ".\$newTag" $newTag 2> $stderrPath
  $runExit = $LASTEXITCODE
  if ($runExit -ne 0) {
    $stderrText = if (Test-Path -LiteralPath $stderrPath) {
      Get-Content -LiteralPath $stderrPath -Raw -Encoding UTF8
    } else { '' }
    $receiptPath = Join-Path $workdir "$newTag\receipt.json"
    $receiptOk = (Test-Path -LiteralPath $receiptPath) -and
      ((Get-Content -LiteralPath $receiptPath -Raw -Encoding UTF8 | ConvertFrom-Json).ok -eq $true)
    $armsComplete = ((Get-Content -LiteralPath (Join-Path $workdir "$newTag\A.exit.txt") -Raw -Encoding UTF8).Trim() -eq '0') -and
      ((Get-Content -LiteralPath (Join-Path $workdir "$newTag\B.exit.txt") -Raw -Encoding UTF8).Trim() -eq '0')
    $knownPostprocessFailure = ($runExit -eq 1) -and $stderrText.Contains("KeyError: 'A'") -and
      $receiptOk -and $armsComplete
    if (-not $knownPostprocessFailure) { throw "run_ab failed rc=$runExit" }
    Write-Warning "run_ab 退出 1：stderr 为 KeyError: 'A' 后处理失败，receipt ok=true 且两臂 exit 0"
  }
  $comparePath = Join-Path $workdir "$newTag\compare.json"
  if (Test-Path -LiteralPath $comparePath) { throw "compare.json 已存在，拒绝覆盖：$comparePath" }
  & $python .\summarize_ab.py ".\$newTag"
  if ($LASTEXITCODE -ne 0) { throw "summarize_ab exit $LASTEXITCODE" }
} finally {
  Pop-Location
}
```

`run_ab.py` 的对比组装段会以后处理异常结束。退出码 1 只有在 stderr 含 `KeyError: 'A'`、receipt `ok=true` 且两臂退出码为 0 时按已知失败继续，其余情况一律抛错。本次 wrapper 的 stderr 保留在 `work\uwb-free-validation-20261026\board\full-chain-next\uint8-input-ab-next\wrapper-stderr-20261027\run2.stderr.log`（SHA-256 `0e57188824cbb84e3303c9c791aaf48977df3b5103a1b55a0637be8f8ad46470`）。tag 需新建，脚本拒绝覆盖已有板端目录；`compare.json` 已存在时不再调用汇总，已有对比结果不被覆盖。
