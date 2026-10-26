# 邻机通信回放证据包

本包回放同一次仿真运行 `run_20261026_195953` 中车 3 的记录，在同一条冻结本机传感器流上运行两臂定位器：off 不投递邻机消息，on 通过生产序列化与解析函数投递同 run 邻机估计，并由生产控制探针消费。真值只用于离线误差评分。

回放窗从 reset 到首个 accepted static armor（`stop_line=48218`，测量时间戳 60.985 s，最后一条 trace 61.053 s）。真值评分窗为 0.021–61.053 s。

## 关键结果

| 指标 | off | on |
| --- | ---: | ---: |
| 本地输入 checksum（FNV-1a 64） | `859314fed1700b0c` | `859314fed1700b0c` |
| 定位状态记录比较数 | 19278 | 19278 |
| 定位状态记录差异数 | 0 | 0 |
| 回放与原始日志比较数（compared = ideal） | 37106 = 37106 | 37106 = 37106 |
| 精确字段差异数 | 0 | 0 |
| 加载邻机消息数 | 0 | 19329 |
| 投递 / 解析成功邻机消息数 | 0 / 0 | 13509 / 13509 |
| 邻机消息解析失败数 | 0 | 0 |
| 最终邻机缓存条目数 | 0 | 3 |
| 控制槽数 | 4504 | 4504 |
| 含新鲜邻机数据的控制槽 | 0 | 4439 |
| 触发避碰的控制槽 | 0 | 3125 |
| 真值评分样本数（0.021–61.053 s） | 4121 | 4121 |
| XY RMSE（m） | 0.036528 | 0.036528 |
| XY P95（m） | 0.052895 | 0.052895 |
| XY 最大误差（m） | 0.113936 | 0.113936 |
| yaw RMSE（°） | 4.1461 | 4.1461 |
| yaw P95 绝对误差（°） | 6.5006 | 6.5006 |
| yaw 最大绝对误差（°） | 7.2615 | 7.2615 |
| z RMSE（m） | 0.000685 | 0.000685 |
| z 最大绝对误差（m） | 0.043002 | 0.043002 |

两臂全部精度差 `on - off` 为 0。邻机估计经生产 `serialize`/`parse` 路径进入 peer cache，只由 `makeControlIntention` 读取并影响避碰控制，不进入本机 Estimator 融合；在固定本地输入下，定位输出不变，变化的是控制意图（on 臂 3125 个控制槽触发避碰）。

每臂发布 4504 条估计。0、1、2 ms 三条时间戳早于真值首行 21 ms，合计 383 条：以 0.021–61.053 s 窗运行的主评分将其排除（exit 0），从 0 s 起始的全前缀运行按 uncovered 排除（exit 4）。两次运行各自每臂评分同样的 4121 个样本，生成的 `pairs.csv` 字节一致。

原始 run 的 `team_status.json` 记录 `mission_phase=ABORTED`（车 0 不可恢复）。本包只覆盖上述回放窗，车 3 自身接触与返航未覆盖，不能作为任务完成、闭环收益或实物精度证据。

证据文件：[results/compare-r2.json](results/compare-r2.json)、[results/receipt-r2.json](results/receipt-r2.json)、[scoring/out/primary/summary.json](scoring/out/primary/summary.json)、[scoring/out/primary/pairs.csv](scoring/out/primary/pairs.csv)、[scoring/method.md](scoring/method.md)、[scoring/results.md](scoring/results.md)。

## 仿真输入条件

输入是该 run 的 Gazebo/PX4 仿真固定数据，不是实物测量：高度 `SIM_HEIGHT_ASSIST`（Gazebo 世界 z）、光流 `SIM_FLOW_MODULE` 50 Hz、IMU 250 Hz（PX4 `HIGHRES_IMU`/`ATTITUDE`）、ToF 8×8 15 Hz。估计器以地图出生点先验初始化：`map.json` 中车 3 的 spawn 为 `(-0.872382, -1.032375, 1.66)` m、yaw 0，初始协方差与 `spawn_prior_timeout_us=4000000` 记录在 `arms/*/replay_config.json`，这是已知先验，不是未知位姿的全局定位试验。表中 XY、yaw、z 误差是 ToF + IMU + 仿真光流 + 高度辅助融合输出的误差，不是单独 ToF 精度。约 3.65 cm 的 XY 误差和亚毫米级 z 误差属于该仿真条件，不代表实物精度。输入噪声参数和估计器设置在 `scoring/results.md` 与 `arms/*/replay_config.json`。

## 目录

- `harness/`、`tools/`、`driver/`、`build/`：回放 harness 源码、比较器、解压工具、实际执行驱动与编译器版本
- `arms/`：两臂 summary、回放配置、地面 reset 与邻机来源
- `traces/`：逐 tick 状态 trace 与回放/原始日志比较记录（gzip）
- `inputs/`：四个同 run 日志、地图、companion 配置与评测真值（gzip）
- `results/`：比较结果、receipt 与避碰正控制
- `scoring/`：评分源码、manifest、方法、结果、summary、pairs 与 receipt；`scoring/method.md`、`scoring/results.md` 为报告副本，manifest 同时记录其源文件 SHA-256 与派生副本 SHA-256
- `first-run/`：保留的首次 schema 门失败及其字节级复现
- `comparator-fixtures/`：比较器合成自检

本目录以原始字节存储，便于逐文件 SHA-256 核验；目录内 `.gitattributes` 只作用于本目录。

## 验证

在包目录运行：

```powershell
$ErrorActionPreference = 'Stop'
python verify-package.py
if ($LASTEXITCODE -ne 0) { throw "verify-package.py exit $LASTEXITCODE" }
```

验证器检查 manifest 中每个文件的大小与 SHA-256（含 `README.md`、`verify-package.py` 和 `.gitattributes`），拒绝未列出文件，检查每个 gzip 成员头部 `mtime=0`、`xfl=2`、`os=255`，并将解压结果与记录的原始 SHA-256 比对。

## 复现

`reproduce.ps1` 将包内两臂 trace 与真值解压到新的 `work/peer-comm-repro/<UTC 时间戳>-<随机后缀>` 目录，重跑状态比较与两个评分窗，并核对结果。输出目录已存在时拒绝执行；默认写入 `work/`，拒绝写包目录和 `docs/`。

```powershell
$ErrorActionPreference = 'Stop'
& pwsh -NoProfile -File (Join-Path $PWD 'reproduce.ps1')
if ($LASTEXITCODE -ne 0) { throw "reproduce.ps1 exit $LASTEXITCODE" }
```

脚本按以下顺序执行并在每步检查退出码：`git rev-parse`、`python --version`、三次 gzip 解压、`compare_arms.py`（要求 0）、主评分（要求 0）、全前缀评分（要求 4）、`check_reproduction.py`（要求 0）。全前缀运行从 0 s 起始，383 条样本早于真值首行而被判 uncovered，故 exit 4 是预期结果，脚本显式接受 4 并对其他返回码报错。生成的 `reproduction-check.json` 与 `reproduce-receipt.json` 记录每步 argv、真实退出码和核对结果。

`tools/gunzip_deterministic.py <member.gz> <output> <expected sha256>` 先核校验值再独占创建输出，目标已存在时拒绝覆盖。解压目标放在包外的 `work/` 目录；包目录内只保留 manifest 列出的文件。

`compare_arms.py <off_dir> <on_dir> <output.json>` 读取两臂目录中的 `state-trace.jsonl` 与 `summary.json`；`reproduce.ps1` 会在新的输出目录中生成这两个臂目录并完成调用。

回放二进制未打包。重建需要 `harness/comm_pairing.cpp` 和 companion 源码、头文件，其 SHA-256 列在 `MANIFEST.json` 的 `external_references`；地形文件留在仓库中，仅按 SHA-256 引用。本包复现不重编译 C++，只重跑存储 trace 的比较与评分。

## 限制

本包只验证同一 run、同一时间窗内 peer 通信 on/off 的定位不变性和同一批样本的离线真值误差，不测量闭环通信收益、PX4 时序、图像延迟、多机定位或其他 run。邻机投递为同 run 估计的理想回放：零延迟、无丢包，未测真实网络时序。真值不进入任一臂的估计或控制，评分在离线完成。
