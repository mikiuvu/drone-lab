# 离线 SAH 地形重建

`terrain_sah_tool` 把 RMTMAP1 v1 紧凑地形（`.rmtmap`）的 BVH 换成 3 轴 16 bin SAH 重建结果，
写出同格式新地图与构建摘要。三角形 36 B 顶点位模式与每面 8 B 平行判定阈值逐字节搬运，只改变
记录顺序；叶子沿用 8，节点按前序编号。

## 构建

WSL Ubuntu-22.04（g++ 11.4）Release 构建，产物落在 `work/`。

```powershell
$ErrorActionPreference = 'Stop'
$repoRoot = 'D:\Robomaster code\drone'
$repo = '/mnt/d/Robomaster code/drone'
Set-Location -LiteralPath $repoRoot

wsl.exe -d Ubuntu-22.04 --cd $repo --exec cmake -S simulation/research -B work/terrain-sah-build -G Ninja -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw 'cmake configure failed' }

wsl.exe -d Ubuntu-22.04 --cd $repo --exec cmake --build work/terrain-sah-build --target terrain_sah_tool
if ($LASTEXITCODE -ne 0) { throw 'build failed' }
```

## 重建地图

输入是既有紧凑地图，输出写到不同路径。已存在的输出或摘要不会被覆盖，输入文件保持原样。
输入与结构校验都在写出之前完成，任何错误以非零状态返回。

```powershell
$ErrorActionPreference = 'Stop'
$repoRoot = 'D:\Robomaster code\drone'
$repo = '/mnt/d/Robomaster code/drone'
Set-Location -LiteralPath $repoRoot

$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$taskRootWin = Join-Path $repoRoot "work/terrain-sah-$stamp"
$taskRoot = "$repo/work/terrain-sah-$stamp"
$terrainInput = 'build/board-localization-20261024/terrain_rmuc2027.rmtmap'
$terrainOutput = "$taskRoot/terrain_rmuc2027.sah.rmtmap"
$summary = "$taskRoot/sah-summary.json"

wsl.exe -d Ubuntu-22.04 --cd $repo --exec mkdir -p "work/terrain-sah-$stamp"
if ($LASTEXITCODE -ne 0) { throw 'mkdir failed' }

wsl.exe -d Ubuntu-22.04 --cd $repo --exec work/terrain-sah-build/terrain_sah_tool $terrainInput $terrainOutput $summary
if ($LASTEXITCODE -ne 0) { throw 'rebuild failed' }

Get-FileHash -LiteralPath (Join-Path $taskRootWin 'terrain_rmuc2027.sah.rmtmap') -Algorithm SHA256
```

`sah-summary.json` 记录输入/输出三角形数、节点数、叶子数、内部节点与叶子最大深度、叶子大小上限、
SAH 与中位数切分次数，以及置换双射与逐记录字节核对结果。文件哈希由 `Get-FileHash`（或 `sha256sum`）计算。

## 参考结果

输入 `build/board-localization-20261024/terrain_rmuc2027.rmtmap`（40 461 668 B，SHA-256
`fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb`）重建得到 728 933 三角形、
275 275 节点、137 638 叶子、内部节点最大深度 35、叶子最大深度 36 的新地图（40 881 892 B，SHA-256
`97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6`）。同一输入重复重建输出逐字节相同。

## 板端使用

板端二进制与滤波/噪声设置不变，只把 `--map` 指向新地图。下面的参数与本仓库已验证的并发用例一致：
同一份预生成 ToF file 量测、`--paced 1`、同一轨迹与模型；原地图文件保留，便于回放对比。

```powershell
$ErrorActionPreference = 'Stop'
$repoRoot = 'D:\Robomaster code\drone'
Set-Location -LiteralPath $repoRoot

# 接上一步生成的路径
$map = Join-Path $taskRootWin 'terrain_rmuc2027.sah.rmtmap'
if (-not (Test-Path -LiteralPath $map)) { throw "rebuilt map not found: $map" }
$boardOutput = Join-Path $taskRootWin 'board-coexistence'

python scripts/run_board_coexistence.py `
  --localization-binary build/board-coexistence-riscv64/loc/board_localization_replay `
  --npu-runner build/npu-uint8-board-20261024/npu_forward_runner `
  --map $map `
  --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl `
  --measurements build/localization-realtime-host/recompute/frames.jsonl `
  --model build/npu-normalization-isolation-20261024/infantry_v8n_cv181x_BF16_dwconv_fusedid.cvimodel `
  --timing-frame build/npu-handoff/tpumlir/armor_frame_rgb.bin `
  --paced 1 --start 7.0 --seconds 10.0 --eval-start 3.0 --tof-hz 15.0 --seed 2027 --vehicles 1 `
  --output $boardOutput
if ($LASTEXITCODE -ne 0) { throw 'board coexistence run failed' }
```

SAH 改变了包围盒内部的遍历顺序，共面或共边处可能取到不同但深度相同的三角形，因此新地图按具体
轨迹回放验收，不能由单次结果推断其他地图等价。

## 测试

`test_terrain_sah.py` 通过真实 CLI 与几百字节的二进制 fixture 覆盖记录字节保留、叶子上限、父子包围盒
包含、叶子覆盖、确定性、质心退化的中位数回退、小坐标平面用例、摘要路径转义，以及截断、坏 magic、
坏 flags、坏子节点索引、非有限顶点、负阈值、已存在输出/摘要、输入输出同路等拒绝路径。

```powershell
$ErrorActionPreference = 'Stop'
$repoRoot = 'D:\Robomaster code\drone'
$repo = '/mnt/d/Robomaster code/drone'
Set-Location -LiteralPath $repoRoot

wsl.exe -d Ubuntu-22.04 --cd $repo --exec env "TERRAIN_SAH_TOOL=$repo/work/terrain-sah-build/terrain_sah_tool" python3 -m pytest simulation/research/test_terrain_sah.py -q
if ($LASTEXITCODE -ne 0) { throw 'pytest failed' }
```

未设置 `TERRAIN_SAH_TOOL` 或二进制不存在时整组跳过。
