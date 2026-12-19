# 板端只读健康检查（2026-10-25T13:52–13:54Z）

## 结论

Nano（LicheeRV Nano，USB 359f:2120，序列号 e5c9de991519c372）当前不能用于板测。两个 USB 网络接入方式都 ICMP 可达，但 TCP 22 在接受连接后立即关闭，均未发送 SSH banner，因此无法建立 SSH 登录。网络层可达，问题在 SSH 登录不可用，根因未确定。

## 接入身份核实

两个接口的 PnP 父链相同，父节点都是 `USB\VID_359F&PID_2120\e5c9de991519c372`（USB Composite Device，busReportedDesc=licheervnano），即同一台 Nano 的两个 USB 功能。

| 接口 | ifIndex | 主机地址 | PnP 实例 | busReportedDesc | 板端地址 | 邻居 MAC |
| --- | --- | --- | --- | --- | --- | --- |
| 以太网 8 | 6 | 10.132.86.100/24 | USB\VID_359F&PID_2120&MI_00\6&1c632343&0&0000 | RNDIS | 10.132.86.1 | 48-DA-35-6F-84-55 |
| 以太网 7 | 17 | 10.132.85.100/24 | USB\VID_359F&PID_2120&MI_02\6&1c632343&0&0002 | CDC NCM | 10.132.85.1 | 48-DA-35-6E-84-55 |

## 观测

| 项目 | 结果 |
| --- | --- |
| 主机接口 | 以太网 7（UsbNcm Host Device #2，ifIndex 17），Up，10.132.85.100/24；驱动上报 LinkSpeed 426.0 Mbps，为驱动上报值，不是实测板端吞吐 |
| 主机接口 | 以太网 8（Remote NDIS based Internet Sharing Device #5，ifIndex 6），Up，10.132.86.100/24；驱动上报 LinkSpeed 0 bps |
| ICMP 10.132.85.1 | 1/1 回包，Status=Success，2026-10-25T13:54:20.865Z 至 13:54:20.911Z |
| ICMP 10.132.86.1 | 1/1 回包，Status=Success，2026-10-25T13:54:20.988Z 至 13:54:20.990Z |
| 邻居 10.132.85.1 | 48-DA-35-6E-84-55，探测后 Reachable |
| 邻居 10.132.86.1 | 48-DA-35-6F-84-55，探测后 Reachable |
| TCP 22 10.132.85.1 | 2026-10-25T13:54:20.930Z 连接成功，读 0 字节 EOF，无 banner，探针总耗时 38 ms |
| TCP 22 10.132.86.1 | 2026-10-25T13:54:20.997Z 连接成功，读 0 字节 EOF，无 banner，探针总耗时 6 ms |

TCP 22 的连接成功只表示端口接受了 TCP 连接，随后立即 EOF 且无 SSH banner，不能视为 SSH 登录成功。ICMP 回包数取自 `Test-Connection` 的 Status 字段；该命令的 Latency 字段以整毫秒显示，本次为 0，不据此推断亚毫秒时延。探测记录里的 `elapsed_ms` 是探针总耗时：计时器在构造记录与读取时间戳之前启动，包含初始化，不等于纯连接时延。

每个地址各做一次 ICMP 与一次 TCP 22 探测，连接与读取超时各 5000 ms。

## 与上次检查的比较

与 6 小时前 2026-10-25T07:24Z 至 07:26Z 的 `board-health-latest-20261025` 一致：接口、主机地址、邻居 MAC、ICMP 可达性，以及 TCP 22 在接受连接后立即 EOF 且无 banner 的表现都相同。本次为该时间点重新取证。

## 证据文件

| 文件 | 内容 |
| --- | --- |
| `00-host-time.txt` | 主机 UTC 与本地时间、时区 |
| `10-adapter-pnp-chain.txt` | 接口 6 与 17 的 PnP/USB 父链（Get-NetAdapter 与 Get-PnpDevice 关联） |
| `20-ping-10.132.85.1.txt` | CDC NCM 10.132.85.1 单次 ICMP 原始输出 |
| `21-tcp22-10.132.85.1-attempt1.json` | CDC NCM 10.132.85.1 单次 TCP 22 banner 探测原始记录 |
| `22-ping-10.132.86.1.txt` | RNDIS 10.132.86.1 单次 ICMP 原始输出 |
| `23-tcp22-10.132.86.1-attempt1.json` | RNDIS 10.132.86.1 单次 TCP 22 banner 探测原始记录 |
| `30-net-neighbor-post.txt` | 探测后两个目标地址的邻居表项 |
| `board-health-evening-summary.json` | 结构化结论与证据索引 |
| `manifest.json` | 证据文件字节数与 SHA-256 |
| `scripts/` | 本次使用的探测脚本：`run-probe.ps1`（驱动）、`tcp22-banner.ps1`、`adapter-pnp-chain.ps1`、`ping-single.ps1` |

## 复现

脚本为 PowerShell 7，按 UTF8 与 `-LiteralPath` 读写。`-Root` 是仓库根，脚本把证据写入 `<Root>\work\board-health-evening-20261025\`，并从该目录读取同名的 `tcp22-banner.ps1`、`adapter-pnp-chain.ps1`、`ping-single.ps1`。复现前把本目录 `scripts/` 的四个脚本复制到 `<Root>\work\board-health-evening-20261025\`，再从仓库根运行：

```
pwsh -NoProfile -File docs/research-20261025/results/board-health-evening-20261025/scripts/run-probe.ps1 -Root <仓库根> -TimeoutMs 5000
```

`run-probe.ps1` 生成上表中的原始证据文件。
