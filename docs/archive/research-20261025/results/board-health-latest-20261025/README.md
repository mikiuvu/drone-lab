# 板端只读健康复核（2026-10-25T07:26Z）

## 结论

Nano（LicheeRV Nano，USB 359f:2120，序列号 e5c9de991519c372）当前不能用于板测：两个 USB 网络接入方式都 ICMP 可达，但 TCP 22 在接受连接后立即关闭，均未发送 SSH banner。SSH 健康数据未取回，根因未确定。

## 接入身份核实

主机上两个接口的 PnP 父链相同：

| 接口 | ifIndex | 主机地址 | PnP 实例 | busReportedDesc | 板端地址 | 邻居 MAC |
| --- | --- | --- | --- | --- | --- | --- |
| 以太网 8 | 6 | 10.132.86.100/24 | USB\VID_359F&PID_2120&MI_00\6&1c632343&0&0000 | RNDIS | 10.132.86.1 | 48-DA-35-6F-84-55 |
| 以太网 7 | 17 | 10.132.85.100/24 | USB\VID_359F&PID_2120&MI_02\6&1c632343&0&0002 | CDC NCM | 10.132.85.1 | 48-DA-35-6E-84-55 |

两者的父节点都是 `USB\VID_359F&PID_2120\e5c9de991519c372`（USB Composite Device，busReportedDesc=licheervnano），即同一台 Nano 的两个 USB 功能。

## 观测

| 项目 | 结果 |
| --- | --- |
| 主机接口 | 以太网 7（UsbNcm Host Device #2，ifIndex 17），Up，10.132.85.100/24；驱动上报 LinkSpeed 426.0 Mbps，非实测板端吞吐 |
| 主机接口 | 以太网 8（Remote NDIS based Internet Sharing Device #5，ifIndex 6），Up，10.132.86.100/24；驱动上报 LinkSpeed 0 bps |
| ICMP 10.132.85.1 | 1/1 回包，Status=Success，2026-10-25T07:26:05.596Z 至 07:26:05.641Z |
| ICMP 10.132.86.1 | 1/1 回包，Status=Success，2026-10-25T07:26:05.699Z 至 07:26:05.701Z |
| 邻居 10.132.85.1 | 48-DA-35-6E-84-55，探测前 Reachable，探测后 Reachable |
| 邻居 10.132.86.1 | 48-DA-35-6F-84-55，探测前 Stale，探测后 Reachable |
| TCP 22 10.132.85.1 | 2026-10-25T07:26:05.653Z 连接成功，读 0 字节 EOF，无 banner，探针总耗时 28 ms |
| TCP 22 10.132.86.1 | 2026-10-25T07:26:05.705Z 连接成功，读 0 字节 EOF，无 banner，探针总耗时 6 ms |

ICMP 回包数取自 `Test-Connection` 的 Status 字段；该命令的 Latency 字段以整毫秒显示，本次为 0。

探测记录里的 `elapsed_ms` 是探针总耗时：计时器在构造记录与读取时间戳之前启动，包含初始化，不等于纯连接时延。

本次每个地址各做一次 ICMP 与一次 TCP 22 探测，连接与读取超时各 5000 ms。

## 与上次复查的比较

与 2026-10-25T05:12Z/05:17Z 的 `board-health-recheck-20261025` 一致：接口、主机地址、ICMP 可达性与 TCP 22 在接受连接后立即 EOF 且无 banner 的表现相同，CDC NCM 地址的邻居 MAC 未变。本次为该地址重新取证，并记录 RNDIS 侧邻居 MAC 48-DA-35-6F-84-55。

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
| `board-health-latest-summary.json` | 结构化结论与证据索引 |
| `manifest.json` | 证据文件字节数与 SHA-256 |
| `README.md` | 本说明 |

探测脚本为 `work/board-health-latest-20261025/` 下 `tcp22-banner.ps1`、`adapter-pnp-chain.ps1` 的未修改副本，`ping-single.ps1` 为本次单次 ICMP 包装。
