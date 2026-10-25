# 板端只读健康复查（2026-10-25T05:12Z 与 05:17Z）

## 结论

Nano（LicheeRV Nano，USB 359f:2120，序列号 e5c9de991519c372）当前不能用于板测。它的两个 USB 网络接入方式都可达但都无法登录：

- CDC NCM 10.132.85.1：ICMP 4/4，TCP 22 接受连接后立即关闭且不发送 SSH banner。
- RNDIS 10.132.86.1：ICMP 4/4，TCP 22 接受连接后立即关闭且不发送 SSH banner。

两种接入方式在同一时段表现相同，问题不在单一网卡路径。没有 SSH banner 就没有进入认证阶段，设备状态与板端既有结果均未取回。TCP 连接被接受后立即出现 0 字节 EOF 的根因仍未确定。

## 接入身份核实

主机上两个接口的 PnP 父链相同：

| 接口 | ifIndex | 主机地址 | PnP 实例 | busReportedDesc |
| --- | --- | --- | --- | --- |
| 以太网 8 | 6 | 10.132.86.100/24 | USB\VID_359F&PID_2120&MI_00\6&1c632343&0&0000 | RNDIS |
| 以太网 7 | 17 | 10.132.85.100/24 | USB\VID_359F&PID_2120&MI_02\6&1c632343&0&0002 | CDC NCM |

两者的父节点都是 `USB\VID_359F&PID_2120\e5c9de991519c372`（USB Composite Device，busReportedDesc=licheervnano），即同一台 Nano 的两个 USB 功能。

`downloads/nano-ram-recovery` 的记录与之一致：Linux USB 标识 `359f:2120`，序列号 `E5C9DE991519C372`，CDC NCM 地址 `10.132.85.1`，RNDIS 地址 `10.132.86.1`。

## 观测

| 项目 | 结果 |
| --- | --- |
| 主机接口 | 以太网 7（UsbNcm Host Device #2，ifIndex 17），Up，10.132.85.100/24；驱动上报 LinkSpeed 426.0 Mbps，非实测板端吞吐 |
| 主机接口 | 以太网 8（Remote NDIS based Internet Sharing Device #5，ifIndex 6），Up，10.132.86.100/24 |
| ICMP 10.132.85.1 | 4/4 回包，2026-10-25T05:12:47.415Z 至 05:12:50.487Z |
| ICMP 10.132.86.1 | 4/4 回包，2026-10-25T05:17:53.127Z 至 05:17:56.262Z |
| 邻居 10.132.85.1 | 48-DA-35-6E-84-55，探测前 Stale，探测后 Reachable |
| TCP 22 10.132.85.1 | 2026-10-25T05:12:50.515Z 起，连接成功，读 0 字节 EOF，耗时 57 ms |
| TCP 22 10.132.86.1 | 2026-10-25T05:17:32.159Z 起，连接成功，读 0 字节 EOF，耗时 225 ms |

ICMP 延迟取自 `Test-Connection` 的整毫秒字段，本次报 0 表示小于 1 ms，不是物理零延迟。

探测上限为连接与读取超时各 5000 ms，每个地址只建立一次连接，未重试。

## 与上次复查的比较

与 2026-10-25T02:14Z 的 `board-health-20261025` 一致：接口、主机地址、邻居 MAC 与 ICMP 结果相同，TCP 22 同样在接受连接后立即 EOF 且无 banner。本次新增证据是同一物理板卡的另一接入方式（RNDIS 10.132.86.1）表现相同；未取得证据解释该 EOF，也不据此推断重启、OOM 或服务故障。

## 未取回的内容

设备状态：hostname/uname、boot_id、uptime、MemTotal/MemAvailable、df、根挂载、thermal、进程简表。

板端既有结果：未取回。

## 未执行的操作

未做端口扫描；未修改板端；未重启、复位或重新上下电 USB；未变更服务、进程或网络配置；未烧录；未运行新的板端负载。

## 证据文件

| 文件 | 内容 |
| --- | --- |
| `10-adapter-pnp-chain.txt` | 接口 6 与 17 的 PnP/USB 父链（Get-NetAdapter 与 Get-PnpDevice 关联） |
| `11-tcp22-rndis-attempt1.json` | RNDIS 10.132.86.1 单次 TCP 22 banner 探测原始记录 |
| `12-ping-10.132.86.1.txt` | RNDIS 10.132.86.1 ICMP 原始输出 |
| `05-tcp22-attempt1.json` | CDC NCM 10.132.85.1 单次 TCP 22 banner 探测原始记录 |
| `board-health-recheck-summary.json` | 结构化结论与证据索引 |
| `manifest.json` | 证据文件字节数与 SHA-256 |
| `README.md` | 本说明 |

探测脚本为 `work/board-health-20261025/tcp22-banner.ps1` 的未修改副本，仅传入本次的连接与读取超时参数。
