# 板端只读健康复查（2026-10-25T05:12Z）

## 结论

Nano（10.132.85.1）当前仍不能用于板测。ICMP 可达，TCP 22 接受连接后立即关闭且不发送 SSH banner，单次探测即确认。

没有 SSH banner 就没有进入认证阶段，设备状态与板端既有结果均未取回。TCP 连接被接受后立即出现 0 字节 EOF 的根因仍未确定。

## 观测

| 项目 | 结果 |
| --- | --- |
| 主机接口 | 以太网 7（UsbNcm Host Device #2，ifIndex 17），Up，10.132.85.100/24；驱动上报 LinkSpeed 426.0 Mbps，非实测板端吞吐 |
| ICMP | 4/4 回包，RTT 0 ms，2026-10-25T05:12:47.415Z 至 05:12:50.487Z |
| 邻居 | 10.132.85.1 → 48-DA-35-6E-84-55，探测前 Stale，探测后 Reachable |
| TCP 22 | 2026-10-25T05:12:50.515Z 起，连接成功，读 0 字节 EOF，耗时 57 ms |

探测上限为连接与读取超时各 5000 ms，只建立一次连接，未重试。

主机上另有 Remote NDIS 接口（以太网 8，ifIndex 6，10.132.86.100/24，Up），不在本次目标网段。

## 与上次复查的比较

与 2026-10-25T02:14Z 的 `board-health-20261025` 一致：接口、主机地址、邻居 MAC 与 ICMP 结果相同，TCP 22 同样在接受连接后立即 EOF 且无 banner。本次未取得新证据解释该 EOF，也不据此推断重启、OOM 或服务故障。

## 未取回的内容

设备状态：hostname/uname、boot_id、uptime、MemTotal/MemAvailable、df、根挂载、thermal、进程简表。

板端既有结果：未取回。

## 未执行的操作

未做端口扫描；未修改板端；未重启、复位或重新上下电 USB；未变更服务、进程或网络配置；未烧录；未运行新的板端负载。

## 证据文件

| 文件 | 内容 |
| --- | --- |
| `05-tcp22-attempt1.json` | 单次 TCP 22 banner 探测原始记录（连接结果、读取结果、字节数、异常、耗时） |
| `board-health-recheck-summary.json` | 结构化结论与证据索引 |
| `manifest.json` | 证据文件字节数与 SHA-256 |
| `README.md` | 本说明 |

探测脚本为 `work/board-health-20261025/tcp22-banner.ps1` 的未修改副本，仅传入本次的连接与读取超时参数。
