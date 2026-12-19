"""@file build_research_report.py
@brief 读取已保存研究结果和风险清单，生成 docs/research/index.html 总览。
@note 写入会覆盖现有总览；只使用与源码摘要匹配的结果。
"""

import html
import json
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
e = html.escape


def verify_sources(bundle, root=ROOT):
    """@brief 检查每个结果来源位于项目内且 SHA256 与当前完整文件一致。
    @param bundle 保存的 runs 字典所在结果包。
    @param root 项目根路径。
    @note 失败抛 ValueError；源码注释变化也会使已有摘要过期。
    """
    for name, run in bundle["runs"].items():
        source = (root / run["source"]).resolve()
        if not source.is_relative_to(root.resolve()):
            raise ValueError("Source outside project")
        if hashlib.sha256(source.read_bytes()).hexdigest() != run["source_sha256"]:
            raise ValueError(
                f"{name}: source changed; rerun scripts/run_research.py before publishing"
            )


def numeric(value):
    """@brief 将空统计值显示为无完成样本，数值保留一位小数。
    """
    return "无完成样本" if value is None else f"{value:.1f}"


def main():
    """@brief 校验来源并从现有指标生成 HTML，覆盖 index.html；不重新计算模型。
    """
    bundle = json.loads(
        (ROOT / "research" / "results" / "baseline.json").read_text(encoding="utf-8")
    )
    verify_sources(bundle)
    risk = json.loads(
        (ROOT / "research" / "risk_register.json").read_text(encoding="utf-8")
    )
    compute = bundle["runs"]["compute_overload"]["result"]["metrics"]
    fifo, latest = compute["fifo"], compute["latest"]
    cfg = bundle["runs"]["compute_overload"]["result"]["config"]
    integration = bundle["runs"]["integration_50ms"]["result"]
    control = bundle["runs"]["control_faults"]["result"]
    rows = "".join(
        "<tr><td>"
        + e(x["id"])
        + "</td><td>"
        + e(x["problem"])
        + "</td><td>"
        + e(risk["status_values"][x["status"]])
        + "</td><td>"
        + e(x["action"])
        + "</td><td>"
        + e(x["evidence_needed"])
        + "</td></tr>"
        for x in risk["risks"]
    )
    page = f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><title>RM2027 无人机预研总览</title>
<style>body{{font:16px 'Microsoft YaHei UI',sans-serif;line-height:1.7;margin:30px;color:#19334b;max-width:1180px}}h1,h2{{color:#126884}}table{{border-collapse:collapse;width:100%;margin:16px 0}}td,th{{border:1px solid #ccdce8;padding:10px;text-align:left;vertical-align:top}}img{{max-width:100%}}code,pre{{background:#eef3f8}}.note{{padding:16px;background:#fff3d4}}.cards{{display:flex;gap:14px;flex-wrap:wrap}}.card{{padding:16px;background:#edf5fa;border-radius:8px}}a{{color:#08758f}}</style></head><body>
<h1>LicheeRV Nano 视觉与定位预研</h1>
<p>适用平台为 DM-FC01 与 LicheeRV Nano（SG2002）。使用离线模型比较任务调度、时间错配和失效恢复策略。</p>
<div class="cards"><div class="card"><a href="compute.html">算力、内存、相机与 NPU</a></div><div class="card"><a href="implementation.html">实现与飞控接口</a></div><div class="card"><a href="control-readiness.html">失效与恢复状态机</a></div><div class="card"><a href="image-audit.html">Nano 镜像内容</a></div></div>
<h2>调度与定位假设</h2>
<ul><li>使用单 Linux CPU 核预算、NPU 独立推理、有界最新帧槽与周期定位任务。应用可用内存取决于镜像的 ION、多媒体保留区、VB 池与模型工作区。</li>
<li>连续定位依赖航路上的有效观测。以独立真值验证位置、航向误差和无观测时的不确定度增长。</li>
<li>以结果帧龄、尾延迟和过期率评估实时性。接口保留帧序号、源时间戳与估计器代次。</li></ul>
<h2>电脑仿真结果</h2>
<p>服务时间、输入延迟和故障事件采用模型参数。完整配置与指标见 <a href="../../research/results/baseline.json">baseline.json</a>。</p>
<table><tr><th>测试</th><th>输入与结果</th><th>适用条件</th></tr>
<tr><td>视觉过载排队</td><td>{cfg["camera_fps"]:g} fps 输入，CPU预处理{cfg["cpu_pre_ms"]:g} ms、后处理{cfg["cpu_post_ms"]:g} ms、NPU{cfg["npu_ms"]:g} ms、导航{cfg["nav_hz"]:g} Hz×{cfg["nav_ms"]:g} ms，运行{cfg["duration_s"]:g}秒。FIFO期末待完成 {fifo["frames"]["outstanding"]} 帧；已完成帧龄p95 {numeric(fifo["frames"]["age_ms"]["p95"])} ms。最新帧策略丢弃 {latest["frames"]["dropped"]} 帧、峰值持有 {latest["memory"]["max_held_frames"]} 帧、已完成帧龄p95 {numeric(latest["frames"]["age_ms"]["p95"])} ms，仍有 {latest["frames"]["stale_completed"]} 个已完成结果超过{cfg["frame_deadline_ms"]:g} ms。</td><td>有界队列仅限制应用帧引用，不含SDK/VB池；不能消除服务时间或确保每帧及时。所有服务时间与期限为研发输入，不是板上测试。</td></tr>
<tr><td>时间错配</td><td>{e(integration["summary"])}</td><td>解析误差敏感性，强调对时和运动补偿；不把两种误差简单求和或当实测RMSE。</td></tr>
<tr><td>失效与恢复</td><td>{e(control["summary"])}</td><td>离线状态机验证数据准入和恢复逻辑，输出决策和恢复状态。</td></tr></table>
<p><img src="figures/compute_overload.png" alt="过载时两种队列策略对比"></p>
<p><img src="figures/integration_50ms.png" alt="时间错配引起的平移和旋转误差"></p>
<h2>如何复现离线模型</h2>
<ol><li>运行 <code>python scripts/run_research.py</code> 重新生成默认基线、过载调度、时间错配和故障状态机结果。</li><li>单次参数试验可调用 <code>python -m research.runner --model compute|integration|control_policy --config-json &quot;{{...}}&quot; --output &lt;路径&gt;</code>。</li><li>运行 <code>python scripts/build_research_report.py</code> 更新本页总览。</li></ol>
<p>结果保存在 <code>research/results</code>，包括输入配置、UTC 时间、模型源码 SHA256 与指标。</p>
<h2>实现路径与取舍</h2>
<table><tr><th>路径</th><th>采用条件</th><th>提前处理的成本</th></tr>
<tr><td>当前 Nano + 轻量定位 + NPU检测</td><td>实际完整视觉链路帧龄/内存/温度达到任务要求，航路观测可靠</td><td>相机SDK、算子量化、内存所有权、CPU后处理、采样对时、检测/跟踪分频。建议作为首个可测基线。</td></tr>
<tr><td>阶段性调度：巡航定位为主，近目标视觉为主</td><td>各阶段都保持独立的基本运动状态与失效出口</td><td>切换必须有条件和滞回；不能为省算力关闭避障/状态有效性检查。模型热切换可能导致内存峰值和长暂停。</td></tr>
<tr><td>额外轻量实时节点/辅助核</td><td>有可验证的SDK、时钟和接口</td><td>可卸载采集/时间戳/看门狗，不自动解决 Linux 视觉处理；增加通信、供电、重量和调试成本。</td></tr>
<tr><td>更强伴随计算板</td><td>真实模型转换失败、无法满足帧龄/内存/驱动要求，优化后仍失败</td><td>按完整链路做同输入AB测试；同时核对重量-尺寸、电源瞬态、散热。不能只按TOPS排位采购。</td></tr>
<tr><td>地面/机库计算</td><td>只有正式规则、链路延迟及失联处理都允许才考虑</td><td>当前未确认飞行中持续通信权限；不作为基础姿态/状态估计唯一依赖。</td></tr></table>
<h2>风险与证据清单</h2><p>下表列出模型、接口和硬件实现的风险及对应验证证据。</p>
<table><tr><th>ID</th><th>问题</th><th>状态</th><th>处理路径</th><th>所需证据</th></tr>{rows}</table>
<h2>板上验证与资料</h2>
<p>Nano真实CPU/NPU帧率、摄像头驱动、功耗热设计、场地材料覆盖及最终规则需通过板上测量和正式资料确认。</p>
<p>离线验证使用 <code>scripts/verify_research.py</code>，结果写入 <code>docs/research/verification.json</code>。</p>
</body></html>"""
    (ROOT / "docs" / "research" / "index.html").write_text(page, encoding="utf-8")


if __name__ == "__main__":
    main()
