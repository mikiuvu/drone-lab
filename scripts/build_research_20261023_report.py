"""从 A、B、C 工作包的原始 JSON 生成预研报告的图表、Markdown 与 PDF。

数据来源固定为三处，缺失即报错，不生成占位数字：

* A：simulation/research/scenarios.json，场景噪声配置与未知机器人占位。
* B：logs/research-20261023/<运行目录>/，板端测量 JSON 与 summary.json。
* C：build/research-20261023/localization-*.json，同输入配对定位实验。

用法：

    python scripts/build_research_20261023_report.py check
    python scripts/build_research_20261023_report.py figures
    python scripts/build_research_20261023_report.py markdown
    python scripts/build_research_20261023_report.py pdf
    python scripts/build_research_20261023_report.py all

图表阶段使用仓库 .venv 的 matplotlib，PDF 阶段使用 workspace 依赖运行时中的 reportlab，
两个阶段相互独立，可用不同解释器分别执行。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import statistics
import sys
from dataclasses import dataclass, field
from pathlib import Path

SCENARIO_ORDER = ["ideal", "noise", "occluders", "combined", "adverse", "blackout"]
SCENARIO_LABELS = {
    "ideal": "理想静态",
    "noise": "仅测距噪声",
    "occluders": "仅未知占位",
    "combined": "噪声与占位",
    "adverse": "恶劣测距",
    "blackout": "局部 ToF 暂停",
}
SCENARIO_ALIASES = {
    "ideal": "ideal",
    "baseline": "ideal",
    "clean": "ideal",
    "noise": "noise",
    "nominal": "noise",
    "range_noise": "noise",
    "occluder": "occluders",
    "occluders": "occluders",
    "occlusion": "occluders",
    "robots": "occluders",
    "unknown_robots": "occluders",
    "combined": "combined",
    "noise_occluders": "combined",
    "adverse": "adverse",
    "severe": "adverse",
    "blackout": "blackout",
    "dropout": "blackout",
    "tof_blackout": "blackout",
}

MODE_ORDER = ["tof_imu_height", "tof_flow_imu_height"]
MODE_LABELS = {
    "tof_imu_height": "ToF+IMU+高度辅助",
    "tof_flow_imu_height": "ToF+光流+IMU+高度辅助",
}
MODE_ALIASES = {
    "tof_imu_height": "tof_imu_height",
    "imu_height": "tof_imu_height",
    "height": "tof_imu_height",
    "tof_height": "tof_imu_height",
    "tof_flow_imu_height": "tof_flow_imu_height",
    "flow_imu_height": "tof_flow_imu_height",
    "tof_flow_height": "tof_flow_imu_height",
    "flow_height": "tof_flow_imu_height",
}

COMM_ORDER = ["full", "off", "intermittent"]
COMM_LABELS = {
    "full": "完整共享",
    "off": "完全关闭",
    "intermittent": "间歇中断",
}
COMM_ALIASES = {
    "full": "full",
    "on": "full",
    "enabled": "full",
    "share": "full",
    "shared": "full",
    "full_share": "full",
    "cooperative": "full",
    "off": "off",
    "none": "off",
    "disabled": "off",
    "no_comm": "off",
    "independent": "off",
    "intermittent": "intermittent",
    "dropout": "intermittent",
    "outage": "intermittent",
    "lossy": "intermittent",
    "partial": "intermittent",
}

PROFILE_FIELDS = [
    ("noise_std_m", "白噪声标准差 m", 3),
    ("range_sigma_per_m", "距离尺度系数 m/m", 3),
    ("bias_bound_m", "固定偏置上界 m", 3),
    ("scale_bound", "尺度偏差上界", 3),
    ("frame_bias_std_m", "逐帧公共误差 m", 3),
    ("drop_probability", "丢弃概率", 2),
]

STAGE_LABELS = {
    "imu_predict": "IMU 预测",
    "flow_height": "光流与高度融合",
    "tof_frame": "ToF 单帧融合",
    "uwb_peers": "UWB 融合与来源门控",
    "uwb_fallback": "UWB 退化分支",
    "vision_pixel": "灯条像素检测",
    "vision_detect_pnp": "OpenCV 检测与 PnP",
    "green_guide": "绿灯检测与平面求交",
    "target_tracking": "目标观测与共享合入",
    "periodic_learning": "周期学习与预测",
    "navigation": "导航意图",
    "intercept_guidance": "截获与视觉制导",
    "team_impact_schedule": "四机接触任务调度",
    "vision_submit": "视觉任务提交",
    "vision_poll": "视觉结果轮询",
    "periodic_service": "周期模型服务",
}


class MissingData(RuntimeError):
    """输入数据缺失或不满足报告要求。"""


# 入库的复现输入：原始产物位于被忽略的 build/ 与 logs/，报告优先读取这里的副本。
RESULTS_RELATIVE = Path("docs") / "research-20261023" / "results"
LOCALIZATION_COPY_NAME = "localization-study.json"
BOARD_COPY_DIR = "board"
BOARD_COPY_FIXED = ("summary.json", "manifest.json", "device.txt")
BOARD_COPY_PROFILES = (
    "camera5",
    "camera15",
    "camera30",
    "sustained15",
    "allbranches15",
    "uwbfallback15",
    "rmuc2027_15",
)
BOARD_COPY_EXTRA = ("rmuc2027_15.kernel.log", "idle.summary.json")
BOARD_EXPECTED_PROFILES = (
    "camera5",
    "camera15",
    "camera30",
    "sustained15",
    "allbranches15",
    "uwbfallback15",
)
BOARD_LOCALIZATION_COPY_DIR = Path("board-localization-20261024")
BOARD_LOCALIZATION_FIXED = ("result.json", "manifest.json")

# 主机侧加载峰值 RSS 只记录在板端定位说明文档中，不在板端 JSON 里，
# 与板端 /proc 采样、内核 OOM 行属于不同口径。
BOARD_LOCALIZATION_HOST_PEAK_RSS_MIB = {"before": 98.4, "after": 42.2}

# NPU 视觉推理实测（2026-10-24）：原始产物在 logs/ 与 build/npu-handoff/ 下，
# 报告优先读取入库副本。
NPU_COPY_DIR = Path("npu-20261024")
NPU_BATCH1_DIR = Path("logs") / "research-20261023" / "npu-forward" / "20261024-131125"
NPU_BF16_DIR = Path("logs") / "research-20261023" / "npu-validation" / "20261024-133108"
NPU_INT8_DIR = Path("logs") / "research-20261023" / "npu-validation" / "20261024-132537"
NPU_BATCH1_FIXED = ("armor_report.json", "manifest.json", "provenance.json")
NPU_BF16_FIXED = (
    "manifest.json",
    "bf16_timing.json",
    "int8q_timing.json",
    "tensor-comparison.json",
    "provenance.json",
    "device-before.txt",
    "device-after.txt",
)
NPU_BF16_GLOBS = ("bf16_frame_*.json", "int8q_frame_*.json")
NPU_INT8_FIXED = (
    "manifest.json",
    "int8_timing.json",
    "tensor-comparison.json",
    "provenance.json",
    "device-before.txt",
    "device-after.txt",
)
NPU_INT8_GLOBS = ("int8_frame_*.json",)
NPU_HOST_COMPARE = Path("build") / "npu-handoff" / "tpumlir" / "tensor-compare.json"

# NPU 输入路径优化（2026-10-24）：采用批次由 npu-optimization-evidence.json 固定为
# 20261024-160555，报告只读该批次的入库副本；来源用显式常量而不做目录扫描，
# 避免选到其他批次的日志。
NPU_OPT_EVIDENCE = Path("docs") / "research-20261023" / "npu-optimization-evidence.json"
NPU_OPT_FINDINGS = Path("docs") / "research-20261023" / "npu-optimization-findings.md"
# canonical 根文档交付基线：汇总 writer 显式 LF，字节数与 LF 归一化 SHA-256 固定。
NPU_OPT_EVIDENCE_BYTES = 25134
NPU_OPT_EVIDENCE_SHA256 = "301c55bd980146422ea398f3dd9dede2b6d82e9029f5df6978b4606a1f2ffb27"
NPU_OPT_FINDINGS_BYTES = 9891
NPU_OPT_FINDINGS_SHA256 = "be83f201ebea1c865269b036794e401f8fc85c34b15fd293ca367a9f70c57c52"
NPU_OPT_STAMP = "20261024-160555"
NPU_OPT_SOURCE_ROOT = Path("logs") / "research-20261023" / "npu-optimization" / NPU_OPT_STAMP
NPU_OPT_COPY_DIR = Path("npu-optimization-20261024")
NPU_OPT_BATCHES = ("auto-both", "f32-direct")
NPU_OPT_TEXT = (
    "remote-sha256.txt",
    "device-before.txt",
    "device-after.txt",
    "processes-before.txt",
    "processes-after.txt",
)
NPU_OPT_FIXED = ("manifest.json", *NPU_OPT_TEXT)
NPU_OPT_TIMINGS = ("bf16_timing.json", "bf16in_timing.json")
NPU_OPT_FRAME_GLOBS = ("bf16_frame_*.json", "bf16in_frame_*.json")
NPU_OPT_HOST_VERIFICATION = NPU_OPT_COPY_DIR / "host" / "bf16-input-verification.json"
NPU_OPT_CONVERSION_REPORT = (
    Path("build") / "npu-handoff" / "tpumlir-opt-20261024" / "conversion-report.json"
)

# 板端定位回放 A/B（2026-10-24）：同一批次内 baseline 与 new 二进制各跑 4 组配置，
# 原始产物在 build/ 下，报告只读入库副本。定频两模式分开列，不做跨模式配对。
LOCALIZATION_AB_SOURCE_DIR = (
    Path("build") / "localization-realtime-host" / "board-ab-20261024"
)
LOCALIZATION_AB_COPY_DIR = Path("localization-ab-20261024")
LOCALIZATION_AB_BATCH = "board-ab.json"
LOCALIZATION_AB_PROVENANCE = "provenance.json"
LOCALIZATION_AB_GLOBS = ("result_*.json",)
LOCALIZATION_AB_MODES = ("synth", "file")
LOCALIZATION_AB_BINARIES = ("baseline", "new")
# 输入可靠性证据：固定的根目录 JSON，正文引用其中的主机基线数值。
LOCALIZATION_REALTIME_EVIDENCE = (
    Path("docs") / "research-20261023" / "localization-realtime-evidence.json"
)

# companion 全套测试的复现记录：固定路径的 CTest 日志与同目录 runner，逐字节入库。
COMPANION_TEST_LOG_SOURCE = (
    Path("build") / "companion-tests" / "Testing" / "Temporary" / "LastTest.log"
)
COMPANION_TEST_LOG_COPY_DIR = Path("companion-20261024")
COMPANION_TEST_LOG_NAME = "LastTest.log"
COMPANION_RUNNER = Path("build") / "companion-tests" / "drone_companion_runner"
# 日志摘要与 runner 哈希取自 localization-realtime-evidence.json 的固定记录，
# 避免用磁盘现时 binary 或别批日志冒充该次测试的构建标识。
COMPANION_EVIDENCE_KEY = ("terrain_raycast_optimization", "companion_ctest")

# 2026-10-24 追加的板端证据：NPU uint8 原始输入前向，以及离线 binned-SAH 重建 BVH。
# 两份聚合证据 JSON 与板端并发清单均入库，清单作为并发读数与收尾状态的原始来源。
RESEARCH_20261024_DIR = Path("docs") / "research-20261024"
NPU_UINT8_EVIDENCE = RESEARCH_20261024_DIR / "npu-uint8-board-evidence.json"
SAH_EVIDENCE = RESEARCH_20261024_DIR / "tof-bvh-sah-evidence.json"
SAH_RAW_DIR = RESEARCH_20261024_DIR / "results" / "tof-bvh-sah-20261024" / "raw"
SAH_MANIFESTS = {
    "baseline": SAH_RAW_DIR / "board-co-base" / "manifest.json",
    "candidate": SAH_RAW_DIR / "board-co-cand" / "manifest.json",
}
# 两组并发唯一差别是地图索引：地图 SHA-256 按组固定，其余输入两组必须相同。
SAH_MAP_SHA = {
    "baseline": "fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb",
    "candidate": "97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6",
}
SAH_INPUT_EQUAL_KEYS = (
    "board_localization_replay",
    "npu_forward_runner",
    "truth.jsonl",
    "measurements.jsonl",
    "model.cvimodel",
    "timing_frame.bin",
)
# 并发清单必须含且仅含这四个 run，空表不得自动通过。
SAH_RUN_KEYS = (
    "solo_localization",
    "solo_npu",
    "concurrent_localization",
    "concurrent_npu",
)
# 正文引用的本地产物：核对清单记录的 SHA-256 与磁盘副本一致，避免读到损坏副本仍生成。
SAH_ARTIFACT_CHECKS = (
    "concurrent_localization/co-loc.json",
    "concurrent_npu/co-output.bin.json",
)


# 2026-10-25 板端只读健康复核：网络可达，但 SSH 端口在连接建立后未发送 banner 即关闭，
# 无法登录复测。三份原始 JSON 按原始字节入库（05/06 为 CRLF），哈希按字节核对。
BOARD_HEALTH_DIR = Path("docs") / "research-20261025" / "results" / "board-health-20261025"
BOARD_HEALTH_SUMMARY = BOARD_HEALTH_DIR / "board-health-summary.json"
BOARD_HEALTH_ATTEMPTS = (
    BOARD_HEALTH_DIR / "05-tcp22-attempt1.json",
    BOARD_HEALTH_DIR / "06-tcp22-attempt2.json",
)
BOARD_HEALTH_MANIFEST = BOARD_HEALTH_DIR / "manifest.json"
BOARD_HEALTH_FILES = (
    (
        BOARD_HEALTH_SUMMARY,
        2605,
        "2f068971ccabd9d2f878501eb60921a67f0b7e3502deb07c3c11aa6c18696132",
    ),
    (
        BOARD_HEALTH_ATTEMPTS[0],
        814,
        "4849c2e9a07ebf32a8de005f7db414fbeddd940b5d95d60a98219b46041e1ca2",
    ),
    (
        BOARD_HEALTH_ATTEMPTS[1],
        814,
        "8826f15efb075d370e39dcb8f8ffe7a487063833a464a6db7f9befd87ab8c1c9",
    ),
    (
        BOARD_HEALTH_MANIFEST,
        1046,
        "4072e0d53e07fc34ac3caddd40f0661928c9b48acff53dff4b54a94db5b213c8",
    ),
)


# 2026-10-25 主机侧 NPU 运行时与装甲板检测库的 CTest 记录，按原始字节入库。
DETECTOR_TEST_DIR = (
    Path("docs")
    / "research-20261025"
    / "results"
    / "report-npu-integration-20261025"
    / "npu-detector-tests-20261025"
)
DETECTOR_TEST_LOG = DETECTOR_TEST_DIR / "LastTest.log"
DETECTOR_TEST_MANIFEST = DETECTOR_TEST_DIR / "manifest.json"
DETECTOR_TEST_FILES = (
    (
        DETECTOR_TEST_LOG,
        2251,
        "7bcba451e52dce03cf77469be37e80848c306e1a7c330f270ba4a7590bf5da38",
    ),
    (
        DETECTOR_TEST_MANIFEST,
        589,
        "0615fe9412b39d573a1e1bf67acc658b51895a2de77e06cdfe571301c1e07a09",
    ),
)


# 2026-10-25 集成验证证据：两份 companion CTest 记录与各自清单，以及 RV 主程序交叉构建记录。
VISION_TEST_DIR = (
    Path("docs") / "research-20261025" / "results" / "report-npu-integration-20261025"
)
VISION_TEST_CPU_DIR = VISION_TEST_DIR / "npu-vision-tests-cpu-20261025"
VISION_TEST_NPU_DIR = VISION_TEST_DIR / "npu-vision-tests-npu-20261025"
VISION_TEST_CPU = VISION_TEST_CPU_DIR / "LastTest.log"
VISION_TEST_NPU = VISION_TEST_NPU_DIR / "LastTest.log"
VISION_TEST_FILES = (
    (
        VISION_TEST_CPU,
        15199,
        "28c7e9b0d3875f406eb0ace0ad1d4db0e8b4c2e9560824b4b3be07246c95fe73",
    ),
    (
        VISION_TEST_NPU,
        18662,
        "f46a2207564d7faa767a6e71034ab803682c78a16cdebcd82004a6e008182d02",
    ),
    (
        VISION_TEST_CPU_DIR / "manifest.json",
        729,
        "43849f59dfe9afb57fbb7080f67cb3f196e2a3ffee7ad9374629021eafe4db97",
    ),
    (
        VISION_TEST_NPU_DIR / "manifest.json",
        675,
        "8c19d214aeda224346c9f4500b0997f7e7f9f2a07ad4b7b57ef3f168d3fb5e62",
    ),
)
VISION_TEST_CASES = (
    ("CPU 配置", VISION_TEST_CPU, 23),
    ("NPU 配置", VISION_TEST_NPU, 27),
)

# RV 主程序交叉构建：记录与正文引用同一产物，字节数与 SHA-256 以构建记录为准。
CROSS_BUILD_DIR = VISION_TEST_DIR / "cross-npu-runner-20261025"
CROSS_BUILD_RECORD = CROSS_BUILD_DIR / "cross-build-record.txt"
CROSS_BUILD_FILES = (
    (
        CROSS_BUILD_RECORD,
        3809,
        "88bd427abda60b61bc0ad46f886492634c4422b9d361053bd72c25f5e93f87d1",
    ),
    (
        CROSS_BUILD_DIR / "manifest.json",
        602,
        "f0eb7edc9f4d079f70a9c45a5bbf445007cecb4f5f19bb67605362d6e67ca1c5",
    ),
)
CROSS_BUILD_RUNNER_BYTES = 1106872
CROSS_BUILD_RUNNER_SHA256 = "79a66aa9086244e64a93ffcedce4311deace73a22c36439a0e7112be415d699b"
CROSS_BUILD_RUNNER_INTERPRETER = "/lib/ld-musl-riscv64xthead.so.1"


def read_json(path: Path):
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def sha256_text_lf(path: Path) -> str:
    """按 LF 归一化后计算文本来源的 SHA-256，与 Git blob（text eol=lf）一致。

    根目录下的 findings 与 evidence 走 text eol=lf，工作区若是 CRLF，其原始字节哈希会与
    入库 blob 不同；报告引用这类来源时用本函数取值。
    """
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def verify_text_source(path: Path, label: str, expected_bytes: int, expected_sha256: str) -> None:
    """核对根目录文本来源的字节数与 LF 归一化 SHA-256，与交付基线一致。"""
    if not path.is_file():
        raise MissingData(f"缺少{label}：{path}")
    digest = sha256_text_lf(path)
    size = path.stat().st_size
    if size != expected_bytes or digest != expected_sha256:
        raise MissingData(
            f"{label} 与交付基线不一致：{path} 为 {size} B / {digest}，"
            f"基线为 {expected_bytes} B / {expected_sha256}"
        )


def verify_byte_source(path: Path, label: str, expected_bytes: int, expected_sha256: str) -> None:
    """核对按原始字节入库的来源；入库数据不做行尾归一化。"""
    if not path.is_file():
        raise MissingData(f"缺少{label}：{path}")
    digest = sha256_file(path)
    size = path.stat().st_size
    if size != expected_bytes or digest != expected_sha256:
        raise MissingData(
            f"{label} 与入库基线不一致：{path} 为 {size} B / {digest}，"
            f"入库基线为 {expected_bytes} B / {expected_sha256}"
        )


def write_text_lf(path: Path, text: str) -> None:
    """以 LF 行尾写入文本，使工作区字节与 git 索引一致，便于哈希复核。"""
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        stream.write(text)


def pick(mapping, *names):
    """按候选键名取值，返回 (值, 使用的键名)。"""
    for name in names:
        if isinstance(mapping, dict) and name in mapping and mapping[name] is not None:
            return mapping[name], name
    return None, None


def as_float(value):
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(value):
        return float(value)
    return None


def fmt(value, digits=3):
    number = as_float(value)
    if number is None:
        return "—"
    if digits == 0:
        return f"{number:.0f}"
    if abs(number) < 0.5 * 10 ** (-digits):
        number = 0.0
    return f"{number:.{digits}f}"


def fmt_ratio(value, digits=1):
    number = as_float(value)
    if number is None:
        return "—"
    return f"{100 * number:.{digits}f}%"


def fmt_sci(value, digits=2):
    """科学计数法，用于量级很小的相对差。"""
    number = as_float(value)
    if number is None:
        return "—"
    return f"{number:.{digits}e}"


def fmt_exact(value):
    """浮点的最短往返表示，用于需要逐位引用的数值。"""
    number = as_float(value)
    if number is None:
        return "—"
    return repr(number)


def _text_units(text):
    """估算排版宽度：中日韩字符按两个单位计，其余按一个单位。"""
    return sum(2 if ord(char) > 0x2E80 else 1 for char in str(text))


def _pdf_text(text):
    """转义 reportlab 段落标记，避免尖括号或 & 被当作标签解析。"""
    return (
        str(text)
        .replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
    )


def canonical(name, aliases):
    if isinstance(name, str):
        key = name.strip().lower().replace("-", "_").replace(" ", "_")
        if key in aliases:
            return aliases[key]
    return None


def median(values):
    numbers = [value for value in values if value is not None]
    return statistics.median(numbers) if numbers else None


def percentile(values, fraction):
    numbers = sorted(value for value in values if value is not None)
    if not numbers:
        return None
    if fraction > 1:
        fraction = fraction / 100
    fraction = min(max(fraction, 0.0), 1.0)
    position = fraction * (len(numbers) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return numbers[lower]
    weight = position - lower
    return numbers[lower] * (1 - weight) + numbers[upper] * weight


def mean(values):
    numbers = [value for value in values if value is not None]
    return statistics.fmean(numbers) if numbers else None


# ---------------------------------------------------------------- A：场景


@dataclass
class Scenarios:
    path: Path
    profiles: dict = field(default_factory=dict)
    robots: list = field(default_factory=list)
    research: dict = field(default_factory=dict)
    context: str | None = None


def load_scenarios(path: Path) -> Scenarios:
    if not path.is_file():
        raise MissingData(f"缺少场景文件：{path}")
    raw = read_json(path)
    profiles = raw.get("profiles")
    robots = raw.get("robots")
    if not isinstance(profiles, dict) or not profiles:
        raise MissingData(f"{path} 缺少 profiles 字段")
    if not isinstance(robots, list):
        raise MissingData(f"{path} 缺少 robots 字段")
    for robot in robots:
        if not isinstance(robot, dict):
            raise MissingData(f"{path} 的 robots 条目不是对象")
        for key in ("center_m", "size_m"):
            values = robot.get(key)
            if not isinstance(values, list) or len(values) != 3:
                raise MissingData(f"{path} 的 robots 条目缺少三元 {key}")
    return Scenarios(
        path=path,
        profiles=profiles,
        robots=robots,
        research=raw.get("research") if isinstance(raw.get("research"), dict) else {},
        context=raw.get("context") or raw.get("notes"),
    )


# ---------------------------------------------------------------- B：板端


@dataclass
class BoardProfile:
    name: str
    path: Path
    data: dict
    entry: dict | None = None
    monitor: dict | None = None
    failed: bool = False

    @property
    def completed(self):
        if self.failed or not self.data.get("stages"):
            return False
        verification = self.verification
        if verification.get("ok") is False:
            return False
        return self.exit_status in (0, None)

    def kernel_log_text(self):
        path = self.path.parent / f"{self.name}.kernel.log"
        if path.is_file():
            return path.read_text(encoding="utf-8", errors="replace")
        return ""

    def oom_line(self):
        for line in self.kernel_log_text().splitlines():
            if "Out of memory" in line:
                return line.split("] ", 1)[-1].strip()
        return None

    def failure_reason(self):
        entry = self.entry or {}
        reasons = []
        if entry.get("timed_out"):
            reasons.append("运行超时")
        status = entry.get("exit_status")
        if status not in (0, None):
            reasons.append(f"退出状态 {status}")
        verification = self.verification
        if verification.get("ok") is False:
            failures = verification.get("failures")
            if isinstance(failures, list) and failures:
                reasons.append("校验未通过：" + "；".join(str(item) for item in failures))
            else:
                reasons.append("校验未通过")
        if self.oom_line():
            reasons.append("内核内存不足终止")
        if not reasons:
            reasons.append("无完整测量结果")
        return "，".join(reasons)

    def short_failure_reason(self):
        entry = self.entry or {}
        reasons = []
        if entry.get("timed_out"):
            reasons.append("运行超时")
        status = entry.get("exit_status")
        if status not in (0, None):
            reasons.append(f"退出状态 {status}")
        if self.oom_line():
            reasons.append("内核内存不足终止")
        if self.verification.get("ok") is False and not reasons:
            reasons.append("校验未通过")
        if not reasons:
            reasons.append("无完整测量结果")
        return "，".join(reasons)

    @property
    def spec(self):
        return (self.entry or {}).get("spec") or {}

    @property
    def verification(self):
        return (self.entry or {}).get("verification") or {}

    @property
    def exit_status(self):
        return (self.entry or {}).get("exit_status")

    @property
    def timed_out(self):
        return (self.entry or {}).get("timed_out")

    @property
    def elapsed_s(self):
        return as_float(self.data.get("elapsed_s"))

    @property
    def stages(self):
        stages = self.data.get("stages")
        return stages if isinstance(stages, dict) else {}

    def achieved_hz(self, stage: str):
        entry = self.stages.get(stage)
        elapsed = self.elapsed_s
        if not isinstance(entry, dict) or not elapsed:
            return None
        samples = as_float(entry.get("samples"))
        return samples / elapsed if samples else None

    @property
    def skipped_fraction(self):
        skipped = as_float(self.data.get("skipped_ticks"))
        completed = as_float(self.data.get("completed_ticks"))
        if skipped is None or completed is None or skipped + completed <= 0:
            return None
        return skipped / (skipped + completed)

    @property
    def process_cpu_percent(self):
        value = as_float(self.data.get("process_cpu_percent"))
        if value is not None:
            return value
        seconds = as_float(self.data.get("process_cpu_seconds"))
        elapsed = self.elapsed_s
        return 100 * seconds / elapsed if seconds is not None and elapsed else None

    @property
    def resources(self):
        rows = self.data.get("resources")
        return [row for row in rows if isinstance(row, dict)] if isinstance(rows, list) else []

    def max_temperature(self):
        values = []
        for row in self.resources:
            temperatures = row.get("temperatures_c")
            if isinstance(temperatures, dict):
                values.extend(as_float(value) for value in temperatures.values())
        values = [value for value in values if value is not None]
        return max(values) if values else None

    def min_available_memory_kib(self):
        values = [as_float(row.get("available_memory_kib")) for row in self.resources]
        values = [value for value in values if value is not None]
        return min(values) if values else None

    def system_cpu_series(self):
        """整机 CPU 占用，由独立监控通道的 /proc/stat 计数器逐间隔重算。"""
        samples = self.monitor_samples()
        series = []
        previous = None
        origin = None
        for sample in samples:
            stamp = as_float(sample.get("epoch_s"))
            if origin is None and stamp is not None:
                origin = stamp
            counters = sample.get("cpu") if isinstance(sample, dict) else None
            if not isinstance(counters, dict):
                previous = None
                continue
            busy = as_float(counters.get("busy"))
            total = as_float(counters.get("total"))
            if busy is None or total is None:
                previous = None
                continue
            if previous is not None and total > previous[1]:
                when = stamp - origin if stamp is not None and origin is not None else None
                series.append((when, 100 * (busy - previous[0]) / (total - previous[1])))
            previous = (busy, total)
        return series if series else None

    def monitor_samples(self):
        samples = (self.monitor or {}).get("samples")
        return [sample for sample in samples if isinstance(sample, dict)] if isinstance(samples, list) else []

    def device_cpu_percent(self):
        return as_float((self.monitor or {}).get("device_cpu_percent"))

    def device_cpu_interval_max(self):
        return as_float((self.monitor or {}).get("device_cpu_percent_interval_max"))

    def loadavg_1min_max(self):
        return as_float((self.monitor or {}).get("loadavg_1min_max"))

    def monitor_time_series(self):
        samples = self.monitor_samples()
        stamps = [as_float(sample.get("epoch_s")) for sample in samples]
        stamps = [stamp for stamp in stamps if stamp is not None]
        if not stamps:
            return []
        origin = stamps[0]
        return [stamp - origin for stamp in stamps]

    def cpu_series(self):
        """进程 CPU 曲线：由 process_cpu_seconds 与 elapsed_s 的相邻差分重算，首样本跳过。"""
        series = []
        previous = None
        for row in self.resources:
            elapsed = as_float(row.get("elapsed_s"))
            seconds = as_float(row.get("process_cpu_seconds"))
            if elapsed is None or seconds is None:
                previous = None
                continue
            if previous is not None and elapsed > previous[1]:
                series.append((elapsed, 100 * (seconds - previous[0]) / (elapsed - previous[1])))
            previous = (seconds, elapsed)
        return series

    def memory_series(self):
        return [as_float(row.get("available_memory_kib")) for row in self.resources]

    def temperature_series(self):
        series = []
        for row in self.resources:
            temperatures = row.get("temperatures_c")
            values = []
            if isinstance(temperatures, dict):
                values = [as_float(value) for value in temperatures.values()]
            values = [value for value in values if value is not None]
            series.append(max(values) if values else None)
        return series

    def time_series(self):
        return [as_float(row.get("elapsed_s")) for row in self.resources]


@dataclass
class BoardSet:
    directory: Path
    profiles: list
    manifest: Path | None = None
    expected: list = field(default_factory=list)
    missing: list = field(default_factory=list)
    sources: list = field(default_factory=list)
    meta: dict = field(default_factory=dict)

    def completed(self):
        return [profile for profile in self.profiles if profile.completed]

    def incomplete(self):
        return [profile for profile in self.profiles if not profile.completed]

    def by_name(self, name: str):
        for profile in self.profiles:
            if profile.name == name:
                return profile
        return None

    def reference(self):
        """阶段与资源明细使用的参考配置：整幅 RMUC2027 地形优先，其次持续负载。"""
        for name in ("rmuc2027_15", "rmuc2027-15", "sustained15", "sustained-15hz"):
            profile = self.by_name(name)
            if profile is not None and profile.completed:
                return profile
        completed = self.completed()
        return completed[0] if completed else self.profiles[0]


def load_board(root: Path) -> BoardSet:
    directory, _origin = board_input_dir(root)
    summary_path = directory / "summary.json"
    if not summary_path.is_file():
        raise MissingData(f"缺少板端汇总文件：{summary_path}")
    summary = read_json(summary_path)
    entries = summary.get("profiles")
    if not isinstance(entries, list) or not entries:
        raise MissingData(f"{summary_path} 的 profiles 为空")
    manifest_path = directory / "manifest.json"
    expected = []
    if manifest_path.is_file():
        names = read_json(manifest_path).get("profiles")
        if isinstance(names, list):
            expected = [str(name) for name in names]
    profiles = []
    for entry in entries:
        if not isinstance(entry, dict):
            continue
        name = entry.get("profile")
        if not isinstance(name, str):
            continue
        measurement_path = directory / f"{name}.json"
        measurement = {}
        if measurement_path.is_file() and measurement_path.stat().st_size > 0:
            loaded = read_json(measurement_path)
            if isinstance(loaded, dict) and loaded.get("stages"):
                measurement = loaded
        profiles.append(
            BoardProfile(
                name=name,
                path=measurement_path,
                data=measurement,
                entry=entry,
                monitor=entry.get("device"),
                failed=not measurement,
            )
        )
    if not any(profile.completed for profile in profiles):
        raise MissingData(f"{directory} 下没有完成校验的板端测量结果")
    present = {profile.name for profile in profiles}
    sources = [summary_path, *[profile.path for profile in profiles if profile.completed]]
    if manifest_path.is_file():
        sources.append(manifest_path)
    return BoardSet(
        directory=directory,
        profiles=profiles,
        manifest=manifest_path if manifest_path.is_file() else None,
        expected=expected,
        missing=[name for name in expected if name not in present],
        sources=sources,
        meta={key: value for key, value in summary.items() if key != "profiles"},
    )


# ---------------------------------------------------------------- C：定位


@dataclass
class LocRecord:
    window: str
    scenario: str
    mode: str
    communication: str
    seed: int | None
    rmse_xy_m: float | None
    p50_xy_m: float | None
    p95_xy_m: float | None
    max_xy_m: float | None
    xy_valid_fraction: float | None
    structural_valid_fraction: float | None
    false_valid_fraction: float | None
    longest_invalid_s: float | None
    uwb_accept_rate: float | None
    occluded_rays_per_frame: float | None
    input_fingerprint: str | None
    raw: dict


@dataclass
class Localization:
    paths: list
    records: list
    key_map: dict = field(default_factory=dict)
    meta: dict = field(default_factory=dict)
    sensor_model: list = field(default_factory=list)
    paired: list = field(default_factory=list)

    def windows(self):
        return sorted({record.window for record in self.records})

    def primary_window(self):
        windows = self.windows()
        if "transit" in windows:
            return "transit"
        return windows[0] if windows else "transit"

    def seeds(self):
        return sorted({record.seed for record in self.records if record.seed is not None})

    def select(self, scenario=None, mode=None, communication=None, window=None):
        selected_window = self.primary_window() if window is None else window
        return [
            record
            for record in self.records
            if (scenario is None or record.scenario == scenario)
            and (mode is None or record.mode == mode)
            and (communication is None or record.communication == communication)
            and (selected_window == "*" or record.window == selected_window)
        ]


METRIC_KEYS = {
    "rmse_xy_m": ("xy_rmse_m", "rmse_xy_m", "rmse_m", "rmse_xy", "rmse"),
    "p50_xy_m": ("xy_p50_m", "p50_xy_m", "p50_m", "median_xy_m", "median_m", "p50"),
    "p95_xy_m": ("xy_p95_m", "p95_xy_m", "p95_m", "p95"),
    "max_xy_m": ("max_xy_error_m", "max_xy_m", "max_m", "max_error_m", "max"),
    "xy_valid_fraction": (
        "xy_valid_fraction",
        "fraction_xy_valid",
        "xy_valid_ratio",
        "valid_fraction",
        "xy_valid",
    ),
    "structural_valid_fraction": (
        "xy_structural_fraction",
        "structural_valid_fraction",
        "fraction_structural_valid",
        "structural_valid_ratio",
        "structural_valid",
    ),
    "false_valid_fraction": (
        "false_valid_fraction",
        "fraction_false_valid",
        "false_valid_ratio",
        "false_valid",
    ),
    "longest_invalid_s": (
        "longest_invalid_s",
        "longest_invalid_duration_s",
        "max_invalid_duration_s",
    ),
    "uwb_accept_rate": (
        "uwb_accept_fraction",
        "uwb_accept_rate",
        "peer_accept_rate",
        "uwb_accept_ratio",
    ),
    "occluded_rays_per_frame": (
        "robot_occluded_rays_per_frame",
        "occluded_rays_per_frame",
        "robot_occluded_rays_mean",
        "robot_occluded_rays",
    ),
    "input_fingerprint": (
        "input_checksum",
        "input_fingerprint",
        "fingerprint",
        "checksum",
    ),
}


def _run_records(raw):
    if isinstance(raw, list):
        return raw
    if isinstance(raw, dict):
        for key in ("runs", "results", "experiments", "cases", "records"):
            value = raw.get(key)
            if isinstance(value, list) and value:
                return value
    return []


def _vehicle_metrics(record):
    for key in ("vehicles", "per_vehicle", "agents", "drones"):
        value = record.get(key)
        if isinstance(value, list) and value:
            entries = [entry for entry in value if isinstance(entry, dict)]
            if entries:
                return entries
    return []


def normalize_localization(paths: list) -> Localization:
    records = []
    key_map = {}
    meta = {}
    sensor_model = []
    paired = []
    for path in paths:
        raw = read_json(path)
        config = raw.get("config") if isinstance(raw, dict) else None
        config = config if isinstance(config, dict) else {}
        if isinstance(raw, dict):
            for key in (
                "rates_hz",
                "sensor_noise",
                "initialization",
                "limitations",
                "tof_geometry",
                "terrain",
                "trajectory",
                "communication_modes",
                "fusion_modes",
                "profiles",
                "scenario_groups_excluded",
                "tof_error_model",
                "generator",
                "scenarios",
            ):
                if key in raw and key not in meta:
                    meta[key] = raw[key]
            rows = raw.get("sensor_model")
            if isinstance(rows, list):
                sensor_model.extend(row for row in rows if isinstance(row, dict))
            rows = raw.get("paired_by_seed")
            if isinstance(rows, list):
                paired.extend(row for row in rows if isinstance(row, dict))
        for entry in _run_records(raw):
            if not isinstance(entry, dict):
                continue
            scenario = canonical(
                pick(entry, "scenario", "scene", "condition")[0] or config.get("scenario"),
                SCENARIO_ALIASES,
            )
            mode = canonical(
                pick(entry, "mode", "sensor_mode", "fusion", "variant")[0] or config.get("mode"),
                MODE_ALIASES,
            )
            communication = canonical(
                pick(entry, "communication", "comm", "comms", "link", "network")[0]
                or config.get("communication"),
                COMM_ALIASES,
            )
            if scenario is None or mode is None or communication is None:
                continue
            window_value, _ = pick(entry, "window", "phase", "segment")
            window = window_value.strip() if isinstance(window_value, str) else "transit"
            seed_value, _ = pick(entry, "seed", "random_seed", "rng_seed")
            seed = int(seed_value) if isinstance(seed_value, (int, float)) else None
            values = {}
            for field_name, candidates in METRIC_KEYS.items():
                value, used = pick(entry, *candidates)
                if used is not None:
                    key_map.setdefault(field_name, used)
                values[field_name] = value
            vehicles = _vehicle_metrics(entry)
            if vehicles:
                for field_name in ("rmse_xy_m", "p50_xy_m", "p95_xy_m"):
                    if as_float(values[field_name]) is None:
                        values[field_name] = mean(
                            [
                                as_float(pick(vehicle, *METRIC_KEYS[field_name])[0])
                                for vehicle in vehicles
                            ]
                        )
                if as_float(values["max_xy_m"]) is None:
                    maxima = [
                        as_float(pick(vehicle, *METRIC_KEYS["max_xy_m"])[0]) for vehicle in vehicles
                    ]
                    maxima = [value for value in maxima if value is not None]
                    values["max_xy_m"] = max(maxima) if maxima else None
                if as_float(values["longest_invalid_s"]) is None:
                    durations = [
                        as_float(pick(vehicle, *METRIC_KEYS["longest_invalid_s"])[0])
                        for vehicle in vehicles
                    ]
                    durations = [value for value in durations if value is not None]
                    values["longest_invalid_s"] = max(durations) if durations else None
            records.append(
                LocRecord(
                    window=window,
                    scenario=scenario,
                    mode=mode,
                    communication=communication,
                    seed=seed,
                    rmse_xy_m=as_float(values["rmse_xy_m"]),
                    p50_xy_m=as_float(values["p50_xy_m"]),
                    p95_xy_m=as_float(values["p95_xy_m"]),
                    max_xy_m=as_float(values["max_xy_m"]),
                    xy_valid_fraction=as_float(values["xy_valid_fraction"]),
                    structural_valid_fraction=as_float(values["structural_valid_fraction"]),
                    false_valid_fraction=as_float(values["false_valid_fraction"]),
                    longest_invalid_s=as_float(values["longest_invalid_s"]),
                    uwb_accept_rate=as_float(values["uwb_accept_rate"]),
                    occluded_rays_per_frame=as_float(values["occluded_rays_per_frame"]),
                    input_fingerprint=(
                        str(values["input_fingerprint"])
                        if values["input_fingerprint"] is not None
                        else None
                    ),
                    raw=entry,
                )
            )
    if not records:
        raise MissingData(
            "定位结果中未找到带 scenario、mode、communication 的运行记录："
            + ", ".join(str(path) for path in paths)
        )
    return Localization(
        paths=paths,
        records=records,
        key_map=key_map,
        meta=meta,
        sensor_model=sensor_model,
        paired=paired,
    )


def localization_paths(root: Path) -> tuple:
    """返回 (路径列表, 来源标记)；优先入库副本，缺失时回退到 build 下的原始产物。"""
    tracked = root / RESULTS_RELATIVE / LOCALIZATION_COPY_NAME
    if tracked.is_file():
        return [tracked], "tracked"
    base = root / "build" / "research-20261023"
    if not base.is_dir():
        raise MissingData(f"缺少定位结果：{tracked} 与 {base} 均不存在")
    paths = sorted(
        path
        for path in base.glob("localization-*.json")
        if not path.name.endswith(".manifest.json")
    )
    if not paths:
        raise MissingData(f"{base} 下没有 localization-*.json")
    return paths, "build"


def board_input_dir(root: Path) -> tuple:
    """返回 (板端运行目录, 来源标记)；优先入库副本，缺失时回退到 logs 下的原始产物。"""
    tracked = root / RESULTS_RELATIVE / BOARD_COPY_DIR
    if tracked.is_dir():
        runs = sorted(path for path in tracked.iterdir() if _is_board_batch(path))
        if runs:
            return runs[-1], "tracked"
    base = root / "logs" / "research-20261023"
    if not base.is_dir():
        raise MissingData(f"缺少板端结果：{tracked} 与 {base} 均不存在")
    runs = sorted(path for path in base.iterdir() if _is_board_batch(path))
    if not runs:
        raise MissingData(f"{base} 下没有运行目录")
    return runs[-1], "logs"


def _is_board_batch(path: Path) -> bool:
    """CPU 板端负载批次：nano-* 前缀，含 summary.json 与 6 组完成配置的原始 JSON。"""
    if not path.is_dir() or not path.name.startswith("nano-"):
        return False
    if not (path / "summary.json").is_file():
        return False
    return all(
        (path / f"{name}.json").is_file() and (path / f"{name}.json").stat().st_size > 0
        for name in BOARD_EXPECTED_PROFILES
    )


def board_localization_input_dir(root: Path) -> tuple:
    """返回 (板端完整图定位目录, 来源标记)；优先入库副本，缺失时回退到 build 产物。"""
    tracked = root / RESULTS_RELATIVE / BOARD_LOCALIZATION_COPY_DIR
    if tracked.is_dir() and any(path.is_dir() for path in tracked.iterdir()):
        return tracked, "tracked"
    base = root / "build" / BOARD_LOCALIZATION_COPY_DIR
    if not base.is_dir():
        raise MissingData(f"缺少板端完整图定位结果：{tracked} 与 {base} 均不存在")
    return base, "build"


@dataclass
class BoardLocalizationRun:
    name: str
    result: dict
    manifest: dict
    result_path: Path
    manifest_path: Path

    @property
    def paced(self):
        return bool((self.result.get("loop") or {}).get("paced"))

    def loop(self, key):
        return as_float((self.result.get("loop") or {}).get(key))

    def memory(self, key):
        return as_float((self.result.get("memory") or {}).get(key))

    def map_value(self, key):
        return as_float((self.result.get("map") or {}).get(key))

    def tof(self, key):
        return as_float((self.result.get("tof") or {}).get(key))

    def vehicle(self, key):
        vehicles = self.result.get("vehicles") or [{}]
        return as_float(vehicles[0].get(key))

    def input_entry(self, name):
        entry = ((self.manifest.get("inputs") or {}).get(name)) or {}
        return entry


@dataclass
class BoardLocalization:
    directory: Path
    origin: str
    runs: list = field(default_factory=list)
    sources: list = field(default_factory=list)

    def by_name(self, name: str):
        for run in self.runs:
            if run.name == name:
                return run
        return None

    def paced_run(self):
        for run in self.runs:
            if run.paced:
                return run
        return self.runs[-1] if self.runs else None

    def throughput_run(self):
        for run in self.runs:
            if not run.paced:
                return run
        return self.runs[0] if self.runs else None


def load_board_localization(root: Path) -> BoardLocalization:
    directory, origin = board_localization_input_dir(root)
    runs = []
    sources = []
    for run_dir in sorted(path for path in directory.iterdir() if path.is_dir()):
        result_path = run_dir / "result.json"
        if not result_path.is_file():
            continue
        manifest_path = run_dir / "manifest.json"
        runs.append(
            BoardLocalizationRun(
                name=run_dir.name,
                result=read_json(result_path),
                manifest=read_json(manifest_path) if manifest_path.is_file() else {},
                result_path=result_path,
                manifest_path=manifest_path,
            )
        )
        sources.append(result_path)
        if manifest_path.is_file():
            sources.append(manifest_path)
    if not runs:
        raise MissingData(f"{directory} 下没有完整图定位结果")
    return BoardLocalization(directory=directory, origin=origin, runs=runs, sources=sources)


def localization_ab_input_dir(root: Path) -> tuple:
    """返回 (板端定位 A/B 目录, 来源标记)；优先入库副本，缺失时回退到 build 产物。"""
    tracked = root / RESULTS_RELATIVE / LOCALIZATION_AB_COPY_DIR
    if (tracked / LOCALIZATION_AB_BATCH).is_file():
        return tracked, "tracked"
    base = root / LOCALIZATION_AB_SOURCE_DIR
    if (base / LOCALIZATION_AB_BATCH).is_file():
        return base, "build"
    raise MissingData(f"缺少板端定位 A/B 结果：{tracked} 与 {base} 均不存在")


@dataclass
class LocalizationAbPair:
    """同一模式与定频设置下，baseline 与 new 两个二进制的一组结果。"""

    mode: str
    paced: bool
    results: dict = field(default_factory=dict)
    configs: dict = field(default_factory=dict)

    @property
    def label(self) -> str:
        return f"{self.mode}-{'paced' if self.paced else 'throughput'}"

    def raw(self, binary: str) -> dict:
        return self.results.get(binary) or {}

    def config(self, binary: str) -> dict:
        return self.configs.get(binary) or {}

    def loop(self, binary: str, key: str):
        return as_float((self.raw(binary).get("loop") or {}).get(key))

    def timing(self, binary: str, key: str):
        return as_float((self.raw(binary).get("timing") or {}).get(key))

    def timing_stat(self, binary: str, name: str, key: str):
        """嵌套计时字段的统计量，例如 timing_stat('baseline', 'schedule_lag_ms', 'p95')。"""
        return as_float(((self.raw(binary).get("timing") or {}).get(name) or {}).get(key))

    def measurement(self, binary: str, key: str):
        return (self.raw(binary).get("measurement") or {}).get(key)

    def accuracy(self, binary: str, key: str):
        return as_float(self.raw(binary).get(key))

    def remote_wall(self, binary: str):
        return as_float(self.config(binary).get("remote_wall_s"))

    def map_load(self, binary: str):
        return as_float((self.config(binary).get("map") or {}).get("load_s"))

    def same_fingerprints(self) -> bool:
        """同模式 baseline 与 new 的输入指纹与 ToF 指纹是否相同。"""
        keys = ("input_fingerprint_fnv1a64", "tof_fingerprint_fnv1a64")
        return all(
            self.measurement("baseline", key) == self.measurement("new", key)
            for key in keys
        )


@dataclass
class LocalizationAb:
    directory: Path
    origin: str
    batch: dict = field(default_factory=dict)
    pairs: dict = field(default_factory=dict)
    sources: list = field(default_factory=list)

    def pair(self, mode: str, paced: bool):
        return self.pairs.get((mode, paced))

    def paced_pairs(self) -> list:
        return [self.pair(mode, True) for mode in LOCALIZATION_AB_MODES]

    def mode_fingerprints_differ(self) -> bool:
        """synth 与 file 的输入指纹是否不同：不同输入，不做跨模式配对。"""
        synth = self.pair("synth", True)
        file = self.pair("file", True)
        if synth is None or file is None:
            return False
        return synth.measurement("baseline", "input_fingerprint_fnv1a64") != file.measurement(
            "baseline", "input_fingerprint_fnv1a64"
        )


def load_localization_ab(root: Path) -> LocalizationAb:
    directory, origin = localization_ab_input_dir(root)
    batch_path = directory / LOCALIZATION_AB_BATCH
    batch = read_json(batch_path)
    ab = LocalizationAb(directory=directory, origin=origin, batch=batch)
    ab.sources.append(batch_path)
    provenance_path = directory / LOCALIZATION_AB_PROVENANCE
    if provenance_path.is_file():
        ab.sources.append(provenance_path)
    configs = {}
    for config in batch.get("configurations") or []:
        paced = str(config.get("paced")) in ("1", "true", "True")
        configs[(str(config.get("mode")), paced, str(config.get("binary")))] = config
    for pattern in LOCALIZATION_AB_GLOBS:
        for path in sorted(directory.glob(pattern)):
            parts = path.stem.split("_")
            if len(parts) != 4 or parts[0] != "result":
                continue
            _, binary, mode, paced_flag = parts
            paced = paced_flag == "1"
            pair = ab.pairs.get((mode, paced))
            if pair is None:
                pair = LocalizationAbPair(mode=mode, paced=paced)
                ab.pairs[(mode, paced)] = pair
            pair.results[binary] = read_json(path)
            pair.configs[binary] = configs.get((mode, paced, binary)) or {}
            ab.sources.append(path)
    for mode in LOCALIZATION_AB_MODES:
        for paced in (False, True):
            pair = ab.pairs.get((mode, paced))
            if pair is None:
                raise MissingData(f"{directory} 下缺少 {mode} 的定频/非定频结果")
            for binary in LOCALIZATION_AB_BINARIES:
                if binary not in pair.results:
                    raise MissingData(f"{directory} 下缺少 {pair.label} 的 {binary} 结果")
    return ab


@dataclass
class LocalizationRealtimeEvidence:
    path: Path
    data: dict = field(default_factory=dict)
    sources: list = field(default_factory=list)

    def value(self, *keys):
        node = self.data
        for key in keys:
            if not isinstance(node, dict):
                return None
            node = node.get(key)
        return node

    def number(self, *keys):
        return as_float(self.value(*keys))


def load_localization_realtime_evidence(root: Path) -> LocalizationRealtimeEvidence:
    path = root / LOCALIZATION_REALTIME_EVIDENCE
    if not path.is_file():
        raise MissingData(f"缺少板端定位实时性证据：{path}")
    return LocalizationRealtimeEvidence(
        path=path, data=read_json(path), sources=[path]
    )


@dataclass
class CompanionTests:
    path: Path
    total: int
    passed: int
    failed: int
    runner_sha256: str
    runner_bytes: int = None
    sources: list = field(default_factory=list)

    def log_sha256(self) -> str:
        return sha256_file(self.path)


def load_companion_tests(root: Path, evidence: LocalizationRealtimeEvidence) -> CompanionTests:
    """读取入库的 CTest 日志并统计用例数，同时核对证据中的日志摘要与 runner 哈希。

    日志 SHA-256 与字节数必须与 localization-realtime-evidence.json 中该次测试的固定记录一致，
    用例数需满足 total == passed + failed，避免误用其他批次的日志；runner 哈希同样取自证据，
    本地 binary 只在哈希相等时才附字节数，不复制大文件，也不把后来的构建当作该次构建。
    """
    tracked = root / RESULTS_RELATIVE / COMPANION_TEST_LOG_COPY_DIR / COMPANION_TEST_LOG_NAME
    source = root / COMPANION_TEST_LOG_SOURCE
    path = tracked if tracked.is_file() else source
    if not path.is_file():
        raise MissingData(f"缺少 companion 测试日志：{tracked} 与 {source} 均不存在")
    expected_sha = evidence.value(*COMPANION_EVIDENCE_KEY, "log_sha256")
    expected_bytes = evidence.value(*COMPANION_EVIDENCE_KEY, "log_bytes")
    actual_sha = sha256_file(path)
    actual_bytes = path.stat().st_size
    if expected_sha and actual_sha != expected_sha:
        raise MissingData(f"{path} 的 SHA-256 {actual_sha} 与该次测试记录 {expected_sha} 不一致")
    if expected_bytes is not None and actual_bytes != expected_bytes:
        raise MissingData(f"{path} 的字节数 {actual_bytes} 与该次测试记录 {expected_bytes} 不一致")
    total = passed = failed = 0
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        head, separator, _tail = stripped.partition(" Testing: ")
        if separator and "/" in head and head.rsplit("/", 1)[-1].isdigit():
            total += 1
        elif stripped == "Test Passed.":
            passed += 1
        elif stripped.startswith("Test Failed"):
            failed += 1
    if total != passed + failed:
        raise MissingData(f"companion 日志用例计数不一致：{total} != {passed} + {failed}")
    runner_sha256 = str(evidence.value(*COMPANION_EVIDENCE_KEY, "runner_sha256") or "")
    runner = root / COMPANION_RUNNER
    runner_bytes = None
    if runner_sha256 and runner.is_file() and sha256_file(runner) == runner_sha256:
        runner_bytes = runner.stat().st_size
    return CompanionTests(
        path=path,
        total=total,
        passed=passed,
        failed=failed,
        runner_sha256=runner_sha256,
        runner_bytes=runner_bytes,
        sources=[path],
    )


def npu_input_dir(root: Path) -> tuple:
    """返回 (NPU 推理结果目录, 来源标记)；优先入库副本，缺失时回退到 build 产物。"""
    tracked = root / RESULTS_RELATIVE / NPU_COPY_DIR
    if (tracked / "board").is_dir():
        return tracked, "tracked"
    base = root / "build" / NPU_COPY_DIR
    if (base / "board").is_dir():
        return base, "build"
    raise MissingData(f"缺少 NPU 推理结果：{tracked} 与 {base} 均不存在")


@dataclass
class NpuEvidence:
    directory: Path
    origin: str
    batch1: dict = field(default_factory=dict)
    batch1_stamp: str = ""
    bf16_stamp: str = ""
    int8_stamp: str = ""
    batch1_manifest: dict = field(default_factory=dict)
    batch2_manifest: dict = field(default_factory=dict)
    bf16: dict = field(default_factory=dict)
    int8: dict = field(default_factory=dict)
    bf16_frames: list = field(default_factory=list)
    int8_frames: list = field(default_factory=list)
    mixed: dict = field(default_factory=dict)
    mixed_frames: list = field(default_factory=list)
    provenance: dict = field(default_factory=dict)
    host_compare: dict = field(default_factory=dict)
    sources: list = field(default_factory=list)

    def frames(self, name: str):
        if name == "bf16":
            return self.bf16_frames
        if name == "mixed":
            return self.mixed_frames
        return self.int8_frames

    def detected_frames(self, name: str) -> int:
        return sum(1 for frame in self.frames(name) if (frame.get("detection_count") or 0) > 0)

    def score_range(self, name: str):
        """验证帧中检测置信度的最小与最大值；无检测时返回 None。"""
        scores = [
            as_float(detection.get("score"))
            for frame in self.frames(name)
            for detection in (frame.get("detections") or [])
        ]
        scores = [score for score in scores if score is not None]
        return (min(scores), max(scores)) if scores else None

    def measured_runner_sha(self) -> str:
        """实测 runner 的远端 SHA-256，取自 provenance 而不是本地后续改动。"""
        entry = (self.provenance.get("files") or {}).get("npu_forward_runner") or {}
        return str(entry.get("remote_sha256") or "")

    @staticmethod
    def stage(report: dict, key: str):
        return as_float(((report.get("stage_ms") or {}).get(key) or {}).get("mean"))

    @staticmethod
    def peak_rss(report: dict):
        return as_float((report.get("rss_kb") or {}).get("peak"))

    @staticmethod
    def end_to_end_hz(report: dict):
        return as_float((report.get("end_to_end") or {}).get("hz"))

    @staticmethod
    def process_cpu(report: dict):
        return as_float((report.get("process_cpu") or {}).get("percent_of_wall"))

    @staticmethod
    def machine_cpu(report: dict):
        return as_float((report.get("machine_cpu") or {}).get("busy_percent"))


def load_npu(root: Path) -> NpuEvidence:
    directory, origin = npu_input_dir(root)
    board = directory / "board"
    evidence = NpuEvidence(directory=directory, origin=origin)
    for run in sorted(path for path in board.iterdir() if path.is_dir()):
        manifest = run / "manifest.json"
        if (run / "armor_report.json").is_file():
            evidence.batch1 = read_json(run / "armor_report.json")
            evidence.batch1_stamp = run.name
            evidence.sources.append(run / "armor_report.json")
            if (run / "provenance.json").is_file():
                evidence.sources.append(run / "provenance.json")
            if manifest.is_file():
                evidence.batch1_manifest = read_json(manifest)
                evidence.sources.append(manifest)
        if (run / "bf16_timing.json").is_file():
            evidence.bf16 = read_json(run / "bf16_timing.json")
            evidence.bf16_stamp = run.name
            evidence.sources.append(run / "bf16_timing.json")
            if manifest.is_file():
                evidence.batch2_manifest = read_json(manifest)
                evidence.sources.append(manifest)
            for name in (
                "tensor-comparison.json",
                "provenance.json",
                "device-before.txt",
                "device-after.txt",
            ):
                if (run / name).is_file():
                    evidence.sources.append(run / name)
            if (run / "provenance.json").is_file():
                evidence.provenance = read_json(run / "provenance.json")
            evidence.bf16_frames = [
                read_json(path) for path in sorted(run.glob("bf16_frame_*.json"))
            ]
            evidence.sources.extend(sorted(run.glob("bf16_frame_*.json")))
            if (run / "int8q_timing.json").is_file():
                evidence.mixed = read_json(run / "int8q_timing.json")
                evidence.sources.append(run / "int8q_timing.json")
                evidence.mixed_frames = [
                    read_json(path) for path in sorted(run.glob("int8q_frame_*.json"))
                ]
                evidence.sources.extend(sorted(run.glob("int8q_frame_*.json")))
        if (run / "int8_timing.json").is_file():
            evidence.int8 = read_json(run / "int8_timing.json")
            evidence.int8_stamp = run.name
            evidence.sources.append(run / "int8_timing.json")
            for name in ("tensor-comparison.json", "provenance.json", "device-before.txt", "device-after.txt"):
                if (run / name).is_file():
                    evidence.sources.append(run / name)
            evidence.int8_frames = [
                read_json(path) for path in sorted(run.glob("int8_frame_*.json"))
            ]
            evidence.sources.extend(sorted(run.glob("int8_frame_*.json")))
    host = directory / "host" / "tensor-compare.json"
    if host.is_file():
        evidence.host_compare = read_json(host)
        evidence.sources.append(host)
    if not evidence.bf16:
        raise MissingData(f"{directory} 下没有 NPU BF16 计时结果")
    return evidence


def npu_optimization_input_dir(root: Path) -> tuple:
    """返回 (采用批次目录, 来源标记)；优先入库副本，缺失时回退到 logs 下的固定批次。"""
    tracked = root / RESULTS_RELATIVE / NPU_OPT_COPY_DIR / "board" / NPU_OPT_STAMP
    if (tracked / NPU_OPT_BATCHES[0]).is_dir():
        return tracked, "tracked"
    base = root / NPU_OPT_SOURCE_ROOT
    if (base / NPU_OPT_BATCHES[0]).is_dir():
        return base, "logs"
    raise MissingData(f"缺少 NPU 输入路径优化结果：{tracked} 与 {base} 均不存在")


def npu_optimization_evidence(root: Path) -> dict:
    """读取固定的优化证据文件，核对交付基线，并校验采用批次与报告固定批次一致。"""
    path = root / NPU_OPT_EVIDENCE
    if not path.is_file():
        return {}
    verify_text_source(
        path, "NPU 优化证据", NPU_OPT_EVIDENCE_BYTES, NPU_OPT_EVIDENCE_SHA256
    )
    evidence = read_json(path)
    adopted = str((evidence.get("adopted_batch") or {}).get("board_run_stamp") or "")
    if adopted and adopted != NPU_OPT_STAMP:
        raise MissingData(
            f"{path} 的采用批次为 {adopted}，与固定批次 {NPU_OPT_STAMP} 不一致"
        )
    return evidence


@dataclass
class NpuOptimizationBatch:
    name: str
    directory: Path
    manifest: dict = field(default_factory=dict)
    reports: dict = field(default_factory=dict)
    frames: dict = field(default_factory=dict)
    sources: list = field(default_factory=list)

    def report(self, tag: str) -> dict:
        return self.reports.get(tag) or {}

    def frame_counts(self, tag: str) -> list:
        return [int(frame.get("detection_count") or 0) for frame in self.frames.get(tag, [])]

    def frames_match(self) -> bool:
        """同批基线与候选的逐帧检测数是否一致。"""
        baseline = self.frame_counts("bf16")
        candidate = self.frame_counts("bf16in")
        return bool(baseline) and baseline == candidate


@dataclass
class NpuOptimization:
    directory: Path
    origin: str
    stamp: str
    batches: dict = field(default_factory=dict)
    evidence: dict = field(default_factory=dict)
    host_verification: dict = field(default_factory=dict)
    conversion_report: dict = field(default_factory=dict)
    sources: list = field(default_factory=list)

    def batch(self, name: str):
        return self.batches.get(name)

    def adopted(self):
        return self.batch(NPU_OPT_BATCHES[0])

    def frames_bitwise_identical(self) -> bool:
        """输出张量逐位一致，取自优化证据的板端帧核验。"""
        verification = self.evidence.get("board_frame_verification") or {}
        return bool(verification.get("all_bitwise_identical"))


def load_npu_optimization(root: Path) -> NpuOptimization:
    directory, origin = npu_optimization_input_dir(root)
    optimization = NpuOptimization(
        directory=directory,
        origin=origin,
        stamp=NPU_OPT_STAMP,
        evidence=npu_optimization_evidence(root),
    )
    evidence_path = root / NPU_OPT_EVIDENCE
    if evidence_path.is_file():
        optimization.sources.append(evidence_path)
    for name in NPU_OPT_BATCHES:
        batch_dir = directory / name
        if not batch_dir.is_dir():
            raise MissingData(f"{directory} 下缺少批次 {name}")
        entry = NpuOptimizationBatch(name=name, directory=batch_dir)
        manifest_path = batch_dir / "manifest.json"
        if manifest_path.is_file():
            entry.manifest = read_json(manifest_path)
            entry.sources.append(manifest_path)
        for text_name in NPU_OPT_TEXT:
            path = batch_dir / text_name
            if path.is_file():
                entry.sources.append(path)
        for timing in NPU_OPT_TIMINGS:
            path = batch_dir / timing
            if path.is_file():
                entry.reports[timing.split("_")[0]] = read_json(path)
                entry.sources.append(path)
        for pattern in NPU_OPT_FRAME_GLOBS:
            tag = pattern.split("_")[0]
            paths = sorted(batch_dir.glob(pattern))
            entry.frames[tag] = [read_json(path) for path in paths]
            entry.sources.extend(paths)
        if not entry.reports.get("bf16"):
            raise MissingData(f"{batch_dir} 下没有 BF16 计时结果")
        optimization.batches[name] = entry
    host_path = root / RESULTS_RELATIVE / NPU_OPT_HOST_VERIFICATION
    if host_path.is_file():
        optimization.host_verification = read_json(host_path)
        optimization.sources.append(host_path)
    conversion_path = (
        root / RESULTS_RELATIVE / NPU_OPT_COPY_DIR / NPU_OPT_CONVERSION_REPORT.name
    )
    if conversion_path.is_file():
        optimization.conversion_report = read_json(conversion_path)
        optimization.sources.append(conversion_path)
    return optimization


def load_json_source(root: Path, relative: Path, label: str) -> dict:
    """读取入库的聚合证据 JSON；缺失即报错，不做静默回退。"""
    path = root / relative
    if not path.is_file():
        raise MissingData(f"缺少{label}：{path}")
    return read_json(path)


@dataclass
class BoardHealth:
    """2026-10-25 板端只读健康复核：网络可达但 SSH 未建立，无法登录复测。"""

    directory: Path
    summary: dict
    attempts: list
    sources: list = field(default_factory=list)

    def network_reachable(self) -> bool:
        icmp = self.summary.get("icmp") or {}
        sent = int(icmp.get("sent") or 0)
        received = int(icmp.get("received") or 0)
        return sent > 0 and received == sent and as_float(icmp.get("loss_percent")) == 0.0

    def ssh_banner_received(self) -> bool:
        return bool(self.summary.get("ssh_banner_received"))

    def ssh_authenticated(self) -> bool:
        return bool(self.summary.get("ssh_authenticated"))

    def retest_possible(self) -> bool:
        return bool(self.summary.get("connection_recovered")) or self.ssh_authenticated()

    def root_cause_known(self) -> bool:
        return bool(self.summary.get("root_cause_known"))


def load_board_health(root: Path) -> BoardHealth:
    """读取板端健康复核原始证据并核对入库字节；条件与报告表述不符即报错。"""
    for path, expected_bytes, expected_sha256 in BOARD_HEALTH_FILES:
        verify_byte_source(root / path, "板端健康复核原始证据", expected_bytes, expected_sha256)
    summary = read_json(root / BOARD_HEALTH_SUMMARY)
    attempts = [read_json(root / path) for path in BOARD_HEALTH_ATTEMPTS]
    for attempt in attempts:
        if (
            attempt.get("connect") != "ok"
            or attempt.get("read") != "eof"
            or int(attempt.get("bytes") or 0) != 0
        ):
            raise MissingData(
                f"板端健康复核记录与预期不符：{BOARD_HEALTH_DIR} 中的 SSH 连接"
                "不是「连接建立后未收到数据即关闭」"
            )
    health = BoardHealth(
        directory=root / BOARD_HEALTH_DIR,
        summary=summary,
        attempts=attempts,
        sources=[root / path for path, _size, _digest in BOARD_HEALTH_FILES],
    )
    if (
        health.ssh_banner_received()
        or health.ssh_authenticated()
        or health.retest_possible()
        or health.root_cause_known()
    ):
        raise MissingData(
            "板端健康复核记录显示 SSH 已建立或根因已定位，与报告中的板端连接状态表述不符"
        )
    if not health.network_reachable():
        raise MissingData("板端健康复核记录显示网络不可达，与报告中的板端连接状态表述不符")
    return health


def load_detector_tests(root: Path) -> list:
    """核对主机侧 NPU 运行时与检测库的 CTest 记录，返回入库来源路径。"""
    for path, expected_bytes, expected_sha256 in DETECTOR_TEST_FILES:
        verify_byte_source(root / path, "NPU 检测库 CTest 记录", expected_bytes, expected_sha256)
    text = (root / DETECTOR_TEST_LOG).read_text(encoding="utf-8")
    if "npu_armor_detector" not in text or text.count("Test Passed.") != 3:
        raise MissingData(f"{DETECTOR_TEST_LOG} 不是含装甲板检测用例的 3 / 3 通过记录")
    return [root / path for path, _size, _digest in DETECTOR_TEST_FILES]


def load_vision_tests(root: Path) -> dict:
    """核对集成阶段两份 companion CTest 记录与各自清单，返回 {配置: 通过用例数}。"""
    for path, expected_bytes, expected_sha256 in VISION_TEST_FILES:
        verify_byte_source(root / path, "集成阶段 CTest 记录", expected_bytes, expected_sha256)
    counts = {}
    for label, relative, expected in VISION_TEST_CASES:
        text = (root / relative).read_text(encoding="utf-8")
        if text.count("Test Passed.") != expected or "Test Failed." in text:
            raise MissingData(f"{relative} 不是 {expected} / {expected} 通过的记录")
        counts[label] = expected
    return counts


def load_cross_build(root: Path) -> dict:
    """核对 RV 主程序交叉构建记录，并确认记录与正文引用同一产物。"""
    for path, expected_bytes, expected_sha256 in CROSS_BUILD_FILES:
        verify_byte_source(root / path, "RV 主程序交叉构建记录", expected_bytes, expected_sha256)
    text = (root / CROSS_BUILD_RECORD).read_text(encoding="utf-8")
    for needle in (
        f"{CROSS_BUILD_RUNNER_BYTES} B",
        CROSS_BUILD_RUNNER_SHA256,
        CROSS_BUILD_RUNNER_INTERPRETER,
    ):
        if needle not in text:
            raise MissingData(f"{CROSS_BUILD_RECORD} 未记录 {needle}")
    return {"bytes": CROSS_BUILD_RUNNER_BYTES, "sha256": CROSS_BUILD_RUNNER_SHA256}


def load_sah_manifests(root: Path) -> dict:
    """读取两份 SAH 板端并发清单并做最小 fail-loud 核对，返回 {组名: 清单}。

    核对项：cleanup_verified 为 true；checks 非空且全为 true（含 valid）；
    四个 runs 的 exit_status 均为 0；除地图外全部输入的本地与远端 SHA-256 相同；
    地图 SHA-256 按组等于预期；正文引用的 co-loc.json 与 co-output.bin.json
    磁盘副本 SHA-256 与清单一致。任一不符即报错，不用损坏或错配的副本生成报告。
    """
    manifests = {}
    equal_inputs = {}
    for name, relative in SAH_MANIFESTS.items():
        path = root / relative
        if not path.is_file():
            raise MissingData(f"缺少 SAH 板端并发清单：{path}")
        manifest = read_json(path)
        if manifest.get("cleanup_verified") is not True:
            raise MissingData(f"{path} 的 cleanup_verified 不是 true")
        checks = manifest.get("checks") or {}
        if not checks or not all(value is True for value in checks.values()):
            raise MissingData(f"{path} 的 checks 未全部通过：{checks}")
        if checks.get("valid") is not True:
            raise MissingData(f"{path} 的 checks.valid 不是 true")
        runs = manifest.get("runs") or {}
        if set(runs) != set(SAH_RUN_KEYS):
            raise MissingData(
                f"{path} 的 runs 键为 {sorted(runs)}，与预期四组 {sorted(SAH_RUN_KEYS)} 不一致"
            )
        for run_name in SAH_RUN_KEYS:
            if as_float(runs[run_name].get("exit_status")) != 0:
                raise MissingData(
                    f"{path} 的 {run_name} 退出状态非 0：{runs[run_name].get('exit_status')}"
                )
        inputs = manifest.get("remote_inputs") or {}
        map_entry = inputs.get("terrain.rmtmap") or {}
        map_sha = map_entry.get("local_sha256")
        if (
            not map_sha
            or map_sha != map_entry.get("remote_sha256")
            or map_sha != SAH_MAP_SHA[name]
        ):
            raise MissingData(
                f"{path} 的地图 SHA-256 本地 {map_sha}、远端 "
                f"{map_entry.get('remote_sha256')} 与预期 {SAH_MAP_SHA[name]} 不一致"
            )
        equal_inputs[name] = {}
        for key in SAH_INPUT_EQUAL_KEYS:
            entry = inputs.get(key) or {}
            local_sha = entry.get("local_sha256")
            if not local_sha or local_sha != entry.get("remote_sha256"):
                raise MissingData(f"{path} 的输入 {key} 本地与远端 SHA-256 不一致或缺失")
            equal_inputs[name][key] = local_sha
        for artifact_key in SAH_ARTIFACT_CHECKS:
            entry = (manifest.get("artifacts") or {}).get(artifact_key) or {}
            if entry.get("present") is not True or not entry.get("local_sha256"):
                raise MissingData(f"{path} 缺少产物记录：{artifact_key}")
            local = path.parent / str(entry.get("local") or "")
            if not local.is_file():
                raise MissingData(f"{path} 引用的本地产物不存在：{local}")
            actual = sha256_file(local)
            if actual != entry["local_sha256"] or actual != entry.get("remote_sha256"):
                raise MissingData(
                    f"{local} 的 SHA-256 {actual} 与清单本地 {entry['local_sha256']}、"
                    f"远端 {entry.get('remote_sha256')} 不一致"
                )
        manifests[name] = manifest
    if equal_inputs.get("baseline") != equal_inputs.get("candidate"):
        raise MissingData("SAH 两组的非地图输入 SHA-256 不一致")
    return manifests


def _board_copy_keep(path: Path) -> bool:
    """板端最小入库白名单：汇总、清单、设备信息、各工况原始 JSON 与 OOM 证据。"""
    if path.name in BOARD_COPY_FIXED or path.name in BOARD_COPY_EXTRA:
        return True
    if path.suffix == ".json" and path.stem in BOARD_COPY_PROFILES:
        return path.stat().st_size > 0
    return False


def sync_inputs(root: Path) -> int:
    """把被 git 忽略的原始输入最小复制到入库目录，并打印哈希；不改动原始数据。"""
    target_dir = root / RESULTS_RELATIVE
    target_dir.mkdir(parents=True, exist_ok=True)
    manifest = {}

    paths, origin = localization_paths(root)
    if origin == "tracked":
        print(f"定位结果已在入库位置：{paths[0]}")
        manifest[LOCALIZATION_COPY_NAME] = sha256_file(paths[0])
    else:
        destination = target_dir / LOCALIZATION_COPY_NAME
        shutil.copy2(paths[0], destination)
        manifest[LOCALIZATION_COPY_NAME] = sha256_file(destination)
        print(f"复制定位结果：{paths[0]} -> {destination}")

    # 10/23 板端负载批次：只认带 summary.json 的运行目录，避免被新增的 NPU 目录遮蔽。
    logs_dir = root / "logs" / "research-20261023"
    board_runs = sorted(path for path in logs_dir.iterdir() if _is_board_batch(path)) if logs_dir.is_dir() else []
    if not board_runs:
        raise MissingData(f"{logs_dir} 下没有 nano-* 板端负载批次目录")
    board_run = board_runs[-1]
    board_destination = target_dir / BOARD_COPY_DIR / board_run.name
    board_destination.mkdir(parents=True, exist_ok=True)
    for path in sorted(board_run.iterdir()):
        if not path.is_file() or not _board_copy_keep(path):
            continue
        destination = board_destination / path.name
        shutil.copy2(path, destination)
        manifest[f"{BOARD_COPY_DIR}/{board_run.name}/{path.name}"] = sha256_file(destination)
        print(f"复制板端输入：{path} -> {destination}")

    localization_dir = root / "build" / BOARD_LOCALIZATION_COPY_DIR
    board_localization_runs = []
    if localization_dir.is_dir():
        for localization_run in sorted(
            path for path in localization_dir.iterdir() if path.is_dir()
        ):
            board_localization_runs.append(localization_run)
            destination_run = target_dir / BOARD_LOCALIZATION_COPY_DIR / localization_run.name
            destination_run.mkdir(parents=True, exist_ok=True)
            for name in BOARD_LOCALIZATION_FIXED:
                path = localization_run / name
                if not path.is_file():
                    continue
                destination = destination_run / name
                shutil.copy2(path, destination)
                manifest[
                    f"{BOARD_LOCALIZATION_COPY_DIR.as_posix()}/{localization_run.name}/{name}"
                ] = sha256_file(destination)
                print(f"复制完整图定位：{path} -> {destination}")

    npu_source_dirs = []
    for npu_source, npu_fixed, npu_globs in (
        (root / NPU_BATCH1_DIR, NPU_BATCH1_FIXED, ()),
        (root / NPU_BF16_DIR, NPU_BF16_FIXED, NPU_BF16_GLOBS),
        (root / NPU_INT8_DIR, NPU_INT8_FIXED, NPU_INT8_GLOBS),
    ):
        if not npu_source.is_dir():
            continue
        npu_source_dirs.append(npu_source)
        destination_dir = target_dir / NPU_COPY_DIR / "board" / npu_source.name
        destination_dir.mkdir(parents=True, exist_ok=True)
        candidates = [npu_source / name for name in npu_fixed]
        for pattern in npu_globs:
            candidates.extend(sorted(npu_source.glob(pattern)))
        for path in candidates:
            if not path.is_file():
                continue
            destination = destination_dir / path.name
            shutil.copy2(path, destination)
            manifest[f"{NPU_COPY_DIR.as_posix()}/board/{npu_source.name}/{path.name}"] = (
                sha256_file(destination)
            )
            print(f"复制 NPU 输入：{path} -> {destination}")
    if (root / NPU_HOST_COMPARE).is_file():
        destination = target_dir / NPU_COPY_DIR / "host" / NPU_HOST_COMPARE.name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(root / NPU_HOST_COMPARE, destination)
        manifest[f"{NPU_COPY_DIR.as_posix()}/host/{NPU_HOST_COMPARE.name}"] = sha256_file(
            destination
        )
        print(f"复制 NPU 主机比对：{root / NPU_HOST_COMPARE} -> {destination}")

    # NPU 输入路径优化：采用批次由证据固定，只复制原始 JSON 与 remote/device 小文本。
    optimization_source = root / NPU_OPT_SOURCE_ROOT
    if not optimization_source.is_dir():
        raise MissingData(f"缺少 NPU 输入路径优化批次：{optimization_source}")
    npu_optimization_evidence(root)
    for batch in NPU_OPT_BATCHES:
        source_batch = optimization_source / batch
        if not source_batch.is_dir():
            raise MissingData(f"缺少 NPU 输入路径优化批次目录：{source_batch}")
        destination_dir = target_dir / NPU_OPT_COPY_DIR / "board" / NPU_OPT_STAMP / batch
        destination_dir.mkdir(parents=True, exist_ok=True)
        candidates = [source_batch / name for name in (*NPU_OPT_FIXED, *NPU_OPT_TIMINGS)]
        for pattern in NPU_OPT_FRAME_GLOBS:
            candidates.extend(sorted(source_batch.glob(pattern)))
        for path in candidates:
            if not path.is_file():
                continue
            destination = destination_dir / path.name
            shutil.copy2(path, destination)
            manifest[
                f"{NPU_OPT_COPY_DIR.as_posix()}/board/{NPU_OPT_STAMP}/{batch}/{path.name}"
            ] = sha256_file(destination)
            print(f"复制 NPU 优化输入：{path} -> {destination}")
    host_verification = target_dir / NPU_OPT_HOST_VERIFICATION
    if host_verification.is_file():
        manifest[NPU_OPT_HOST_VERIFICATION.as_posix()] = sha256_file(host_verification)
        print(f"登记 NPU 优化主机核验：{host_verification}")
    conversion_report = root / NPU_OPT_CONVERSION_REPORT
    if conversion_report.is_file():
        destination = target_dir / NPU_OPT_COPY_DIR / NPU_OPT_CONVERSION_REPORT.name
        shutil.copy2(conversion_report, destination)
        manifest[
            f"{NPU_OPT_COPY_DIR.as_posix()}/{NPU_OPT_CONVERSION_REPORT.name}"
        ] = sha256_file(destination)
        print(f"复制 NPU 优化转换报告：{conversion_report} -> {destination}")

    # 板端定位回放 A/B：同一批次的聚合 JSON 与 8 个原始结果。
    ab_source = root / LOCALIZATION_AB_SOURCE_DIR
    if not ab_source.is_dir():
        raise MissingData(f"缺少板端定位 A/B 结果：{ab_source}")
    ab_destination = target_dir / LOCALIZATION_AB_COPY_DIR
    ab_destination.mkdir(parents=True, exist_ok=True)
    ab_candidates = [
        ab_source / LOCALIZATION_AB_BATCH,
        ab_source / LOCALIZATION_AB_PROVENANCE,
    ]
    for pattern in LOCALIZATION_AB_GLOBS:
        ab_candidates.extend(sorted(ab_source.glob(pattern)))
    for path in ab_candidates:
        if not path.is_file():
            continue
        destination = ab_destination / path.name
        shutil.copy2(path, destination)
        manifest[f"{LOCALIZATION_AB_COPY_DIR.as_posix()}/{path.name}"] = sha256_file(
            destination
        )
        print(f"复制板端定位 A/B：{path} -> {destination}")

    # companion 全套测试的 CTest 日志：固定路径逐字节入库。
    companion_log = root / COMPANION_TEST_LOG_SOURCE
    if not companion_log.is_file():
        raise MissingData(f"缺少 companion 测试日志：{companion_log}")
    companion_destination = target_dir / COMPANION_TEST_LOG_COPY_DIR / COMPANION_TEST_LOG_NAME
    companion_destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(companion_log, companion_destination)
    manifest[
        f"{COMPANION_TEST_LOG_COPY_DIR.as_posix()}/{COMPANION_TEST_LOG_NAME}"
    ] = sha256_file(companion_destination)
    print(f"复制 companion 测试日志：{companion_log} -> {companion_destination}")

    # 溯源自检：入库目录里的每个文件都必须在清单中登记，防止来源被覆盖或漏登。
    unregistered = sorted(
        path.relative_to(target_dir).as_posix()
        for path in target_dir.rglob("*")
        if path.is_file()
        and path.name != "manifest.json"
        and path.relative_to(target_dir).as_posix() not in manifest
    )
    if unregistered:
        raise MissingData("入库清单缺少文件：" + "、".join(unregistered))

    manifest_path = target_dir / "manifest.json"
    write_text_lf(
        manifest_path,
        json.dumps(
            {
                "note": "由 scripts/build_research_20261023_report.py sync 复制的最小复现输入，未改动原始数据",
                "sources": {
                    "localization": str(paths[0]),
                    "board_20261023": str(board_run),
                    "board_localization_20261024": [str(path) for path in board_localization_runs],
                    "npu_20261024": [str(path) for path in npu_source_dirs],
                    "npu_host_compare": str(root / NPU_HOST_COMPARE),
                    "npu_optimization_20261024": str(root / NPU_OPT_SOURCE_ROOT),
                    "localization_ab_20261024": str(root / LOCALIZATION_AB_SOURCE_DIR),
                    "companion_tests_20261024": str(root / COMPANION_TEST_LOG_SOURCE),
                },
                "files": manifest,
            },
            ensure_ascii=False,
            indent=2,
        )
        + "\n",
    )
    print(f"写入清单：{manifest_path}")
    return 0


# ---------------------------------------------------------------- 数据集合


@dataclass
class ReportData:
    root: Path
    scenarios: Scenarios
    board: BoardSet
    localization: Localization
    board_localization: BoardLocalization
    localization_ab: LocalizationAb
    localization_realtime: LocalizationRealtimeEvidence
    companion_tests: CompanionTests
    npu: NpuEvidence
    npu_optimization: NpuOptimization
    npu_uint8: dict
    sah: dict
    sah_manifests: dict
    vision_tests: dict
    cross_build: dict
    board_health: BoardHealth
    sources: list = field(default_factory=list)


def collect(root: Path) -> ReportData:
    scenarios = load_scenarios(root / "simulation" / "research" / "scenarios.json")
    board = load_board(root)
    if not board.completed():
        raise MissingData("板端没有完成的测量配置")
    paths, _origin = localization_paths(root)
    localization = normalize_localization(paths)
    board_localization = load_board_localization(root)
    localization_ab = load_localization_ab(root)
    localization_realtime = load_localization_realtime_evidence(root)
    companion_tests = load_companion_tests(root, localization_realtime)
    npu = load_npu(root)
    npu_optimization = load_npu_optimization(root)
    npu_uint8 = load_json_source(root, NPU_UINT8_EVIDENCE, "板端 NPU uint8 原始输入证据")
    sah = load_json_source(root, SAH_EVIDENCE, "离线 SAH 重建 BVH 证据")
    sah_manifests = load_sah_manifests(root)
    board_health = load_board_health(root)
    detector_tests = load_detector_tests(root)
    vision_tests = load_vision_tests(root)
    cross_build = load_cross_build(root)
    sources = [
        scenarios.path,
        *board.sources,
        *board_localization.sources,
        *localization_ab.sources,
        *localization_realtime.sources,
        *companion_tests.sources,
        *npu.sources,
        *npu_optimization.sources,
        *paths,
        root / "docs/research-20261025/results/camera-pnp-20261025/hardware_configuration.json",
        root / "docs/research-20261025/camera-pnp-readiness.md",
        root / NPU_UINT8_EVIDENCE,
        root / SAH_EVIDENCE,
        root / "docs/research-20261024/results/current-board-smoke-20261024/20261024-233428/manifest.json",
        *(root / relative for relative in SAH_MANIFESTS.values()),
        *board_health.sources,
        *detector_tests,
        *(root / path for path, _size, _digest in VISION_TEST_FILES),
        *(root / path for path, _size, _digest in CROSS_BUILD_FILES),
    ]
    for extra in (
        root / "docs" / "research-20261023" / "tof-sources.md",
        root / "docs" / "research-20261023" / "nano-findings.md",
        root / "docs" / "research-20261023" / "localization-findings.md",
    ):
        if extra.is_file():
            sources.append(extra)
    if board.manifest is not None:
        sources.append(board.manifest)
    return ReportData(
        root=root,
        scenarios=scenarios,
        board=board,
        localization=localization,
        board_localization=board_localization,
        localization_ab=localization_ab,
        localization_realtime=localization_realtime,
        companion_tests=companion_tests,
        npu=npu,
        npu_optimization=npu_optimization,
        npu_uint8=npu_uint8,
        sah=sah,
        sah_manifests=sah_manifests,
        vision_tests=vision_tests,
        cross_build=cross_build,
        board_health=board_health,
        sources=sources,
    )


# ---------------------------------------------------------------- 图表


def _mpl():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DengXian"]
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["figure.dpi"] = 200
    plt.rcParams["savefig.bbox"] = "tight"
    return plt


def _scenario_axis(axis, scenarios):
    labels = [SCENARIO_LABELS.get(name, name) for name in scenarios]
    axis.set_xticks(range(len(scenarios)))
    axis.set_xticklabels(labels, rotation=40, ha="right", fontsize=7)
    axis.grid(axis="y", color="#D9D9D9", linewidth=0.6)
    axis.set_axisbelow(True)


def figure_scene(data: ReportData, path: Path):
    plt = _mpl()
    robots = data.scenarios.robots
    figure, axis = plt.subplots(figsize=(7.0, 3.3))
    colors = ["#4C78A8", "#F58518", "#54A24B", "#B279A2", "#E45756"]
    left = right = bottom = top = None
    for index, robot in enumerate(robots):
        center = robot["center_m"]
        size = robot["size_m"]
        left = min(left, center[0] - size[0] / 2) if left is not None else center[0] - size[0] / 2
        right = max(right, center[0] + size[0] / 2) if right is not None else center[0] + size[0] / 2
        bottom = min(bottom, center[1] - size[1] / 2) if bottom is not None else center[1] - size[1] / 2
        top = max(top, center[1] + size[1] / 2) if top is not None else center[1] + size[1] / 2
        color = colors[index % len(colors)]
        axis.add_patch(
            plt.Rectangle(
                (center[0] - size[0] / 2, center[1] - size[1] / 2),
                size[0],
                size[1],
                facecolor=color,
                edgecolor="#333333",
                alpha=0.45,
                linewidth=0.8,
            )
        )
        axis.annotate(
            str(robot.get("role", "")),
            (center[0], center[1]),
            textcoords="offset points",
            xytext=(0, -6),
            ha="center",
            va="top",
            rotation=90,
            fontsize=6,
        )
    route_y = as_float((data.scenarios.research.get("route") or {}).get("y_m"))
    if route_y is not None:
        axis.axhline(route_y, color="#666666", linestyle="--", linewidth=0.8)
        axis.annotate(
            f"编队航路 y={route_y:.1f} m",
            (right if right is not None else 0.0, route_y),
            textcoords="offset points",
            xytext=(-4, 4),
            ha="right",
            fontsize=6,
            color="#666666",
        )
    axis.set_xlabel("地图 X m")
    axis.set_ylabel("地图 Y m")
    axis.grid(color="#D9D9D9", linewidth=0.6)
    axis.set_aspect("equal", adjustable="box")
    if left is not None:
        padding_x = max((right - left) * 0.08, 0.4)
        padding_y = max((top - bottom) * 0.12, 0.4)
        axis.set_xlim(left - padding_x, right + padding_x)
        axis.set_ylim(bottom - padding_y, top + padding_y)
    axis.set_title("未知机器人占位俯视投影", fontsize=10)
    figure.savefig(path)
    plt.close(figure)


def figure_localization_rmse(data: ReportData, path: Path):
    plt = _mpl()
    communications = [name for name in COMM_ORDER if data.localization.select(communication=name)]
    modes = [name for name in MODE_ORDER if data.localization.select(mode=name)]
    figure, axes = plt.subplots(
        1, max(len(communications), 1), figsize=(7.2, 2.9), sharey=True, squeeze=False
    )
    offsets = {mode: (index - (len(modes) - 1) / 2) * 0.28 for index, mode in enumerate(modes)}
    mode_colors = dict(zip(modes, ["#4C78A8", "#F58518"]))
    for axis, communication in zip(axes[0], communications):
        for mode in modes:
            for position, scenario in enumerate(SCENARIO_ORDER):
                records = data.localization.select(
                    scenario=scenario, mode=mode, communication=communication
                )
                values = [record.rmse_xy_m for record in records if record.rmse_xy_m is not None]
                if not values:
                    continue
                center = position + offsets[mode]
                axis.bar(
                    center,
                    median(values),
                    width=0.26,
                    color=mode_colors[mode],
                    alpha=0.35,
                    edgecolor=mode_colors[mode],
                    linewidth=0.8,
                )
                axis.scatter([center] * len(values), values, s=12, color=mode_colors[mode], zorder=3)
        _scenario_axis(axis, SCENARIO_ORDER)
        axis.set_title(COMM_LABELS.get(communication, communication), fontsize=9)
        axis.set_yscale("log")
    axes[0][0].set_ylabel("水平 RMSE m")
    handles = [
        plt.Line2D(
            [], [], color=mode_colors[mode], marker="o", linestyle="", label=MODE_LABELS.get(mode, mode)
        )
        for mode in modes
    ]
    figure.legend(handles=handles, loc="upper center", ncol=max(len(modes), 1), fontsize=7, frameon=False)
    figure.tight_layout(rect=(0, 0, 1, 0.93))
    figure.savefig(path)
    plt.close(figure)


def figure_localization_valid(data: ReportData, path: Path):
    plt = _mpl()
    communications = [name for name in COMM_ORDER if data.localization.select(communication=name)]
    figure, axes = plt.subplots(1, 2, figsize=(7.2, 2.7))
    width = 0.8 / max(len(communications), 1)
    colors = dict(zip(communications, ["#4C78A8", "#E45756", "#54A24B"]))
    for index, communication in enumerate(communications):
        positions = []
        valid = []
        false_valid = []
        for position, scenario in enumerate(SCENARIO_ORDER):
            records = data.localization.select(scenario=scenario, communication=communication)
            valid.append(mean([record.xy_valid_fraction for record in records]) or 0)
            false_valid.append(mean([record.false_valid_fraction for record in records]) or 0)
            positions.append(position + (index - (len(communications) - 1) / 2) * width)
        axes[0].bar(
            positions,
            valid,
            width=width,
            color=colors[communication],
            label=COMM_LABELS.get(communication, communication),
        )
        axes[1].bar(positions, false_valid, width=width, color=colors[communication])
    for axis, title in zip(axes, ["水平有效率", "大误差仍标为有效比例"]):
        _scenario_axis(axis, SCENARIO_ORDER)
        axis.set_title(title, fontsize=9)
        axis.set_ylabel("比例")
        axis.yaxis.set_major_formatter(lambda value, _position: f"{100 * value:.0f}%")
    handles = [
        plt.Line2D([], [], color=colors[name], linewidth=6, label=COMM_LABELS.get(name, name))
        for name in communications
    ]
    figure.legend(
        handles=handles,
        loc="upper center",
        ncol=max(len(communications), 1),
        fontsize=7,
        frameon=False,
    )
    figure.tight_layout(rect=(0, 0, 1, 0.93))
    figure.savefig(path)
    plt.close(figure)


def figure_communication_delta(data: ReportData, path: Path):
    plt = _mpl()
    modes = [name for name in MODE_ORDER if data.localization.select(mode=name)]
    comparisons = ["off", "intermittent"]
    figure, axes = plt.subplots(1, max(len(modes), 1), figsize=(7.2, 2.8), sharey=True, squeeze=False)
    colors = dict(zip(comparisons, ["#E45756", "#F58518"]))
    for axis, mode in zip(axes[0], modes):
        for index, communication in enumerate(comparisons):
            for position, scenario in enumerate(SCENARIO_ORDER):
                base = {
                    record.seed: record.rmse_xy_m
                    for record in data.localization.select(
                        scenario=scenario, mode=mode, communication="full"
                    )
                }
                deltas = []
                for record in data.localization.select(
                    scenario=scenario, mode=mode, communication=communication
                ):
                    reference = base.get(record.seed)
                    if reference is not None and record.rmse_xy_m is not None:
                        deltas.append(record.rmse_xy_m - reference)
                if not deltas:
                    continue
                center = position + (index - (len(comparisons) - 1) / 2) * 0.28
                axis.scatter([center] * len(deltas), deltas, s=14, color=colors[communication], zorder=3)
                axis.hlines(
                    median(deltas), center - 0.12, center + 0.12, color=colors[communication], linewidth=2
                )
        _scenario_axis(axis, SCENARIO_ORDER)
        axis.axhline(0, color="#666666", linewidth=0.8)
        axis.set_title(MODE_LABELS.get(mode, mode), fontsize=9)
        axis.set_yscale("symlog", linthresh=0.05)
    axes[0][0].set_ylabel("相对完整共享的 RMSE 变化 m")
    handles = [
        plt.Line2D(
            [], [], color=colors[name], marker="o", linestyle="", label=f"相对{COMM_LABELS[name]}"
        )
        for name in comparisons
    ]
    figure.legend(handles=handles, loc="upper center", ncol=len(comparisons), fontsize=7, frameon=False)
    figure.tight_layout(rect=(0, 0, 1, 0.92))
    figure.savefig(path)
    plt.close(figure)


def figure_board_rates(data: ReportData, path: Path):
    plt = _mpl()
    profiles = data.board.completed()
    names = [profile.name for profile in profiles]
    figure, axes = plt.subplots(1, 2, figsize=(7.2, 2.7))
    positions = list(range(len(profiles)))
    vision = [profile.achieved_hz("vision_detect_pnp") or 0 for profile in profiles]
    navigation = [profile.achieved_hz("navigation") or 0 for profile in profiles]
    requested = [as_float(profile.data.get("camera_hz")) or 0 for profile in profiles]
    axes[0].bar(
        [position - 0.18 for position in positions], vision, width=0.34, color="#4C78A8", label="实测视觉 Hz"
    )
    axes[0].bar(
        [position + 0.18 for position in positions],
        navigation,
        width=0.34,
        color="#54A24B",
        label="实测导航 Hz",
    )
    axes[0].scatter(positions, requested, marker="_", s=200, color="#333333", label="请求视觉 Hz")
    axes[0].set_ylabel("频率 Hz")
    top = max([*vision, *navigation, *requested, 1.0]) * 1.45
    axes[0].set_ylim(0, top)
    axes[0].legend(fontsize=6, frameon=False, loc="upper center")
    axes[0].set_title("实际调用频率", fontsize=9)
    axes[1].bar(positions, [100 * (profile.skipped_fraction or 0) for profile in profiles], color="#E45756")
    axes[1].set_ylabel("跳过槽位比例 %")
    axes[1].set_title("100 Hz 槽位跳过比例", fontsize=9)
    for axis in axes:
        axis.set_xticks(positions)
        axis.set_xticklabels(names, rotation=20, ha="right", fontsize=8)
        axis.grid(axis="y", color="#D9D9D9", linewidth=0.6)
        axis.set_axisbelow(True)
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)


def figure_board_stages(data: ReportData, path: Path):
    plt = _mpl()
    profile = data.board.reference()
    entries = [
        (stage, entry)
        for stage, entry in profile.stages.items()
        if as_float(entry.get("samples")) and stage in STAGE_LABELS
    ]
    entries.sort(key=lambda item: as_float(item[1].get("p99_ms")) or 0)
    labels = [STAGE_LABELS[stage] for stage, _ in entries]
    means = [as_float(entry.get("mean_ms")) or 0 for _, entry in entries]
    p99 = [as_float(entry.get("p99_ms")) or 0 for _, entry in entries]
    maxima = [as_float(entry.get("max_ms")) or 0 for _, entry in entries]
    figure, axis = plt.subplots(figsize=(7.2, 3.0))
    positions = list(range(len(entries)))
    axis.barh([position + 0.24 for position in positions], means, height=0.24, color="#4C78A8", label="平均")
    axis.barh(positions, p99, height=0.24, color="#F58518", label="P99")
    axis.barh([position - 0.24 for position in positions], maxima, height=0.24, color="#E45756", label="最长")
    axis.set_yticks(positions)
    axis.set_yticklabels(labels, fontsize=8)
    axis.set_xscale("log")
    axis.set_xlabel("单次调用耗时 ms（对数轴）")
    axis.grid(axis="x", color="#D9D9D9", linewidth=0.6)
    axis.set_axisbelow(True)
    axis.legend(fontsize=7, frameon=False)
    axis.set_title(f"阶段耗时 {profile.name}", fontsize=9)
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)


def figure_board_resources(data: ReportData, path: Path):
    plt = _mpl()
    profile = data.board.reference()
    times = profile.time_series()
    figure, axes = plt.subplots(1, 2, figsize=(7.2, 2.6))
    process_cpu = profile.cpu_series()
    if process_cpu:
        axes[0].plot(
            [when for when, _value in process_cpu],
            [value for _when, value in process_cpu],
            color="#4C78A8",
            label="进程 CPU %（100% 为一个核）",
        )
    system_cpu = profile.system_cpu_series() or []
    if system_cpu:
        axes[0].plot(
            [when for when, _value in system_cpu],
            [value for _when, value in system_cpu],
            color="#B279A2",
            label="整机 CPU %（独立监控通道）",
        )
    axes[0].set_xlabel("运行时间 s")
    axes[0].set_ylabel("CPU 占用 %")
    axes[0].legend(fontsize=7, frameon=False)
    axes[0].set_title("CPU", fontsize=9)
    temperature_axis = axes[1]
    temperature_axis.plot(times, profile.temperature_series(), color="#E45756", label="最高采样温度 °C")
    temperature_axis.set_xlabel("运行时间 s")
    temperature_axis.set_ylabel("温度 °C")
    memory_axis = temperature_axis.twinx()
    memory_axis.plot(
        times,
        [value / 1024 if value is not None else None for value in profile.memory_series()],
        color="#54A24B",
        label="系统可用内存 MiB",
    )
    memory_axis.set_ylabel("可用内存 MiB")
    lines = temperature_axis.get_lines() + memory_axis.get_lines()
    temperature_axis.legend(lines, [line.get_label() for line in lines], fontsize=7, frameon=False)
    temperature_axis.set_title("温度与内存", fontsize=9)
    for axis in axes:
        axis.grid(color="#D9D9D9", linewidth=0.6)
        axis.set_axisbelow(True)
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)


FIGURE_SPECS = [
    ("fig-scene-occluders.png", figure_scene, "图 1 未知机器人占位俯视投影"),
    ("fig-loc-rmse.png", figure_localization_rmse, "图 2 各场景水平 RMSE"),
    ("fig-loc-valid.png", figure_localization_valid, "图 3 水平有效率与大误差仍标为有效的比例"),
    ("fig-comm-delta.png", figure_communication_delta, "图 4 通信受限相对完整共享的 RMSE 变化"),
    ("fig-board-rates.png", figure_board_rates, "图 5 板端实际调用频率与跳过槽位比例"),
    ("fig-board-stages.png", figure_board_stages, "图 6 板端阶段耗时"),
    ("fig-board-resources.png", figure_board_resources, "图 7 板端 CPU、温度与可用内存"),
]


def build_figures(data: ReportData, figure_dir: Path) -> list:
    figure_dir.mkdir(parents=True, exist_ok=True)
    written = []
    for filename, builder, _caption in FIGURE_SPECS:
        path = figure_dir / filename
        builder(data, path)
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError(f"图表未生成：{path}")
        written.append(path)
    return written


# ---------------------------------------------------------------- 文档模型


def h1(text):
    return ("h1", text)


def h2(text):
    return ("h2", text)


def paragraph(text):
    return ("p", text)


def table(caption, headers, rows, aligns):
    if len(aligns) != len(headers):
        raise ValueError(f"{caption} 的列对齐数量与表头不一致")
    for row in rows:
        if len(row) != len(headers):
            raise ValueError(f"{caption} 的行列数与表头不一致：{row}")
    return ("table", caption, headers, rows, aligns)


def figure(caption, path):
    return ("figure", caption, path)


def code(text):
    return ("code", text)


def _table_rows(data: ReportData):
    """各场景、模式、通信条件的误差与有效率汇总行。"""
    rows = []
    for scenario in SCENARIO_ORDER:
        for mode in MODE_ORDER:
            for communication in COMM_ORDER:
                records = data.localization.select(
                    scenario=scenario, mode=mode, communication=communication
                )
                if not records:
                    continue
                rmse = [record.rmse_xy_m for record in records if record.rmse_xy_m is not None]
                seeds = sorted({record.seed for record in records if record.seed is not None})
                valid_mean = mean([record.xy_valid_fraction for record in records])
                false_mean = mean([record.false_valid_fraction for record in records])
                rows.append(
                    [
                        SCENARIO_LABELS[scenario],
                        MODE_LABELS[mode],
                        COMM_LABELS[communication],
                        str(len(seeds)) if seeds else str(len(records)),
                        fmt(median(rmse)),
                        f"{fmt(min(rmse) if rmse else None)} ~ {fmt(max(rmse) if rmse else None)}",
                        fmt(median([record.p95_xy_m for record in records])),
                        fmt(median([record.longest_invalid_s for record in records])),
                        fmt(100 * valid_mean if valid_mean is not None else None, 1),
                        fmt(100 * false_mean if false_mean is not None else None, 1),
                    ]
                )
    return rows


def _board_rows(data: ReportData):
    rows = []
    for profile in data.board.completed():
        rows.append(
            [
                profile.name,
                fmt(profile.elapsed_s, 1),
                fmt(profile.achieved_hz("vision_detect_pnp"), 2),
                fmt(profile.achieved_hz("navigation"), 2),
                fmt(profile.process_cpu_percent, 1),
                fmt(profile.device_cpu_percent(), 1),
                fmt(100 * profile.skipped_fraction if profile.skipped_fraction is not None else None, 1),
                fmt(as_float(profile.data.get("deadline_misses")), 0),
                fmt(as_float(profile.data.get("tick_work", {}).get("p99_ms")), 2),
                fmt(as_float(profile.data.get("tick_work", {}).get("max_ms")), 2),
                fmt(profile.max_temperature(), 1),
            ]
        )
    return rows


def _incomplete_rows(data: ReportData):
    rows = []
    for profile in data.board.incomplete():
        entry = profile.entry or {}
        rows.append(
            [
                profile.name,
                fmt(as_float(entry.get("wall_seconds")), 1),
                str(entry.get("exit_status")),
                profile.short_failure_reason(),
            ]
        )
    return rows


def _stage_rows(profile):
    rows = []
    elapsed = profile.elapsed_s
    for stage, entry in profile.stages.items():
        if stage not in STAGE_LABELS:
            continue
        samples = as_float(entry.get("samples"))
        if not samples:
            continue
        hz = as_float(entry.get("achieved_hz"))
        if hz is None and elapsed:
            hz = samples / elapsed
        p99 = as_float(entry.get("p99_ms")) or 0
        rows.append(
            (
                p99,
                [
                    STAGE_LABELS[stage],
                    fmt(samples, 0),
                    fmt(hz, 2),
                    fmt(as_float(entry.get("mean_ms"))),
                    fmt(as_float(entry.get("p95_ms"))),
                    fmt(as_float(entry.get("p99_ms"))),
                    fmt(as_float(entry.get("max_ms"))),
                    fmt(as_float(entry.get("accepted")), 0),
                    fmt(as_float(entry.get("rejected")), 0),
                ],
            )
        )
    rows.sort(key=lambda item: item[0], reverse=True)
    return [row for _key, row in rows]


def _background_rows(profile):
    """参考配置的后台周期工作线程：调用次数、频率与最长耗时，与主循环阶段分开。"""
    background = profile.data.get("periodic_background")
    if not isinstance(background, dict) or not background:
        return []
    return [
        [
            profile.name,
            fmt(as_float(background.get("submitted")), 0),
            fmt(as_float(background.get("completed")), 0),
            fmt(as_float(background.get("failed")), 0),
            fmt(as_float(background.get("max_ms")), 1),
            fmt(as_float(background.get("last_ms")), 1),
            fmt(as_float(background.get("nice")), 0),
        ]
    ]


def _board_localization_rows(data: ReportData):
    """完整图板端定位：非定频吞吐与定频回放两列对照。"""
    throughput = data.board_localization.throughput_run()
    paced = data.board_localization.paced_run()
    if throughput is None or paced is None:
        return []
    paced_misses = paced.loop("deadline_misses")
    paced_samples = as_float(paced.result.get("samples"))
    return [
        ["地图加载 s", fmt(throughput.map_value("load_s"), 2), fmt(paced.map_value("load_s"), 2)],
        [
            "加载后 RSS KiB",
            fmt(throughput.memory("rss_after_map_load_kib"), 0),
            fmt(paced.memory("rss_after_map_load_kib"), 0),
        ],
        [
            "峰值 RSS KiB",
            fmt(throughput.memory("peak_rss_kib"), 0),
            fmt(paced.memory("peak_rss_kib"), 0),
        ],
        [
            "tick 吞吐 /s",
            fmt(throughput.loop("ticks_per_second"), 2),
            fmt(paced.loop("ticks_per_second"), 2),
        ],
        [
            "估计器累计 s",
            fmt(throughput.loop("estimator_s"), 2),
            fmt(paced.loop("estimator_s"), 2),
        ],
        [
            "估计器容量 tick/s",
            fmt(throughput.loop("estimator_ticks_per_second"), 1),
            fmt(paced.loop("estimator_ticks_per_second"), 1),
        ],
        [
            "传感器合成累计 s",
            fmt(throughput.loop("sensor_generation_s"), 2),
            fmt(paced.loop("sensor_generation_s"), 2),
        ],
        [
            "10 ms 截止期错过",
            "未定频，不统计",
            f"{fmt(paced_misses, 0)} / {fmt(paced_samples, 0)}",
        ],
        [
            "水平 RMSE m",
            fmt(as_float(throughput.result.get("xy_rmse_m")), 4),
            fmt(as_float(paced.result.get("xy_rmse_m")), 4),
        ],
        [
            "最大水平误差 m",
            fmt(as_float(throughput.result.get("max_xy_error_m"))),
            fmt(as_float(paced.result.get("max_xy_error_m"))),
        ],
        [
            "水平有效率",
            fmt(as_float(throughput.result.get("xy_valid_fraction")), 3),
            fmt(as_float(paced.result.get("xy_valid_fraction")), 3),
        ],
        [
            "ToF 帧 / 接受",
            f"{fmt(throughput.tof('frames'), 0)} / {fmt(throughput.tof('fused_accepted'), 0)}",
            f"{fmt(paced.tof('frames'), 0)} / {fmt(paced.tof('fused_accepted'), 0)}",
        ],
    ]


def _board_localization_memory_rows(data: ReportData):
    """完整图加载内存与 10/23 全图 OOM 对照，逐项标注口径。"""
    before = data.board.by_name("rmuc2027_15")
    cold = ((before.entry or {}).get("cold_start") if before else None) or {}
    device = (before.monitor if before else None) or {}
    after = data.board_localization.paced_run()
    after_peak = fmt(after.memory("peak_rss_kib"), 0) if after is not None else "—"
    return [
        [
            "内核 OOM 匿名 RSS KiB",
            fmt(as_float(cold.get("kernel_peak_anon_rss_kib")), 0),
            "—",
            "内核 Out of memory 行（与下列各项不同指标）",
        ],
        [
            "内核 total-vm KiB",
            fmt(as_float(cold.get("kernel_total_vm_kib")), 0),
            "—",
            "内核 Out of memory 行",
        ],
        [
            "进程 HWM KiB（读取方式见右）",
            fmt(as_float(cold.get("external_hwm_kib_max")), 0),
            after_peak,
            "旧：板端外部逐秒采样（被 OOM 截断）；新：进程读取 /proc/self/status",
        ],
        [
            "外部 /proc 采样进程 VMPeak KiB",
            fmt(as_float(device.get("proc_vmpeak_kib_max")), 0),
            "—",
            "板端外部逐秒采样",
        ],
        [
            "主机侧加载峰值 RSS MiB",
            f"{BOARD_LOCALIZATION_HOST_PEAK_RSS_MIB['before']:.1f}",
            f"{BOARD_LOCALIZATION_HOST_PEAK_RSS_MIB['after']:.1f}",
            "主机采样，与板端指标不同口径",
        ],
    ]


def _board_localization_input_rows(data: ReportData):
    """完整图定位的输入文件与哈希，取自运行 manifest。"""
    run = data.board_localization.paced_run()
    if run is None:
        return []
    rows = []
    for name, label in (
        ("binary", "板端二进制 board_localization_replay"),
        ("map", "紧凑地形 terrain_rmuc2027.rmtmap"),
        ("trajectory", "真值轨迹 truth_evaluation_only.jsonl"),
    ):
        entry = run.input_entry(name)
        if not entry:
            continue
        rows.append(
            [
                label,
                fmt(as_float(entry.get("bytes")), 0),
                str(entry.get("sha256") or "—")[:16],
            ]
        )
    return rows


def _npu_timing_rows(data: ReportData):
    """NPU 视觉推理的板端阶段耗时与吞吐：首轮 BF16、200 帧 BF16、200 帧 INT8。"""
    evidence = data.npu
    rows = []
    for label, report in (
        (f"BF16 首轮 {evidence.batch1_stamp}（100 帧）", evidence.batch1),
        (f"BF16 最终 {evidence.bf16_stamp}（200 帧）", evidence.bf16),
        (f"纯INT8 {evidence.int8_stamp}（200 帧，失败）", evidence.int8),
        (f"混合输出头 {evidence.bf16_stamp}（200 帧，未采纳）", evidence.mixed),
    ):
        if not report:
            continue
        rows.append(
            [
                label,
                fmt(NpuEvidence.stage(report, "preprocess"), 2),
                fmt(NpuEvidence.stage(report, "forward"), 2),
                fmt(NpuEvidence.stage(report, "decode"), 2),
                fmt(NpuEvidence.end_to_end_hz(report), 2),
                fmt(NpuEvidence.process_cpu(report), 2),
                fmt(NpuEvidence.machine_cpu(report), 2),
                fmt(NpuEvidence.peak_rss(report), 0),
                fmt(as_float(report.get("detection_count")), 0),
            ]
        )
    return rows


def _npu_validation_rows(data: ReportData):
    """6 个独立验证帧的检测存在性与置信度。"""
    evidence = data.npu
    rows = []
    for label, name, note in (
        (f"BF16（{evidence.bf16_stamp}）", "bf16", None),
        (f"纯INT8（{evidence.int8_stamp}）", "int8", "无检测"),
        (f"混合输出头（{evidence.bf16_stamp}）", "mixed", "恒为 0.5"),
    ):
        frames = evidence.frames(name)
        if not frames:
            continue
        counts = [frame.get("detection_count") for frame in frames]
        if note is None:
            span = evidence.score_range(name)
            note = f"{fmt(span[0], 4)}–{fmt(span[1], 4)}" if span else "—"
        rows.append(
            [
                label,
                str(len(frames)),
                f"{evidence.detected_frames(name)} / {len(frames)}",
                "、".join(str(count) for count in counts),
                note,
            ]
        )
    return rows


def _npu_thermal_text(data: ReportData) -> str:
    """采样温度点与 ION 高水位（均为采样值，不是峰值）。"""
    parts = []
    for label, report in (("BF16", data.npu.bf16), ("纯INT8", data.npu.int8)):
        sampled = (report.get("sampled_points_not_peaks") or {}).get("thermal_millideg_c") or []
        if len(sampled) == 2:
            parts.append(f"{label} {sampled[0] / 1000:.1f} → {sampled[1] / 1000:.1f} °C")
    if not parts:
        return ""
    ion = (data.npu.bf16.get("sampled_points_not_peaks") or {}).get(
        "ion_carveout_alloc_bytes_wm"
    ) or []
    ion_text = f"，ION carveout 高水位 {int(ion[-1])} 字节" if ion else ""
    return "温度采样点（" + "；".join(parts) + f"）{ion_text}，均不是峰值。"


def _npu_input_rows(data: ReportData):
    """NPU 推理的模型与计时帧，取自板端 manifest。"""
    evidence = data.npu
    manifest = evidence.batch2_manifest or evidence.batch1_manifest or {}
    rows = []
    models = manifest.get("models") or manifest.get("artifacts") or {}
    for name, entry in sorted(models.items()):
        if not isinstance(entry, dict):
            continue
        path_text = str(entry.get("path") or "")
        local = Path(path_text) if path_text else None
        digest = sha256_file(local)[:16] if local is not None and local.is_file() else "—"
        label = Path(path_text).name if path_text else name
        rows.append([f"{name}：{label}", fmt(as_float(entry.get("bytes")), 0), digest])
    runner_sha = evidence.measured_runner_sha()
    if runner_sha:
        rows.append(["板端 runner：npu_forward_runner（实测远端值）", "—", runner_sha[:16]])
    frame = manifest.get("timing_frame") or {}
    if frame:
        path_text = str(frame.get("path") or "")
        local = Path(path_text) if path_text else None
        digest = sha256_file(local)[:16] if local is not None and local.is_file() else "—"
        rows.append(
            [
                "计时帧：" + Path(path_text).name,
                fmt(as_float(frame.get("bytes")), 0),
                digest,
            ]
        )
    return rows


def _localization_ab_rows(data: ReportData, paced: bool):
    """板端定位 A/B：baseline 与 new 在两种量测来源下的实测指标。"""
    pairs = [data.localization_ab.pair(mode, paced) for mode in LOCALIZATION_AB_MODES]
    specs = (
        ("循环墙钟 s", lambda pair, binary: pair.loop(binary, "wall_s"), 4),
        ("实测 tick /s", lambda pair, binary: pair.loop(binary, "ticks_per_second"), 4),
        ("估计器累计 s", lambda pair, binary: pair.loop(binary, "estimator_s"), 4),
        ("单 tick 计算超预算", lambda pair, binary: pair.timing(binary, "over_budget_ticks"), 0),
        ("水平 RMSE m", lambda pair, binary: pair.accuracy(binary, "xy_rmse_m"), 8),
        ("评分样本", lambda pair, binary: pair.accuracy(binary, "samples"), 0),
    )
    if paced:
        specs = specs[:4] + (
            ("排程截止期错过", lambda pair, binary: pair.loop(binary, "deadline_misses"), 0),
            ("末次排程迟到 ms", lambda pair, binary: pair.timing(binary, "final_schedule_lag_ms"), 2),
            ("排程迟到 P95 ms", lambda pair, binary: pair.timing_stat(binary, "schedule_lag_ms", "p95"), 2),
            ("排程迟到 P99 ms", lambda pair, binary: pair.timing_stat(binary, "schedule_lag_ms", "p99"), 2),
        ) + specs[4:]
    rows = []
    for label, getter, digits in specs:
        row = [label]
        for pair in pairs:
            row.append(fmt(getter(pair, "baseline"), digits))
            row.append(fmt(getter(pair, "new"), digits))
        rows.append(row)
    return rows


def _localization_ab_input_rows(data: ReportData):
    """A/B 批次的板端二进制与输入，取自聚合 JSON 的 inputs。"""
    rows = []
    for name, entry in (data.localization_ab.batch.get("inputs") or {}).items():
        if not isinstance(entry, dict):
            continue
        rows.append(
            [
                f"{name}：{Path(str(entry.get('path') or '')).name}",
                fmt(as_float(entry.get("bytes")), 0),
                str(entry.get("sha256") or "—")[:16],
            ]
        )
    return rows


def _npu_optimization_rows(data: ReportData):
    """NPU 输入路径优化：采用批次与同 runner 控制的阶段耗时与资源。"""
    optimization = data.npu_optimization
    adopted = optimization.adopted()
    specs = [
        (f"基线 {adopted.name}", adopted.report("bf16")),
        (f"候选 {adopted.name}", adopted.report("bf16in")),
    ]
    control = optimization.batch("f32-direct")
    if control is not None:
        specs.append((f"同 runner 控制 {control.name}", control.report("bf16")))
    rows = []
    for label, report in specs:
        rows.append(
            [
                label,
                fmt(NpuEvidence.stage(report, "preprocess"), 2),
                fmt(NpuEvidence.stage(report, "forward"), 2),
                fmt(NpuEvidence.stage(report, "decode"), 2),
                fmt(NpuEvidence.end_to_end_hz(report), 4),
                fmt(NpuEvidence.process_cpu(report), 4),
                fmt(NpuEvidence.machine_cpu(report), 4),
                fmt(NpuEvidence.peak_rss(report), 0),
                fmt(as_float(report.get("detection_count")), 0),
            ]
        )
    return rows


def _npu_optimization_frame_rows(data: ReportData):
    """逐帧核验：基线输出张量与候选输出张量是否逐位一致。"""
    verification = data.npu_optimization.evidence.get("board_frame_verification") or {}
    rows = []
    for frame in verification.get("frames") or []:
        differing = as_float(frame.get("bit_different_elements")) or 0.0
        rows.append(
            [
                str(frame.get("frame") or ""),
                fmt(as_float(frame.get("baseline_detection_count")), 0),
                fmt(as_float(frame.get("candidate_detection_count")), 0),
                "是" if frame.get("detections_equal") else "否",
                fmt(differing, 0),
                str(frame.get("baseline_sha256") or "—")[:16],
            ]
        )
    return rows


def _npu_optimization_input_rows(data: ReportData):
    """候选与基线模型、runner、计时帧的字节与哈希，取自优化证据。"""
    optimization = data.npu_optimization
    artifacts = optimization.evidence.get("artifacts") or {}
    models = artifacts.get("models") or {}
    rows = []
    for label, entry in (
        ("基线模型", models.get("bf16")),
        ("候选模型", models.get("bf16in")),
        ("板端 runner", artifacts.get("runner")),
        ("计时帧", artifacts.get("timing_frame")),
    ):
        if not isinstance(entry, dict):
            continue
        rows.append(
            [
                f"{label}：{Path(str(entry.get('path') or '')).name}",
                fmt(as_float(entry.get("bytes")), 0),
                str(entry.get("sha256") or "—")[:16],
            ]
        )
    onnx = (optimization.conversion_report or {}).get("onnx") or {}
    if onnx:
        path_text = str(onnx.get("path") or "")
        expected = str(onnx.get("sha256") or "")
        local = Path(path_text) if path_text else None
        size = "—"
        if local is not None and local.is_file() and (not expected or sha256_file(local) == expected):
            size = fmt(as_float(local.stat().st_size), 0)
        rows.append(
            [
                "上游 ONNX：" + Path(path_text).name,
                size,
                expected[:16] or "—",
            ]
        )
    return rows


def _profile_rows(data: ReportData):
    rows = []
    for name, profile in data.scenarios.profiles.items():
        if not isinstance(profile, dict):
            continue
        rows.append(
            [name, *[fmt(as_float(profile.get(key)), digits) for key, _label, digits in PROFILE_FIELDS]]
        )
    return rows


def _robot_rows(data: ReportData):
    rows = []
    for robot in data.scenarios.robots:
        center = robot.get("center_m", [None, None, None])
        size = robot.get("size_m", [None, None, None])
        velocity = robot.get("velocity_mps") or [0, 0, 0]
        rows.append(
            [
                str(robot.get("id", "—")),
                str(robot.get("role", "—")),
                ", ".join(fmt(value, 2) for value in center),
                " × ".join(fmt(value, 2) for value in size),
                ", ".join(fmt(value, 2) for value in velocity),
            ]
        )
    return rows


def _bottleneck_rows(data: ReportData, limit=8):
    """按阶段取全部完成配置中最差的一次调用，避免同一阶段占满整表。"""
    worst = {}
    for profile in data.board.completed():
        for stage, entry in profile.stages.items():
            if stage not in STAGE_LABELS:
                continue
            samples = as_float(entry.get("samples"))
            if not samples:
                continue
            hz = as_float(entry.get("achieved_hz"))
            if hz is None and profile.elapsed_s:
                hz = samples / profile.elapsed_s
            maximum = as_float(entry.get("max_ms")) or 0
            if stage not in worst or maximum > worst[stage][0]:
                worst[stage] = (
                    maximum,
                    [
                        STAGE_LABELS[stage],
                        profile.name,
                        fmt(samples, 0),
                        fmt(hz, 2),
                        fmt(as_float(entry.get("mean_ms"))),
                        fmt(as_float(entry.get("p95_ms"))),
                        fmt(as_float(entry.get("p99_ms"))),
                        fmt(as_float(entry.get("max_ms"))),
                    ],
                )
    ordered = sorted(worst.values(), key=lambda item: item[0], reverse=True)
    return [row for _key, row in ordered[:limit]]


def _empty_stage_rows(data: ReportData, reference):
    """参考配置中没有调用、但在其他配置中有调用的阶段。"""
    empty = [
        stage
        for stage, entry in reference.stages.items()
        if stage in STAGE_LABELS and not as_float(entry.get("samples"))
    ]
    rows = []
    for stage in empty:
        covering = [
            profile.name
            for profile in data.board.completed()
            if as_float((profile.stages.get(stage) or {}).get("samples"))
        ]
        rows.append([STAGE_LABELS[stage], "、".join(covering) if covering else "无"])
    return rows


def _fingerprint_rows(data: ReportData, limit=24):
    rows = []
    seen = set()
    for record in data.localization.records:
        if record.input_fingerprint is None:
            continue
        key = (record.scenario, record.mode, record.seed)
        if key in seen:
            continue
        seen.add(key)
        rows.append(
            [
                SCENARIO_LABELS.get(record.scenario, record.scenario),
                MODE_LABELS.get(record.mode, record.mode),
                str(record.seed) if record.seed is not None else "—",
                record.input_fingerprint,
            ]
        )
    rows.sort(key=lambda row: (row[0], row[1], row[2]))
    return rows[:limit]


def _source_rows(data: ReportData):
    rows = []
    seen = set()
    for path in data.sources:
        key = str(path.resolve())
        if key in seen:
            continue
        seen.add(key)
        try:
            relative = path.relative_to(data.root).as_posix()
        except ValueError:
            relative = path.as_posix()
        rows.append([relative, str(path.stat().st_size), sha256_file(path)[:16]])
    return rows


def verify_pairing(data: ReportData):
    """用 runs 与 paired_by_seed 相互核对同种子配对差值。"""
    lookup = {}
    for record in data.localization.select(window="*"):
        lookup[(record.window, record.scenario, record.mode, record.seed, record.communication)] = record
    checked = 0
    worst = 0.0
    for row in data.localization.paired:
        scenario = canonical(row.get("scenario"), SCENARIO_ALIASES)
        mode = canonical(row.get("fusion") or row.get("mode"), MODE_ALIASES)
        seed_value = row.get("seed")
        seed = int(seed_value) if isinstance(seed_value, (int, float)) else None
        if scenario is None or mode is None or seed is None:
            continue
        window = (
            row.get("window")
            if isinstance(row.get("window"), str)
            else data.localization.primary_window()
        )
        for key, left_key, right_key in (
            ("delta_rmse_on_minus_off_m", "xy_rmse_on_m", "xy_rmse_off_m"),
            ("delta_rmse_intermittent_minus_off_m", "xy_rmse_intermittent_m", "xy_rmse_off_m"),
        ):
            left = as_float(row.get(left_key))
            right = as_float(row.get(right_key))
            delta = as_float(row.get(key))
            if left is not None and right is not None and delta is not None:
                worst = max(worst, abs((left - right) - delta))
                checked += 1
        for communication, key in (
            ("full", "xy_rmse_on_m"),
            ("off", "xy_rmse_off_m"),
            ("intermittent", "xy_rmse_intermittent_m"),
        ):
            record = lookup.get((window, scenario, mode, seed, communication))
            value = as_float(row.get(key))
            if record is not None and record.rmse_xy_m is not None and value is not None:
                worst = max(worst, abs(record.rmse_xy_m - value))
                checked += 1
    return checked, worst


def occlusion_stats(data: ReportData):
    """按场景汇总传感器侧的射线结果，取自 sensor_model 数组。"""
    window = data.localization.primary_window()
    grouped = {}
    for row in data.localization.sensor_model:
        row_window = row.get("window") if isinstance(row.get("window"), str) else "transit"
        if row_window != window:
            continue
        scenario = canonical(row.get("scenario"), SCENARIO_ALIASES)
        if scenario is None:
            continue
        grouped.setdefault(scenario, []).append(row)
    stats = {}
    for scenario, rows in grouped.items():
        stats[scenario] = {
            "rays": mean([as_float(row.get("rays")) for row in rows]),
            "valid_returns": mean([as_float(row.get("valid_returns")) for row in rows]),
            "no_return": mean([as_float(row.get("no_return")) for row in rows]),
            "out_of_range": mean([as_float(row.get("out_of_range")) for row in rows]),
            "dropped": mean([as_float(row.get("dropped")) for row in rows]),
            "occluded_rays": mean([as_float(row.get("robot_occluded_rays")) for row in rows]),
            "occluded_fraction": mean([as_float(row.get("robot_occluded_fraction")) for row in rows]),
            "robot_count": mean([as_float(row.get("robot_count")) for row in rows]),
            "tof_frames": mean([as_float(row.get("tof_frames")) for row in rows]),
        }
    return stats


def _occlusion_rows(data: ReportData):
    stats = occlusion_stats(data)
    rows = []
    for scenario in SCENARIO_ORDER:
        values = stats.get(scenario)
        if not values:
            continue
        rows.append(
            [
                SCENARIO_LABELS[scenario],
                fmt(values["rays"], 0),
                fmt(values["valid_returns"], 0),
                fmt(values["no_return"], 0),
                fmt(values["out_of_range"], 0),
                fmt(values["dropped"], 0),
                fmt(values["occluded_rays"], 0),
                fmt(
                    100 * values["occluded_fraction"]
                    if values["occluded_fraction"] is not None
                    else None,
                    2,
                ),
            ]
        )
    return rows


def _divergence_rows(data: ReportData, threshold=1.0):
    rows = []
    for record in divergence_records(data, threshold):
        rows.append(
            [
                SCENARIO_LABELS.get(record.scenario, record.scenario),
                MODE_LABELS.get(record.mode, record.mode),
                COMM_LABELS.get(record.communication, record.communication),
                str(record.seed) if record.seed is not None else "—",
                fmt(record.rmse_xy_m),
                fmt(record.max_xy_m),
                fmt(100 * record.xy_valid_fraction if record.xy_valid_fraction is not None else None, 1),
                fmt(
                    100 * record.false_valid_fraction
                    if record.false_valid_fraction is not None
                    else None,
                    1,
                ),
            ]
        )
    return rows


def _sensor_parameter_rows(data: ReportData):
    """融合模式与传感器参数，优先取自 C 的 rates_hz 与 sensor_noise。"""
    rates = data.localization.meta.get("rates_hz") or {}
    noise = data.localization.meta.get("sensor_noise") or {}
    tof_hz = as_float(rates.get("tof"))
    sensors = as_float(rates.get("tof_sensors"))
    imu_hz = as_float(rates.get("imu"))
    height_hz = as_float(rates.get("height_assist"))
    flow_hz = as_float(rates.get("optical_flow"))
    uwb_hz = as_float(rates.get("uwb"))
    rows = [
        [
            "三路 8×8 ToF",
            f"{fmt(tof_hz, 0)} Hz × {fmt(sensors, 0)} 路",
            "逐像素白噪声、距离尺度噪声、固定偏置与尺度偏差、逐帧公共误差、丢弃",
        ],
        [
            "IMU 预测",
            f"{fmt(imu_hz, 0)} Hz",
            f"加速度偏置 {fmt(as_float(noise.get('imu_accel_bias_mps2')))} m/s²、"
            f"白噪声 {fmt(as_float(noise.get('imu_accel_white_mps2')))} m/s²；"
            f"偏航偏置 {fmt(as_float(noise.get('imu_yaw_bias_rad')))} rad、"
            f"白噪声 {fmt(as_float(noise.get('imu_yaw_white_rad')))} rad",
        ],
        [
            "高度辅助",
            f"{fmt(height_hz, 0)} Hz",
            f"白噪声 {fmt(as_float(noise.get('height_white_m')))} m，使用带噪真值高度",
        ],
        [
            "光流",
            f"{fmt(flow_hz, 0)} Hz",
            f"尺度 {fmt(as_float(noise.get('flow_scale')))}、"
            f"白噪声 {fmt(as_float(noise.get('flow_white_mps')))} m/s",
        ],
        [
            "UWB",
            f"{fmt(uwb_hz, 0)} Hz",
            f"距离 σ {fmt(as_float(noise.get('uwb_range_sigma_m')))} m、"
            f"方位 σ {fmt(as_float(noise.get('uwb_bearing_sigma_rad')))} rad",
        ],
    ]
    return rows


def _initialization_rows(data: ReportData):
    init = data.localization.meta.get("initialization") or {}
    offset = init.get("offset_m") or []
    rows = [
        ["初始水平偏移 m", ", ".join(fmt(value) for value in offset) if offset else "—"],
        ["初始偏航偏移 rad", fmt(as_float(init.get("yaw_offset_rad")))],
        ["初始协方差对角", fmt(as_float(init.get("covariance_diagonal")))],
        ["逐帧真值重置", "否" if init.get("per_frame_truth_reset") is False else "是"],
        ["通信延迟 ms", fmt(as_float(init.get("communication_delay_ms")), 0)],
    ]
    return rows


class Numbering:
    """按出现顺序编号图表，避免增删内容后编号错位。"""

    def __init__(self):
        self.tables = 0
        self.figures = 0
        self.figure_numbers = {}

    def table(self, caption):
        self.tables += 1
        return f"表 {self.tables} {caption}"

    def figure(self, caption):
        self.figures += 1
        self.figure_numbers[caption] = self.figures
        return f"图 {self.figures} {caption}"

    def figure_number(self, caption):
        return self.figure_numbers.get(caption, "—")


def _figure_source_rows(numbering: Numbering):
    specs = [
        ("未知机器人占位俯视投影", "simulation/research/scenarios.json", "占位体 center_m 与 size_m 投影到地图平面"),
        ("各场景水平 RMSE（对数纵轴）", "results/localization-study.json", "每种子一个点，横条为组内 RMSE 中位数"),
        ("水平有效率与大误差仍标为有效的比例", "results/localization-study.json", "xy_valid 与 false_valid 样本比例均值"),
        ("通信受限相对完整共享的 RMSE 变化（纵轴对称对数）", "results/localization-study.json", "同种子配对差值：受限减完整共享"),
        ("板端实际调用频率与跳过槽位比例", "results/board/*/", "samples 除以 elapsed_s，跳过比例取 skipped 与 completed"),
        ("板端阶段耗时", "results/board/*/", "参考配置阶段 mean、p99 与 max，对数横轴"),
        ("板端 CPU、温度与可用内存", "results/board/*/", "逐秒资源采样与监控通道整机 CPU"),
    ]
    rows = [
        [numbering.figure_number(caption), source, formula]
        for caption, source, formula in specs
    ]
    rows.sort(key=lambda row: row[0] if isinstance(row[0], int) else 0)
    return [[f"图 {row[0]}", row[1], row[2]] for row in rows]


def dig(node, *keys):
    """按嵌套键取值，遇到非字典返回 None。"""
    for key in keys:
        if not isinstance(node, dict):
            return None
        node = node.get(key)
    return node


def _sha16(entry):
    """取记录里的 SHA-256 前 16 位；缺失返回占位符。"""
    digest = entry.get("sha256") if isinstance(entry, dict) else None
    return str(digest)[:16] if digest else "—"


NPU_UINT8_ORDER_LABELS = {
    "bf16_then_uint8": "bf16 → uint8",
    "uint8_then_bf16": "uint8 → bf16",
}


def _npu_uint8_run(data: ReportData, order: str, model: str) -> dict:
    for run in dig(data.npu_uint8, "solo_200_10", "runs") or []:
        if run.get("order") == order and run.get("model") == model:
            return run
    return {}


def _npu_uint8_solo_rows(data: ReportData, columns):
    """solo 表按列组拆分，避免单表列宽超过纸宽。"""
    rows = []
    for run in dig(data.npu_uint8, "solo_200_10", "runs") or []:
        rows.append(
            [
                NPU_UINT8_ORDER_LABELS.get(run.get("order"), str(run.get("order"))),
                str(run.get("model")),
                *[columns[key](run) for key in columns],
            ]
        )
    return rows


NPU_UINT8_STAGE_COLUMNS = {
    "预处理 ms": lambda run: fmt(run.get("preprocess_ms_mean"), 4),
    "推理 ms": lambda run: fmt(run.get("forward_ms_mean"), 4),
    "解码 ms": lambda run: fmt(run.get("decode_ms_mean"), 4),
    "输出拷贝 ms": lambda run: fmt(run.get("output_copy_ms_mean"), 4),
}
NPU_UINT8_TIMING_COLUMNS = {
    "端到端 ms": lambda run: fmt(run.get("end_to_end_ms_mean"), 4),
    "Hz": lambda run: fmt(run.get("hz"), 4),
    "进程 CPU %": lambda run: fmt(run.get("process_cpu_percent_of_wall"), 4),
    "峰值 RSS KiB": lambda run: fmt(run.get("peak_rss_kb"), 0),
}


def _npu_uint8_coexist_rows(data: ReportData):
    rows = []
    for run in dig(data.npu_uint8, "coexistence", "runs") or []:
        rows.append(
            [
                str(run.get("model")),
                fmt(dig(run, "npu", "hz"), 4),
                fmt(dig(run, "npu", "process_cpu_percent_of_wall"), 4),
                fmt(dig(run, "machine_cpu", "busy_percent_sampling_window"), 4),
                fmt(dig(run, "localization", "ticks_per_second"), 4),
                fmt(dig(run, "localization", "estimator_ms_p99"), 4),
                "是" if dig(run, "window_ns", "strictly_inside") else "否",
            ]
        )
    return rows


def _npu_uint8_input_rows(data: ReportData):
    entries = [
        ("uint8 模型", dig(data.npu_uint8, "models", "uint8_candidate")),
        ("BF16 对照模型", dig(data.npu_uint8, "models", "bf16_baseline")),
        ("NPU runner", dig(data.npu_uint8, "runner")),
        ("timing frame", dig(data.npu_uint8, "inputs", "timing_frame")),
        ("定位二进制", dig(data.npu_uint8, "inputs", "localization_binary")),
        ("地图", dig(data.npu_uint8, "inputs", "map")),
    ]
    return [
        [label, fmt(entry.get("bytes"), 0), _sha16(entry)]
        for label, entry in entries
        if isinstance(entry, dict)
    ]


def _sah_map_rows(data: ReportData):
    base = data.sah.get("input_map") or {}
    cand = data.sah.get("candidate_map") or {}
    return [
        ["文件字节", fmt(base.get("bytes"), 0), fmt(cand.get("bytes"), 0)],
        ["SHA-256 前 16 位", _sha16(base), _sha16(cand)],
        ["三角形", fmt(base.get("triangles"), 0), fmt(cand.get("triangles"), 0)],
        ["节点", fmt(base.get("nodes"), 0), fmt(cand.get("nodes"), 0)],
        ["叶子", fmt(base.get("leaves"), 0), fmt(cand.get("leaves"), 0)],
        [
            "叶上限 / flags / version",
            f"{fmt(base.get('leaf_limit'), 0)} / {fmt(base.get('flags'), 0)} / {fmt(base.get('version'), 0)}",
            f"{fmt(cand.get('leaf_limit'), 0)} / {fmt(cand.get('flags'), 0)} / {fmt(cand.get('version'), 0)}",
        ],
    ]


def _sah_host_rows(data: ReportData):
    compare = data.sah.get("host_compare") or {}
    timing = data.sah.get("host_timing") or {}
    base = dig(data.sah, "probe_counts", "baseline") or {}
    cand = dig(data.sah, "probe_counts", "candidate") or {}
    mismatch = sum(
        as_float(compare.get(key)) or 0
        for key in (
            "found_mismatch",
            "depth_bit_mismatch",
            "point_bit_mismatch",
            "normal_bit_mismatch",
        )
    )
    return [
        [
            "语料射线 / 命中数",
            f"{fmt(compare.get('rays'), 0)} / {fmt(compare.get('baseline_found'), 0)}",
            f"{fmt(compare.get('expected_rays'), 0)} / {fmt(compare.get('candidate_found'), 0)}",
        ],
        ["found/depth/point/normal 位差", fmt(mismatch, 0), fmt(mismatch, 0)],
        [
            "主机中位耗时 ms",
            fmt(timing.get("baseline_median_ms"), 4),
            fmt(timing.get("candidate_median_ms"), 4),
        ],
        [
            "命中校验和",
            fmt_exact(timing.get("baseline_checksum")),
            fmt_exact(timing.get("candidate_checksum")),
        ],
        [
            "box_calls 每射线均值",
            fmt(base.get("box_calls_mean"), 3),
            fmt(cand.get("box_calls_mean"), 3),
        ],
        [
            "tri_tests 每射线均值",
            fmt(base.get("tri_tests_mean"), 3),
            fmt(cand.get("tri_tests_mean"), 3),
        ],
        ["pops_total", fmt(base.get("pops_total"), 0), fmt(cand.get("pops_total"), 0)],
    ]


def _sah_board_rows(data: ReportData):
    coexist = data.sah.get("board_coexistence") or {}
    base = coexist.get("baseline") or {}
    cand = coexist.get("candidate") or {}
    acc = coexist.get("accuracy") or {}
    npu_cpu_base = dig(
        data.sah_manifests, "baseline", "runs", "concurrent_npu", "view", "process_cpu", "percent_of_wall"
    )
    npu_cpu_cand = dig(
        data.sah_manifests, "candidate", "runs", "concurrent_npu", "view", "process_cpu", "percent_of_wall"
    )
    return [
        [
            "定位主循环平均吞吐 Hz",
            fmt(base.get("ticks_per_second"), 4),
            fmt(cand.get("ticks_per_second"), 4),
        ],
        [
            "定位主循环 elapsed s",
            fmt(base.get("elapsed_s"), 4),
            fmt(cand.get("elapsed_s"), 4),
        ],
        [
            "定位进程 CPU %",
            fmt_ratio(base.get("loc_process_cpu_fraction"), 4),
            fmt_ratio(cand.get("loc_process_cpu_fraction"), 4),
        ],
        ["估计耗时 s", fmt(base.get("estimator_s"), 4), fmt(cand.get("estimator_s"), 4)],
        [
            "tick 计算 P99 ms",
            fmt(base.get("tick_compute_p99_ms"), 4),
            fmt(cand.get("tick_compute_p99_ms"), 4),
        ],
        [
            "tick 计算最大 ms",
            fmt(base.get("tick_compute_max_ms"), 4),
            fmt(cand.get("tick_compute_max_ms"), 4),
        ],
        [
            "计算超预算 tick",
            fmt(base.get("over_budget_ticks"), 0),
            fmt(cand.get("over_budget_ticks"), 0),
        ],
        [
            "调度迟到",
            fmt(base.get("deadline_misses"), 0),
            fmt(cand.get("deadline_misses"), 0),
        ],
        [
            "定位稳态 RSS KiB",
            fmt(base.get("steady_rss_kib"), 0),
            fmt(cand.get("steady_rss_kib"), 0),
        ],
        [
            "整机 CPU %（/proc/stat 采样）",
            fmt(base.get("machine_cpu_percent"), 4),
            fmt(cand.get("machine_cpu_percent"), 4),
        ],
        ["NPU 端到端 FPS", fmt(base.get("npu_e2e_fps"), 4), fmt(cand.get("npu_e2e_fps"), 4)],
        ["NPU 进程 CPU %", fmt(npu_cpu_base, 4), fmt(npu_cpu_cand, 4)],
        [
            "NPU 仅 forward 容量 Hz",
            fmt(base.get("npu_forward_hz_mean"), 4),
            fmt(cand.get("npu_forward_hz_mean"), 4),
        ],
        ["水平 RMSE m", fmt_exact(acc.get("xy_rmse_m")), fmt_exact(acc.get("xy_rmse_m"))],
        [
            "最大水平误差 m",
            fmt_exact(acc.get("max_xy_error_m")),
            fmt_exact(acc.get("max_xy_error_m")),
        ],
    ]


def _sah_input_rows(data: ReportData):
    inputs = data.sah_manifests["candidate"]["inputs"]
    entries = [
        ("baseline 地图", data.sah.get("input_map")),
        ("SAH 地图", data.sah.get("candidate_map")),
        ("定位二进制", inputs["board_localization_replay"]),
        ("NPU runner", inputs["npu_forward_runner"]),
        ("uint8 模型", inputs["model.cvimodel"]),
        ("timing frame", inputs["timing_frame.bin"]),
        ("主机 trace", data.sah.get("host_trace")),
        ("板端 trace", data.sah.get("board_trace")),
    ]
    rows = [
        [label, fmt(entry.get("bytes"), 0), _sha16(entry)]
        for label, entry in entries
        if isinstance(entry, dict)
    ]
    for name, relative in SAH_MANIFESTS.items():
        path = data.root / relative
        if path.is_file():
            rows.append([f"{name} 并发清单", fmt(path.stat().st_size, 0), sha256_file(path)[:16]])
    return rows


def build_blocks(data: ReportData, figure_dir: Path) -> list:
    reference = data.board.reference()
    seeds = data.localization.seeds()
    numbering = Numbering()
    blocks = []
    blocks.append(h1("无人机定位与板端算力预研报告"))
    blocks.append(
        paragraph(
            "对象为 RMUC2027 地图条件下的多机定位与 LicheeRV Nano 板端算力。"
            "数据来自仿真敏感性实验、当前实机板端测量、同输入配对通信对照，"
            "以及 2026-10-24 的完整地图板端定位回放与 NPU 视觉推理实测，"
            "场景与定位数字由原始 JSON 重新计算，板端数字取自板端测量 JSON。"
        )
    )

    blocks.append(h1("1 摘要与结论"))
    for text in _summary_text(data, reference, seeds):
        blocks.append(paragraph(text))
    blocks.append(paragraph(_conclusion_text(data, reference, seeds)))

    blocks.append(h1("2 研究范围与方案边界"))
    blocks.append(h2("2.1 定位链的组成"))
    blocks.append(
        paragraph(
            "本研究的定位结果由三路 8×8 ToF 测距与惯性、高度信息共同给出，不是纯 ToF 解算。"
            "ToF 每路 15 Hz 提供视场内的距离观测；IMU 以 100 Hz 提供姿态与加速度预测；"
            "高度辅助以 50 Hz 提供垂直方向约束；光流组在同一实验内以 50 Hz 提供机体速度约束。"
            "凡涉及精度、有效率与误判比例的结果，均随模式标注，不把光流与高度辅助的贡献并入 ToF。"
        )
    )
    blocks.append(h2("2.2 回放与闭环的差别"))
    blocks.append(
        paragraph(
            "当前开发板未连接相机与 ToF（硬件配置记录：2026-10-25）；"
            "板端性能测量使用固定图像和仿真量测回放。"
            "2026-10-25 的只读复核显示板端网络可达，但 SSH 端口在连接建立后未发送 banner 即关闭，"
            "未完成认证，当前无法登录并复测，原因未知"
            "（原始记录见第 14.2 节清单）。"
            "实验输入是历史仿真运行记录的轨迹与按模型生成的测量，估计器在固定时间步上回放。"
            "回放不等同真实传感器采集与飞控闭环：相机曝光与取帧、ToF 硬件时序、传感器总线、"
            "MAVLink 传输、飞控执行与碰撞物理都不在数据链路内。"
            "因此本报告给出的是算法层在给定输入条件下的误差、有效率与负载，不是飞行试验的落点或命中结论。"
        )
    )
    blocks.append(h2("2.3 传感器与占位的假设性质"))
    blocks.append(
        paragraph(
            "测距误差按随机部分与设备固定偏差分开建模：逐像素白噪声、随距离增长的尺度噪声、"
            "逐设备固定偏置与尺度偏差、逐帧公共误差以及丢弃概率。"
            "尺度噪声按 σ(d)=a+b·d 随距离线性放大，系数 b 的单位为 m/m、本身无量纲；"
            "逐设备固定偏置与尺度偏差在整次运行内保持恒定，"
            "逐帧公共误差对同一帧的全部像素同时生效，用于表示整帧整体漂移。"
            "这些取值是研究假设，用于给出误差随条件变化的敏感性，不是厂家保证值，也不替代实机标定。"
            "未知机器人占位是带碰撞与可视体的工程包络长方体，只用于遮挡 ToF 视线，"
            "尺寸不取自官方 CAD，位置按量程重叠的压力条件放置，不构成合法站位声明。"
        )
    )
    blocks.append(h2("2.4 地图同源与认证边界"))
    blocks.append(
        paragraph(
            "传感器观测与估计器先验使用同一静态地图网格，理想场景因此是自洽条件下的对照。"
            "理想地图与未知障碍物的对比属于敏感性分析，用于判断遮挡与噪声对误差和有效率的相对影响，"
            "不构成实物定位认证。结论的重复单位是独立随机种子，不使用同一条件下的更多帧提高置信度。"
        )
    )
    limitations = data.localization.meta.get("limitations") or []
    excluded = data.localization.meta.get("scenario_groups_excluded") or []
    blocks.append(h2("2.5 实验条件限制"))
    blocks.append(
        paragraph(
            "以下限制随全部精度结果同时成立："
            + "；".join(str(item) for item in limitations)
            + "。"
            + (
                "共享 schema 中未纳入实验的占位分组：" + "、".join(str(name) for name in excluded) + "。"
                if excluded
                else ""
            )
        )
    )

    blocks.append(h1("3 研究设计"))
    blocks.append(h2("3.1 场景与噪声配置"))
    blocks.append(
        paragraph(
            "场景按理想静态、仅测距噪声、仅未知占位、噪声与占位叠加、恶劣测距、局部 ToF 暂停分组，"
            "每组噪声参数在全部种子间固定，随机性只来自种子。"
        )
    )
    blocks.append(
        table(
            numbering.table("测距噪声配置"),
            ["配置", *[label for _key, label, _digits in PROFILE_FIELDS]],
            _profile_rows(data),
            ["l", *["r"] * len(PROFILE_FIELDS)],
        )
    )
    blocks.append(h2("3.2 未知障碍物占位"))
    geometry = data.scenarios.research.get("tof_geometry") or {}
    pressure = data.scenarios.research.get("pressure_robots") or []
    standing_note = data.scenarios.research.get("standing_note")
    geometry_text = ""
    if geometry:
        resolution = geometry.get("resolution") or []
        hfov = as_float(geometry.get("hfov_rad"))
        pitch = as_float(geometry.get("pitch_down_rad"))
        minimum = as_float(geometry.get("min_range_m"))
        maximum = as_float(geometry.get("max_range_m"))
        cruise = as_float(geometry.get("cruise_z_m"))
        geometry_text = (
            "ToF 视场为 "
            + "×".join(str(int(value)) for value in resolution if isinstance(value, (int, float)))
            + f" 分辨率，水平与垂直视场 {fmt(math.degrees(hfov) if hfov else None, 1)}°，"
            f"安装俯角 {fmt(math.degrees(pitch) if pitch else None, 1)}°，"
            f"量程 {fmt(minimum, 2)} 到 {fmt(maximum, 1)} m，"
            f"巡航高度 {fmt(cruise, 1)} m。"
        )
    pressure_text = (
        f"另有 {len(pressure)} 个托盘平台占位体用于制造贴身遮挡压力，属非比赛站位工况。"
        if pressure
        else ""
    )
    blocks.append(
        paragraph(
            "占位体只进入传感器视线与物理遮挡，不进入估计器先验；"
            "表中坐标与尺寸为工程包络，落地高度取自地形高度网格。"
            + geometry_text
            + pressure_text
            + (standing_note or "")
        )
    )
    blocks.append(
        table(
            numbering.table("未知机器人占位"),
            ["编号", "角色", "中心 m", "尺寸 m", "速度 m/s"],
            _robot_rows(data),
            ["l", "l", "r", "r", "r"],
        )
    )
    blocks.append(
        figure(numbering.figure("未知机器人占位俯视投影"), figure_dir / "fig-scene-occluders.png")
    )
    blocks.append(h2("3.3 传感器与融合模式"))
    blocks.append(
        paragraph(
            "两种融合模式共用同一批测量，区别只在光流支路是否启用。"
            "高度辅助使用带噪真值高度，属于仿真条件；两种模式都不是纯 ToF 解算。"
        )
    )
    blocks.append(
        table(
            numbering.table("传感器与频率"),
            ["环节", "频率", "误差模型"],
            _sensor_parameter_rows(data),
            ["l", "c", "l"],
        )
    )
    blocks.append(
        table(
            numbering.table("初始化与辅助条件"),
            ["项目", "取值"],
            _initialization_rows(data),
            ["l", "l"],
        )
    )
    blocks.append(h2("3.4 通信对照的公平性"))
    blocks.append(
        paragraph(
            "通信条件分完整共享、完全关闭与间歇中断三种，同一场景与种子使用同一批测量输入。"
            "共享时队友状态来自各机估计器，真值只用于生成传感器观测与离线评分；"
            "关闭时估计器不调用队友融合。间歇条件按固定丢包比例与定时中断施加，不改变测量本身。"
            "输入指纹用于确认同一场景与种子在各通信条件下使用一致输入。"
        )
    )
    blocks.append(h2("3.5 统计口径与指标定义"))
    blocks.append(
        paragraph(
            "重复单位是独立随机种子，同一条件下的连续帧不构成独立重复。"
            "误差为世界坐标系水平 RMSE，取全部评分样本；有效率分结构定位有效与总有效两类；"
            "大误差仍标为有效指误差超过 0.1 m 且仍被标为有效的样本占全部样本的比例；"
            "失连续时间为最长不有效区间；队友更新接受率为被接受的队友约束占全部队友更新的比例。"
            "板端负载同时给出平均 CPU、P99 与最长卡顿以及导航实际频率。"
        )
    )

    blocks.append(h1("4 板端算力与调度"))
    completed_profiles = data.board.completed()
    profile_names = "、".join(profile.name for profile in completed_profiles)
    cpufreq_available = (reference.monitor or {}).get("cpufreq_available")
    cpufreq_note = (
        "设备没有可用的 cpufreq 节点，CPU 频率不可用；"
        "本次仅记录 cooling_device0 状态恒为 0，运行期间频率是否变化未测。"
        if cpufreq_available is False
        else ""
    )
    blocks.append(
        paragraph(
            f"测量在 {data.board.directory.name} 目录下的运行中进行，本批包含 "
            f"{len(completed_profiles)} 组完成校验的配置：{profile_names}。"
            f"阶段耗时与资源曲线取参考配置 {reference.name}。"
            "进程 CPU 为进程 CPU 时间除以实际墙钟时间，100% 对应占满一个核心；"
            "整机 CPU、1 分钟负载、可用内存与温度由独立监控通道每秒采样，与该进程的进程级读数分开列出。"
            "定频回放表中的整机 CPU 取监控通道对 /proc/stat 计数的逐间隔差分结果；"
            "图 4 的逐秒曲线由同一通道的原始采样重算。"
            "频率为实测调用次数除以运行时长，不用理论帧率替代；"
            "单轮 P99 与最长耗时统计计算调用，不含等待下一周期的睡眠。"
            "完成运行、平均频率达标与 10 ms 截止期违例是三件不同的事，需分别引用："
            "参考配置的全部调度阶段均值达标，同时仍有随时长累积的截止期违例计数。"
            "计时范围不含相机取帧、ToF 硬件时序、MAVLink 传输、执行器与 UWB 射频。"
            + cpufreq_note
            + "本节为 10/23 的 CPU 批次测量，范围不含加速器，不推断加速器使用情况"
            "（板端 NPU 见第 6 节）。"
        )
    )
    blocks.append(
        table(
            numbering.table("定频回放结果"),
            [
                "配置",
                "时长 s",
                "实测视觉 Hz",
                "实测导航 Hz",
                "进程 CPU %",
                "整机 CPU %",
                "跳过槽位 %",
                "截止期错过",
                "单轮 P99 ms",
                "最长单轮 ms",
                "最高温度 °C",
            ],
            _board_rows(data),
            ["l", *["r"] * 10],
        )
    )
    blocks.append(
        figure(
            numbering.figure("板端实际调用频率与跳过槽位比例"),
            figure_dir / "fig-board-rates.png",
        )
    )
    incomplete = data.board.incomplete()
    if incomplete:
        blocks.append(paragraph(_incomplete_text(data, reference)))
        blocks.append(
            table(
                numbering.table("未完成配置"),
                ["配置", "墙钟 s", "退出状态", "判定"],
                _incomplete_rows(data),
                ["l", "r", "r", "l"],
            )
        )
    blocks.append(
        table(
            numbering.table("阶段耗时"),
            ["阶段", "调用数", "实测 Hz", "平均 ms", "P95 ms", "P99 ms", "最长 ms", "接受", "拒绝"],
            _stage_rows(reference),
            ["l", *["r"] * 8],
        )
    )
    blocks.append(
        paragraph(
            "实测 Hz 为阶段样本数除以运行时长，与理论频率不同。"
            "UWB 融合与来源门控的一次调用对三个队友约束各计一次接受或拒绝，"
            "因此接受与拒绝之和可以大于调用数，两者都不是帧数。"
            "周期模型服务是主循环内的轻量调用，不代表后台学习或预测的实际耗时。"
        )
    )
    empty_rows = _empty_stage_rows(data, reference)
    if empty_rows:
        blocks.append(
            paragraph(
                "参考配置中没有调用的阶段在表中省略："
                + "；".join(f"{row[0]}（在 {row[1]} 中有调用）" for row in empty_rows)
                + "。"
            )
        )
    background_rows = _background_rows(reference)
    if background_rows:
        blocks.append(
            paragraph(
                "后台周期工作线程与主循环分开统计，其单次最长耗时远大于主循环阶段，"
                "因此不能与主循环阶段耗时直接比较。"
            )
        )
        blocks.append(
            table(
                numbering.table("后台周期工作线程"),
                ["配置", "提交", "完成", "失败", "最长 ms", "最近 ms", "nice"],
                background_rows,
                ["l", *["r"] * 6],
            )
        )
    blocks.append(figure(numbering.figure("板端阶段耗时"), figure_dir / "fig-board-stages.png"))
    blocks.append(
        figure(numbering.figure("板端 CPU、温度与可用内存"), figure_dir / "fig-board-resources.png")
    )

    throughput_run = data.board_localization.throughput_run()
    paced_run = data.board_localization.paced_run()
    blocks.append(h1("5 板端完整地图定位（2026-10-24）"))
    blocks.append(
        paragraph(
            "本节为 2026-10-24 的独立测量：完整 RMUC2027 地形（728933 个有效面，"
            "紧凑文件 40461668 B，为完整几何而非裁图）在 LicheeRV Nano 上载入并运行定位，"
            "两次运行分别为非定频吞吐与定频回放，使用同一紧凑地形与同一真值轨迹。"
            "本次为单机、无通信、无光流的 ToF+IMU+高度辅助标称剖面，"
            "其误差不作为 216 组多场景实验或实机传感器定位精度的认证。"
        )
    )
    if throughput_run is not None and paced_run is not None:
        blocks.append(
            paragraph(
                f"结论：完整几何功能跑通。定频 10 s 窗水平 RMSE "
                f"{fmt(as_float(paced_run.result.get('xy_rmse_m')), 4)} m、最大水平误差 "
                f"{fmt(as_float(paced_run.result.get('max_xy_error_m')))} m、水平有效率 "
                f"{fmt(as_float(paced_run.result.get('xy_valid_fraction')), 3)}；"
                f"但 100 Hz 实时回放未达标：墙钟 {fmt(paced_run.loop('wall_s'), 2)} s、实测 "
                f"{fmt(paced_run.loop('ticks_per_second'), 2)} tick/s，"
                f"{fmt(paced_run.loop('deadline_misses'), 0)} / "
                f"{fmt(as_float(paced_run.result.get('samples')), 0)} 个 tick 超过 10 ms 截止期。"
                f"`estimator_ticks_per_second`（定频 "
                f"{fmt(paced_run.loop('estimator_ticks_per_second'), 1)}、非定频 "
                f"{fmt(throughput_run.loop('estimator_ticks_per_second'), 1)}）是估计计算容量指标，"
                f"不是实时频率；一个 tick 还要叠加传感器侧合成开销（定频 "
                f"{fmt(paced_run.loop('sensor_generation_s'), 2)} s），"
                "两者合计约 12.5 ms/tick，是实测吞吐的来源。"
            )
        )
        blocks.append(
            table(
                numbering.table("板端完整图定位运行"),
                ["指标", f"非定频 {throughput_run.name}", f"定频 {paced_run.name}"],
                _board_localization_rows(data),
                ["l", "r", "r"],
            )
        )
    blocks.append(
        paragraph(
            "10/23 的同一地图运行被内核 OOM 终止。修正为「主机预构建 BVH、板端单遍加载」："
            "节点改为 32 B 布局，内存布局即文件布局；新增 `TerrainMap::saveCompact` 与 "
            "`TerrainMap::loadCompact`，加载时以常量额外内存校验 magic、版本、计数、文件长度、"
            "顶点与阈值有限性、包围盒、叶子范围与内部子节点索引，并拒绝 `second==INT32_MIN`；"
            "`raycast` 增加空图保护；非小端或非 IEEE-754 目标直接拒绝。"
            "生产侧 `TerrainMap::load` 已可按 RMTMAP1 magic 自动识别 `.rmtmap`，`--terrain` "
            "直接可用。"
        )
    )
    blocks.append(
        table(
            numbering.table("完整图加载内存与 10/23 OOM 对照"),
            ["指标", "10-23 全图加载（OOM）", "10-24 紧凑加载", "口径"],
            _board_localization_memory_rows(data),
            ["l", "r", "r", "l"],
        )
    )
    blocks.append(
        paragraph(
            "上表把内核 OOM 行、进程 HWM 与主机侧测量分开列出：70556 KiB 是 10/23 板端外部逐秒采样"
            "得到的驻留峰值（被 OOM 截断），42092 KiB 是 10/24 由进程自己读取 `/proc/self/status` "
            "的 VmHWM；内核匿名 RSS 与 total-vm 来自 OOM 行，主机 RSS 与板端 VMPeak 属于不同口径的"
            "指标，报告不据此声称一致。10/23 的 OOM 记录保留为修正前对照。"
        )
    )
    input_rows = _board_localization_input_rows(data)
    if input_rows:
        blocks.append(
            table(
                numbering.table("完整图定位输入与哈希"),
                ["输入", "字节", "SHA-256 前 16 位"],
                input_rows,
                ["l", "r", "l"],
            )
        )
    blocks.append(
        paragraph(
            "限制：本次为单机、无通信、无光流的 ToF+IMU+高度辅助，roll/pitch 恒为 0，"
            "高度为合成带噪真值；真值轨迹取自仿真回放记录，不是实机飞行数据；"
            "四机形态与实机传感器精度未在板端实测；紧凑地形由主机写出、板端只读，"
            "跨字节序目标会被拒绝。"
        )
    )

    blocks.append(h1("6 板端 NPU 视觉推理（2026-10-24）"))
    blocks.append(
        paragraph(
            "本节为 2026-10-24 的独立测量。该次测量中装甲 2D 检测模型在板端 TPU 的独立 runner "
            "中运行，主任务 VisionWorker 走 CPU 检测路径；当前软件状态与集成范围见 6.1。"
            f"结论：BF16 模型 200 帧端到端实测 "
            f"{fmt(NpuEvidence.end_to_end_hz(data.npu.bf16), 2)} Hz、进程 CPU "
            f"{fmt(NpuEvidence.process_cpu(data.npu.bf16), 2)}%（不含 PnP、相机与定位），"
            "所测 480×640 配置未达到 15 Hz；预处理耗时由首轮的 "
            f"{fmt(NpuEvidence.stage(data.npu.batch1, 'preprocess'), 2)} ms 降到 "
            f"{fmt(NpuEvidence.stage(data.npu.bf16, 'preprocess'), 2)} ms，"
            f"推理 {fmt(NpuEvidence.stage(data.npu.bf16, 'forward'), 2)} ms 是主要瓶颈。"
        )
    )
    blocks.append(
        paragraph(
            "本节只覆盖 2D 检测链：预处理（letterbox 与输入张量转换）、TPU 推理与解码，"
            "输入为 640×480 离线帧回放。该次测量未运行 PnP：训练用物理点与相机标定同既有模型的"
            "对应关系当时未核验，未接入；因此不给出 PnP 帧率，也不声称自瞄全链已替换。"
            "多任务并发未实测。"
        )
    )
    blocks.append(
        table(
            numbering.table("NPU 视觉推理板端阶段耗时"),
            [
                "配置",
                "预处理 ms",
                "推理 ms",
                "解码 ms",
                "端到端 Hz",
                "进程 CPU %",
                "整机 CPU %",
                "峰值 RSS KiB",
                "检测数",
            ],
            _npu_timing_rows(data),
            ["l", *["r"] * 8],
        )
    )
    blocks.append(
        paragraph(
            f"首轮与最终批的推理耗时一致（{fmt(NpuEvidence.stage(data.npu.batch1, 'forward'), 2)}"
            f" / {fmt(NpuEvidence.stage(data.npu.bf16, 'forward'), 2)} ms），差异集中在预处理："
            "首轮每帧做无用的双线性缩放，首轮 "
            f"{fmt(NpuEvidence.stage(data.npu.batch1, 'preprocess'), 2)} ms 与最终批 "
            f"{fmt(NpuEvidence.stage(data.npu.bf16, 'preprocess'), 2)} ms 是同分辨率下的预处理"
            "改进前后对照，作为优化证据保留。表中各批读数按各自目录列出，不跨批混用；"
            "进程 CPU 与整机 CPU 为各批 200 帧窗口内的读数，峰值 RSS 为进程读取值；整链均值 "
            + "、".join(
                f"{fmt(as_float((report.get('end_to_end') or {}).get('mean_frame_ms')), 2)} ms（{label}）"
                for label, report in (
                    ("BF16", data.npu.bf16),
                    ("纯INT8", data.npu.int8),
                    ("混合输出头", data.npu.mixed),
                )
                if report
            )
            + "。"
            + _npu_thermal_text(data)
        )
    )
    validation_rows = _npu_validation_rows(data)
    if validation_rows:
        blocks.append(
            table(
                numbering.table("NPU 验证帧检测"),
                ["模型", "验证帧数", "有检测帧数", "逐帧检测数", "置信度"],
                validation_rows,
                ["l", "r", "r", "l", "l"],
            )
        )
    blocks.append(
        paragraph(
            "纯INT8 量化失败：推理降到 "
            f"{fmt(NpuEvidence.stage(data.npu.int8, 'forward'), 2)} ms，但 6 个独立验证帧的 "
            "class 与 color 概率全部为 0、全部 0 检测，因此不采纳；该归零与 concat 概率输出 "
            "4.94 的 scale 有关（有张量证据）。INT8 的进程 CPU 升到 "
            f"{fmt(NpuEvidence.process_cpu(data.npu.int8), 2)}%，原因尚未定位。"
            "混合输出头方案在 6 帧上观察到置信度被压缩到恒定 0.5，未采纳；"
            "未逐层 dump 中间 logits，因此不断言是否在激活前饱和，原因待查。"
            "二者都只作为失败证据保留，不能靠 argmax 仍能给出类别就称精度无损。进程 CPU "
            f"{fmt(NpuEvidence.process_cpu(data.npu.bf16), 2)}% 与既有检测链的 60% 量级不能直接"
            "比较：两者帧率、算法与工作内容不同，不构成等精度加速结论。"
        )
    )
    npu_input_rows = _npu_input_rows(data)
    if npu_input_rows:
        blocks.append(
            table(
                numbering.table("NPU 推理输入与哈希"),
                ["输入", "字节", "SHA-256 前 16 位"],
                npu_input_rows,
                ["l", "r", "l"],
            )
        )
    blocks.append(
        paragraph(
            "限制：本次为离线固定帧回放，不是相机实时采集；只验证 2D 检测存在性与阶段耗时，"
            "未做端到端检测精度认证，也未覆盖 PnP、弹道与火控；模型与计时帧位于 "
            "build/npu-handoff/tpumlir/（体积较大，未入库），其字节数与本地 SHA-256 见上表；"
            "runner 的实测哈希取自板端 provenance 的远端校验值，本地副本在测量后被改动，"
            "不用其哈希。三个实测目录各含 provenance.json，逐项记录远端与本地 SHA-256 比对，"
            "全部 match。逐帧分组比对指标与量化失败数据已随原始 JSON 入库。"
        )
    )

    blocks.append(h2("6.1 当前软件状态与集成范围（2026-10-25）"))
    blocks.append(
        paragraph(
            "主机侧接口：NPU 运行时以 RAII 库 RuntimeModel 管理，一次加载常驻单个模型实例；"
            "逐帧装甲板检测接口 NpuArmorDetector 在按真实 SDK ABI 实现的 fake 运行时下运行，"
            "输入为原始 RGB8 图像，模型输入张量支持 U8、BF16 与 FP32 三种类型，三者均直写输入"
            "张量；每帧 921600 个模型输入元素逐元素校验。四角 PnP 入口使用显式几何与畸变处理。"
        )
    )
    blocks.append(
        paragraph(
            "主任务 VisionWorker 提供可选的 cvi_npu 后端，启用后按以下链路运行：常驻模型一次"
            "加载，原始 RGB8 帧直接写入输入张量，解码给出显式四角，用显式相机标定求解 PnP，"
            "再经配置的相机到机体外参 R/t 换算，并按曝光位姿转到世界系，输出世界系位置与协方差。"
            "普通装甲板目标在每个 tick 按当前位姿转到水平航向 FLU 坐标系，地标保留体坐标测量。"
            "颜色按类别显式给出，anchor 类使用唯一门限，取最新帧并校验曝光时效，链路分阶段记录"
            "耗时。不启用该后端时，CPU 检测路径与既有行为一致。"
        )
    )
    blocks.append(
        paragraph(
            "测试覆盖：NPU 配置的完整 companion 测试 27 / 27 通过（记录见 "
            + VISION_TEST_NPU.as_posix()
            + "，2026-10-25 11:39 至 11:41 CST），CPU 配置 23 / 23 通过（记录见 "
            + VISION_TEST_CPU.as_posix()
            + "，2026-10-25 11:00 至 11:02 CST），CPU 配置的套件包含四角 PnP 用例，37 组检测"
            "数值与原有实现一致；独立 research 检测库配置的主机侧 CTest 3 / 3 通过（记录见 "
            + DETECTOR_TEST_LOG.as_posix()
            + "）。三套 CTest 分属不同配置，用例数按配置分别统计，不合并计数。"
        )
    )
    blocks.append(
        paragraph(
            "完整主程序已通过 RISC-V 交叉编译：产物 "
            f"{CROSS_BUILD_RUNNER_BYTES} B，SHA-256 {CROSS_BUILD_RUNNER_SHA256}，为 ELF64 RISC-V "
            "double-float ABI 动态链接可执行文件，解释器 "
            + CROSS_BUILD_RUNNER_INTERPRETER
            + "，构建记录见 "
            + CROSS_BUILD_RECORD.as_posix()
            + "。板端实时运行尚无测量，新版链路不给出性能数字。训练用物理点与真实相机标定的"
            "对应关系仍需实物核验；当前开发板未连接相机与 ToF，板端 SSH 无法登录，主机测试与"
            "交叉编译结果不代表板端实时性能或实机精度。"
        )
    )

    ab = data.localization_ab
    realtime = data.localization_realtime
    optimization = data.npu_optimization
    synth_paced = ab.pair("synth", True)
    file_paced = ab.pair("file", True)
    synth_free = ab.pair("synth", False)
    file_free = ab.pair("file", False)
    map_loads = [
        value
        for mode in LOCALIZATION_AB_MODES
        for paced in (False, True)
        for binary in LOCALIZATION_AB_BINARIES
        for value in [ab.pair(mode, paced).map_load(binary)]
        if value is not None
    ]

    blocks.append(h1("7 板端定位回放的输入可靠性与 A/B（2026-10-24）"))
    blocks.append(
        paragraph(
            "本节为 2026-10-24 的板端回放测量，使用与第 5 节相同的地图与真值轨迹，"
            "范围仍是单机、无通信、无光流的 ToF+IMU+高度辅助标称剖面。"
            "两种量测来源：synth 在板端合成 ToF 射线求交与噪声，file 读取主机预生成的量测文件；"
            "两种二进制：baseline 与含输入可靠性修复的 new。"
            "本节性能数字一律取循环墙钟，不用外层运行墙钟：外层墙钟包含地图加载，"
            f"本批 8 次运行的地图加载在 {fmt(min(map_loads), 2)} 到 {fmt(max(map_loads), 2)} s 之间波动，"
            "不适合作为性能口径。"
        )
    )
    blocks.append(
        paragraph(
            "输入可靠性修复分三部分。第一，回放工具改为只解析并校验选中车辆，"
            "窗口与中心差分覆盖必须落在该车自己的记录范围内，超出即拒绝，"
            "不再把记录之外的部分当成常量段静默截断。第二，随机数抽样顺序改为具名局部变量的显式顺序；"
            "同一份探针源码在 x86-64 与 riscv64-musl 上分别编译后给出相反的实参求值顺序，"
            "这是同一份源码在两个目标上得到不同水平 RMSE 的来源。第三，新增预生成量测回放、"
            "ToF 指纹与输入指纹，以及板端运行脚本的退出码与双向哈希校验。"
        )
    )
    blocks.append(
        paragraph(
            "等价性与基线：把抽样顺序还原为改动前写法、只保留新校验，重跑同一有效窗口后与改动前主机基线"
            "逐位一致（水平 RMSE "
            f"{fmt_exact(realtime.number('trajectory_window_fix', 'old_host_baseline', 'xy_rmse_m'))} m、"
            "最大水平误差 "
            f"{fmt_exact(realtime.number('trajectory_window_fix', 'old_host_baseline', 'max_xy_error_m'))} m、"
            "接受 ToF "
            f"{fmt(realtime.number('trajectory_window_fix', 'old_host_baseline', 'tof_fused_accepted'), 0)} 帧），"
            "说明校验不改变输入与结果。显式顺序后的主机基线水平 RMSE "
            f"{fmt_exact(realtime.number('explicit_draw_order_baseline', 'new_host_baseline', 'xy_rmse_m'))} m、"
            "接受 ToF "
            f"{fmt(realtime.number('explicit_draw_order_baseline', 'new_host_baseline', 'tof_fused_accepted'), 0)} 帧，"
            "与板端历史记录的 RMSE 相对差 "
            f"{fmt_sci(realtime.number('explicit_draw_order_baseline', 'host_vs_board_rmse_relative_diff'))}；"
            "输出 schema 升为 2 并记录抽样顺序，改动前的记录保留为另一种抽取序列，不与本节基线混用。"
        )
    )
    blocks.append(
        table(
            numbering.table("板端定位 A/B（定频）"),
            ["指标", "synth 基线", "synth 新", "file 基线", "file 新"],
            _localization_ab_rows(data, paced=True),
            ["l", "r", "r", "r", "r"],
        )
    )
    blocks.append(
        paragraph(
            "同模式内 baseline 与 new 的输入指纹与 ToF 指纹完全相同（synth "
            f"{synth_paced.measurement('baseline', 'input_fingerprint_fnv1a64')} / "
            f"{synth_paced.measurement('baseline', 'tof_fingerprint_fnv1a64')}，file "
            f"{file_paced.measurement('baseline', 'input_fingerprint_fnv1a64')} / "
            f"{file_paced.measurement('baseline', 'tof_fingerprint_fnv1a64')}），水平 RMSE 也逐位相同（synth "
            f"{fmt_exact(synth_paced.accuracy('baseline', 'xy_rmse_m'))} m、file "
            f"{fmt_exact(file_paced.accuracy('baseline', 'xy_rmse_m'))} m）。"
            "synth 与 file 的输入指纹不同，差异来自主机侧合成与库函数的末位差别，"
            "因此两种模式只作各自的前后配对，不做跨模式比较。"
        )
    )
    blocks.append(
        paragraph(
            "定频结果：synth 模式循环墙钟 "
            f"{fmt(synth_paced.loop('baseline', 'wall_s'), 4)} → "
            f"{fmt(synth_paced.loop('new', 'wall_s'), 4)} s，实测 "
            f"{fmt(synth_paced.loop('baseline', 'ticks_per_second'), 4)} → "
            f"{fmt(synth_paced.loop('new', 'ticks_per_second'), 4)} tick/s，"
            f"两版都仍有 {fmt(synth_paced.loop('new', 'deadline_misses'), 0)} / "
            f"{fmt(synth_paced.accuracy('new', 'samples'), 0)} 个 tick 错过 10 ms 排程截止期；"
            "file 模式循环墙钟 "
            f"{fmt(file_paced.loop('baseline', 'wall_s'), 4)} → "
            f"{fmt(file_paced.loop('new', 'wall_s'), 4)} s，实测 "
            f"{fmt(file_paced.loop('baseline', 'ticks_per_second'), 4)} → "
            f"{fmt(file_paced.loop('new', 'ticks_per_second'), 4)} tick/s，排程错过 "
            f"{fmt(file_paced.loop('baseline', 'deadline_misses'), 0)} → "
            f"{fmt(file_paced.loop('new', 'deadline_misses'), 0)}，末次排程迟到 "
            f"{fmt(file_paced.timing('baseline', 'final_schedule_lag_ms'), 2)} → "
            f"{fmt(file_paced.timing('new', 'final_schedule_lag_ms'), 2)} ms。"
            "两种模式的估计器累计耗时都从约 9.2 s 降到约 8.5 s。"
            "该配置未满足 100 Hz 实时约束：合成量测模式的 "
            f"{fmt(synth_paced.accuracy('new', 'samples'), 0)} 个 tick 全部错过截止期，"
            "文件量测模式实测 "
            f"{fmt(file_paced.loop('new', 'ticks_per_second'), 2)} tick/s 且仍有 "
            f"{fmt(file_paced.loop('new', 'deadline_misses'), 0)} / "
            f"{fmt(file_paced.accuracy('new', 'samples'), 0)} 个 tick 错过截止期。"
        )
    )
    blocks.append(
        table(
            numbering.table("板端定位 A/B（非定频）"),
            ["指标", "synth 基线", "synth 新", "file 基线", "file 新"],
            _localization_ab_rows(data, paced=False),
            ["l", "r", "r", "r", "r"],
        )
    )
    blocks.append(
        paragraph(
            "非定频运行的吞吐是计算上限而不是截止期结论：synth "
            f"{fmt(synth_free.loop('baseline', 'ticks_per_second'), 4)} → "
            f"{fmt(synth_free.loop('new', 'ticks_per_second'), 4)} tick/s，file "
            f"{fmt(file_free.loop('baseline', 'ticks_per_second'), 4)} → "
            f"{fmt(file_free.loop('new', 'ticks_per_second'), 4)} tick/s；"
            "单 tick 计算超预算的计数在两种模式下都不为零，说明削减的是累计成本而不是把每个 tick 压进预算。"
        )
    )
    blocks.append(
        table(
            numbering.table("板端定位 A/B 输入与哈希"),
            ["输入", "字节", "SHA-256 前 16 位"],
            _localization_ab_input_rows(data),
            ["l", "r", "l"],
        )
    )
    blocks.append(
        paragraph(
            "限制：两种模式都是单机、无通信、无光流的标称剖面，真值轨迹取自仿真回放记录，"
            "不是实机飞行数据；IMU 与高度辅助仍在本地合成，输入指纹只保证同一目标上的前后配对；"
            "file 模式只把传感器侧合成移出计时，估计器自身对地图的匹配射线仍在，"
            "不能用它宣称估计器被加速。"
        )
    )

    blocks.append(h1("8 板端 NPU 输入路径优化（2026-10-24）"))
    adopted = optimization.adopted()
    baseline_report = adopted.report("bf16")
    candidate_report = adopted.report("bf16in")
    control = optimization.batch("f32-direct")
    control_report = control.report("bf16") if control is not None else {}
    frame_verification = optimization.evidence.get("board_frame_verification") or {}
    host_verification = optimization.host_verification or {}
    optimization_delta = (
        (optimization.evidence.get("adopted_batch") or {}).get("delta_candidate_minus_baseline")
        or {}
    )
    detection_counts = "、".join(
        str(count) for count in frame_verification.get("detection_counts") or []
    )
    detections_text = "一致" if frame_verification.get("all_detections_equal") else "不一致"
    blocks.append(
        paragraph(
            "本节在第 6 节的 BF16 检测链上只改输入路径：模型权重、输入分辨率 480×640 与量化精度保持 "
            "BF16 不变，改动是把网络输入张量从 fp32 改为 bf16 并直写，转换按截断 f32 高 16 位实现。"
            "测量仍是离线固定帧回放、单进程常驻、200 次循环与 10 次预热，"
            "不含 PnP、相机链路、并发与定位。"
        )
    )
    blocks.append(
        paragraph(
            f"结论：端到端 {fmt(NpuEvidence.end_to_end_hz(baseline_report), 4)} → "
            f"{fmt(NpuEvidence.end_to_end_hz(candidate_report), 4)} Hz（比值 "
            f"{fmt(as_float(optimization_delta.get('end_to_end_hz_ratio')), 5)}），进程 CPU "
            f"{fmt(NpuEvidence.process_cpu(baseline_report), 4)}% → "
            f"{fmt(NpuEvidence.process_cpu(candidate_report), 4)}%，峰值 RSS "
            f"{fmt(NpuEvidence.peak_rss(baseline_report), 0)} → "
            f"{fmt(NpuEvidence.peak_rss(candidate_report), 0)} KiB；预处理 "
            f"{fmt(NpuEvidence.stage(baseline_report, 'preprocess'), 2)} → "
            f"{fmt(NpuEvidence.stage(candidate_report, 'preprocess'), 2)} ms，推理 "
            f"{fmt(NpuEvidence.stage(baseline_report, 'forward'), 2)} → "
            f"{fmt(NpuEvidence.stage(candidate_report, 'forward'), 2)} ms。"
            "所测 480×640 配置仍未达到 15 Hz。"
        )
    )
    blocks.append(
        table(
            numbering.table("NPU 输入路径优化阶段与资源"),
            [
                "配置",
                "预处理 ms",
                "推理 ms",
                "解码 ms",
                "端到端 Hz",
                "进程 CPU %",
                "整机 CPU %",
                "峰值 RSS KiB",
                "检测数",
            ],
            _npu_optimization_rows(data),
            ["l", *["r"] * 8],
        )
    )
    if control_report:
        blocks.append(
            paragraph(
                "三行配置只差输入张量格式与写入路径：基线为 fp32 输入与暂存写入，"
                "候选为 bf16 输入与直写，同 runner 控制为 fp32 输入与直写。"
                f"控制批 {control.name} 的端到端 "
                f"{fmt(NpuEvidence.end_to_end_hz(control_report), 4)} Hz、进程 CPU "
                f"{fmt(NpuEvidence.process_cpu(control_report), 4)}%、预处理 "
                f"{fmt(NpuEvidence.stage(control_report, 'preprocess'), 2)} ms。"
                "它相对基线的预处理降幅远小于候选，说明主要收益来自 bf16 输入把逐元素转换量减半，"
                "而不是仅省掉一次暂存写入。"
            )
        )
    blocks.append(
        table(
            numbering.table("NPU 输入路径优化逐帧核验"),
            ["验证帧", "基线检测数", "候选检测数", "检测一致", "逐位不同元素", "基线输出 SHA-256 前 16 位"],
            _npu_optimization_frame_rows(data),
            ["l", "r", "r", "l", "r", "l"],
        )
    )
    blocks.append(
        paragraph(
            f"核验：板端 {len(frame_verification.get('frames') or [])} 个验证帧的基线与候选输出张量逐位相同，"
            f"逐位不同元素全为 0，逐帧检测数 {detection_counts}，检测判定{detections_text}。"
            "主机侧另有 "
            f"{fmt(as_float(host_verification.get('bit_exact_checks')), 0)} 次逐位核验"
            "（6 帧加 256 值输入扫描），"
            f"不一致帧 {len(host_verification.get('mismatched_frames') or [])} 个。"
            "位模式一致只说明该输入路径未改变输出，不覆盖标签级精度，"
            "也不构成端到端检测精度认证。"
        )
    )
    blocks.append(
        table(
            numbering.table("NPU 输入路径优化输入与哈希"),
            ["输入", "字节", "SHA-256 前 16 位"],
            _npu_optimization_input_rows(data),
            ["l", "r", "l"],
        )
    )
    blocks.append(
        paragraph(
            "限制：仍是离线固定帧回放，不是相机实时采集；该次测量未接入 PnP，训练用物理点与相机"
            "标定的对应关系当时未核验；第 8 节批次的定位回放与 NPU 检测两路分别实测，未做并发实验；后续并发见第 9 节，也不把两路的单独平均相加"
            "当作整机并发负载；进程 CPU 与既有检测链的读数不可直接比较，"
            "因为帧率、算法与工作内容不同，不构成等精度加速结论。"
        )
    )

    blocks.append(h1("9 板端 NPU uint8 输入与 SAH 索引最新实测（2026-10-24）"))
    blocks.append(
        paragraph(
            "本节为 2026-10-24 的两项板端测量：一是 NPU 前向改用 uint8 原始输入张量，"
            "二是 ToF 定位所用完整地形 BVH 改用离线 binned-SAH 重建索引。"
            "两项都在离线固定帧或历史回放记录上进行，不含真实相机采集、PnP 与飞控闭环。"
        )
    )
    uint8 = data.npu_uint8
    contract = uint8.get("board_observed_input_contract") or {}
    solo_forward_bf16 = _npu_uint8_run(data, "bf16_then_uint8", "bf16")
    solo_forward_uint8 = _npu_uint8_run(data, "bf16_then_uint8", "uint8")
    coexist_runs = dig(uint8, "coexistence", "runs") or []
    coexist_bf16 = next((run for run in coexist_runs if run.get("model") == "bf16"), {})
    coexist_uint8 = next((run for run in coexist_runs if run.get("model") == "uint8"), {})

    blocks.append(h2("9.1 NPU uint8 原始输入前向"))
    blocks.append(
        paragraph(
            "在第 8 节输入路径优化的基础上，只把网络输入张量改为 uint8 原始像素（"
            f"`{contract.get('name')}`，{contract.get('shape')}，qscale {contract.get('qscale')}、"
            f"zero_point {contract.get('zero_point')}、pixel_format {contract.get('pixel_format')}），"
            "模型权重仍为 BF16，未做 INT8 权重量化。测量为离线固定帧回放、单进程常驻、200 次循环与 10 次预热。"
            "6 个固定验证帧与 timing frame 在 BF16 对照模型与 uint8 候选之间输出张量逐字节相同、检测结果相同；"
            "反序轮次只复测 timing frame 与 frame_000006，与首轮一致。位模式一致只说明该输入路径未改变输出，"
            "不覆盖标签级精度。"
        )
    )
    blocks.append(
        table(
            numbering.table("NPU uint8 原始输入 solo 阶段耗时（200/10，每行 1 组）"),
            ["顺序", "模型", *NPU_UINT8_STAGE_COLUMNS.keys()],
            _npu_uint8_solo_rows(data, NPU_UINT8_STAGE_COLUMNS),
            ["l", "l", *["r"] * len(NPU_UINT8_STAGE_COLUMNS)],
        )
    )
    blocks.append(
        table(
            numbering.table("NPU uint8 原始输入 solo 吞吐与资源（200/10，每行 1 组）"),
            ["顺序", "模型", *NPU_UINT8_TIMING_COLUMNS.keys()],
            _npu_uint8_solo_rows(data, NPU_UINT8_TIMING_COLUMNS),
            ["l", "l", *["r"] * len(NPU_UINT8_TIMING_COLUMNS)],
        )
    )
    blocks.append(
        paragraph(
            "单进程 200/10：bf16 → uint8 顺序端到端 "
            f"{fmt(solo_forward_bf16.get('end_to_end_ms_mean'), 4)} → "
            f"{fmt(solo_forward_uint8.get('end_to_end_ms_mean'), 4)} ms（"
            f"{fmt(solo_forward_bf16.get('hz'), 4)} → {fmt(solo_forward_uint8.get('hz'), 4)} Hz），进程 CPU "
            f"{fmt(solo_forward_bf16.get('process_cpu_percent_of_wall'), 4)}% → "
            f"{fmt(solo_forward_uint8.get('process_cpu_percent_of_wall'), 4)}%，反序一致；"
            "收益来自预处理 "
            f"{fmt(solo_forward_bf16.get('preprocess_ms_mean'), 4)} → "
            f"{fmt(solo_forward_uint8.get('preprocess_ms_mean'), 4)} ms，而推理 "
            f"{fmt(solo_forward_bf16.get('forward_ms_mean'), 4)} → "
            f"{fmt(solo_forward_uint8.get('forward_ms_mean'), 4)} ms 变慢，两者大部分抵消，"
            "端到端收益约 1%。每组顺序只有 1 组数据，不作为统计显著性结论。"
        )
    )
    blocks.append(
        table(
            numbering.table("NPU uint8 原始输入与定位并发（40/5，各 1 组）"),
            ["模型", "NPU Hz", "NPU 进程 CPU %", "整机 busy %", "定位 Hz", "估计器 P99 ms", "窗口严格包含"],
            _npu_uint8_coexist_rows(data),
            ["l", "r", "r", "r", "r", "r", "l"],
        )
    )
    blocks.append(
        paragraph(
            "与定位并发：NPU "
            f"{fmt(dig(coexist_bf16, 'npu', 'hz'), 4)} → {fmt(dig(coexist_uint8, 'npu', 'hz'), 4)} Hz、"
            "NPU 进程 CPU "
            f"{fmt(dig(coexist_bf16, 'npu', 'process_cpu_percent_of_wall'), 4)}% → "
            f"{fmt(dig(coexist_uint8, 'npu', 'process_cpu_percent_of_wall'), 4)}%，定位 "
            f"{fmt(dig(coexist_bf16, 'localization', 'ticks_per_second'), 4)} → "
            f"{fmt(dig(coexist_uint8, 'localization', 'ticks_per_second'), 4)} Hz。"
            "两组 NPU 稳态窗口都严格落在定位主循环内，valid 与 cleanup_verified 均为 true，"
            "定位水平 RMSE 与输入、ToF 指纹不变。整机 busy % 为采样窗口内 /proc/stat 的平均整机负载，"
            "不是 NPU 硬件利用率。"
        )
    )
    blocks.append(
        table(
            numbering.table("NPU uint8 原始输入与哈希"),
            ["输入", "字节", "SHA-256 前 16 位"],
            _npu_uint8_input_rows(data),
            ["l", "r", "l"],
        )
    )
    blocks.append(
        paragraph(
            "限制：离线固定帧回放，不是相机实时采集；该次板端回放未覆盖 PnP 与位姿解算、飞控与"
            "闭环控制、长时温漂与多组重复统计、INT8 权重量化；其中 PnP 的主机侧合成链见 6.1，"
            "板端实时链路仍未覆盖。所测 480×640 配置仍未达到 15 Hz，候选不修改定位算法与 "
            "10 ms 预算。"
        )
    )

    sah = data.sah
    coexist = sah.get("board_coexistence") or {}
    sah_base = coexist.get("baseline") or {}
    sah_cand = coexist.get("candidate") or {}
    sah_acc = coexist.get("accuracy") or {}
    sah_timing = sah.get("host_timing") or {}
    sah_speedup = fmt(sah_timing.get("speedup"), 2)
    sah_samples = as_float(
        dig(data.sah_manifests, "candidate", "runs", "concurrent_localization", "view", "samples")
    )

    blocks.append(h2("9.2 离线 binned-SAH 重建 BVH 索引"))
    blocks.append(
        paragraph(
            "用 3 轴 16 bin 的 binned SAH 重建第 5 节紧凑地形 `terrain_rmuc2027.rmtmap` 的 BVH："
            "三角形顶点位模式与每面平行判定阈值按记录对原样搬运、不重算，三角形与阈值成对置换，"
            "只改变索引与存储次序；构建器为离线工具，主机侧构建、板端只读。"
        )
    )
    blocks.append(
        table(
            numbering.table("SAH 地图结构（baseline vs SAH）"),
            ["指标", "baseline", "SAH"],
            _sah_map_rows(data),
            ["l", "r", "r"],
        )
    )
    blocks.append(
        paragraph(
            "结构校验：44 B 记录逐 original id 字节校验 0 处不一致、多重集相等，置换为双射，"
            "无叶子超过 8，children 索引恒大于 parent，无空子树。"
        )
    )
    blocks.append(
        table(
            numbering.table("SAH 主机正确性与计时（50299 条射线语料）"),
            ["项目", "baseline", "SAH"],
            _sah_host_rows(data),
            ["l", "r", "r"],
        )
    )
    blocks.append(
        paragraph(
            "主机正确性：同一份射线语料下 found 标志与命中后的 depth/point/normal double 位模式逐位一致，"
            f"命中数同为 {fmt(dig(sah, 'host_compare', 'baseline_found'), 0)}；4 对无探针交替计时"
            "（加载与解析在计时之外）中位 "
            f"{fmt(sah_timing.get('baseline_median_ms'), 4)} → "
            f"{fmt(sah_timing.get('candidate_median_ms'), 4)} ms（约 {sah_speedup}x），两侧命中校验和一致。"
            "工作量计数仅用于解释瓶颈，不作为性能结论：每射线 box_calls 均值 "
            f"{fmt(dig(sah, 'probe_counts', 'baseline', 'box_calls_mean'), 3)} → "
            f"{fmt(dig(sah, 'probe_counts', 'candidate', 'box_calls_mean'), 3)}、tri_tests 均值 "
            f"{fmt(dig(sah, 'probe_counts', 'baseline', 'tri_tests_mean'), 3)} → "
            f"{fmt(dig(sah, 'probe_counts', 'candidate', 'tri_tests_mean'), 3)}。"
            f"该 {sah_speedup}x 为主机 raycast 计时，不能替代板端定位的精确加速比。"
        )
    )
    blocks.append(
        paragraph(
            "板端：同一生产定位二进制、同一 NPU runner、同一 uint8 模型与同一 timing frame，"
            "定位参数为 start 7 s、seconds 10、eval-start 3、tof-hz 15、seed 2027、vehicles 1、paced 1，"
            "并发 NPU 40 iters、5 warmup；唯一差别是地图索引。"
            "trace 回放两次均 "
            f"{fmt(dig(sah, 'board_trace', 'records'), 0)} 条、"
            f"{fmt(dig(sah, 'board_trace', 'bytes'), 0)} B、SHA-256 同为 "
            f"{_sha16(sah.get('board_trace'))}，逐字节一致；两组各 18 个产物板端与本地 SHA-256 全部一致，"
            "NPU 稳态窗口严格包含于定位主循环窗口内。"
        )
    )
    blocks.append(
        table(
            numbering.table("SAH 板端定位与 NPU 并发（单组）"),
            ["指标", "baseline", "SAH"],
            _sah_board_rows(data),
            ["l", "r", "r"],
        )
    )
    blocks.append(
        paragraph(
            "结论：SAH 索引把定位主循环平均吞吐 "
            f"{fmt(sah_base.get('ticks_per_second'), 4)} → {fmt(sah_cand.get('ticks_per_second'), 4)} Hz"
            f"（{fmt(sah_samples, 0)} 个 tick、窗口 {fmt(sah_base.get('elapsed_s'), 4)} → "
            f"{fmt(sah_cand.get('elapsed_s'), 4)} s），定位进程 CPU "
            f"{fmt_ratio(sah_base.get('loc_process_cpu_fraction'), 4)} → "
            f"{fmt_ratio(sah_cand.get('loc_process_cpu_fraction'), 4)}、整机 busy（/proc/stat 采样）"
            f"{fmt(sah_base.get('machine_cpu_percent'), 4)}% → {fmt(sah_cand.get('machine_cpu_percent'), 4)}%，"
            "tick 计算 P99 "
            f"{fmt(sah_base.get('tick_compute_p99_ms'), 3)} → {fmt(sah_cand.get('tick_compute_p99_ms'), 3)} ms、最大 "
            f"{fmt(sah_base.get('tick_compute_max_ms'), 3)} → {fmt(sah_cand.get('tick_compute_max_ms'), 3)} ms，"
            f"计算超预算 {fmt(sah_base.get('over_budget_ticks'), 0)} → "
            f"{fmt(sah_cand.get('over_budget_ticks'), 0)}、调度迟到 "
            f"{fmt(sah_base.get('deadline_misses'), 0)} → {fmt(sah_cand.get('deadline_misses'), 0)}。"
            "平均吞吐已到 100 Hz 量级，但 10 ms 硬实时仍未满足：P99 "
            f"{fmt(sah_cand.get('tick_compute_p99_ms'), 3)} ms 高于预算，仍有 "
            f"{fmt(sah_cand.get('over_budget_ticks'), 0)} 个 tick 计算超预算、"
            f"{fmt(sah_cand.get('deadline_misses'), 0)} 次调度迟到，不能只按平均频率判定达标。"
            f"定位水平 RMSE {fmt_exact(sah_acc.get('xy_rmse_m'))} m、最大水平误差 "
            f"{fmt_exact(sah_acc.get('max_xy_error_m'))} m 与输入、ToF 指纹逐位不变；NPU 端到端 "
            f"{fmt(sah_base.get('npu_e2e_fps'), 4)} → {fmt(sah_cand.get('npu_e2e_fps'), 4)} FPS，"
            "仅 forward 容量均值 "
            f"{fmt(sah_base.get('npu_forward_hz_mean'), 4)} → {fmt(sah_cand.get('npu_forward_hz_mean'), 4)} Hz，"
            "端到端与仅 forward 是两个口径，不混用，也不与定位进程 CPU 相加。"
        )
    )
    blocks.append(
        table(
            numbering.table("SAH 输入与哈希"),
            ["输入", "字节", "SHA-256 前 16 位"],
            _sah_input_rows(data),
            ["l", "r", "l"],
        )
    )
    blocks.append(
        paragraph(
            "限制：单机、无通信、无光流的 ToF+IMU+高度辅助标称剖面，真值轨迹取自仿真回放记录，"
            "不是实机飞行数据；每组并发只有 1 组数据，不做统计显著性结论；SAH 只改变索引与存储次序，"
            "不修改定位算法与 10 ms 预算。"
        )
    )

    smoke_manifest = Path("docs/research-20261024/results/current-board-smoke-20261024/20261024-233428/manifest.json")
    smoke = load_json_source(data.root, smoke_manifest, "当前候选板端复测")
    if smoke.get("checks", {}).get("valid") is not True or smoke.get("cleanup_verified") is not True:
        raise MissingData("当前候选板端复测 checks.valid/cleanup_verified 未通过")
    smoke_loc = smoke["runs"]["concurrent_localization"]["view"]
    smoke_npu = smoke["runs"]["concurrent_npu"]["view"]
    blocks.append(
        paragraph(
            "2026-10-24 相同输入、相同条件的候选复测（1001 ticks）：定位 "
            f"{fmt(smoke_loc['loop']['ticks_per_second'], 5)} Hz、进程 CPU "
            f"{fmt_ratio(smoke_loc['timing']['cpu_fraction_of_wall'], 5)}，整机 busy "
            f"{fmt(smoke['derived']['concurrent_machine_cpu']['busy_percent'], 5)}%；NPU "
            f"{fmt(smoke_npu['end_to_end']['hz'], 4)} FPS、进程 CPU "
            f"{fmt(smoke_npu['process_cpu']['percent_of_wall'], 4)}%；tick 计算 P99 "
            f"{fmt(smoke_loc['timing']['tick_compute_ms']['p99'], 5)} / 最大 "
            f"{fmt(smoke_loc['timing']['tick_compute_ms']['max'], 5)} ms，"
            f"{smoke_loc['loop']['compute_over_budget_ticks']} 个计算超预算、"
            f"{smoke_loc['loop']['deadline_misses']} 次调度迟到，10 ms 硬实时仍未满足。"
            "输入与 ToF 指纹、RMSE 与原候选相同。来源：" + smoke_manifest.as_posix() + "。"
        )
    )

    blocks.append(h1("10 ToF 定位误差与有效率"))
    seed_text = f"（{', '.join(str(seed) for seed in seeds)}）" if seeds else ""
    blocks.append(
        paragraph(
            "误差与有效率按场景、融合模式与通信条件分组，每个种子独立运行。"
            f"本批数据含 {len(seeds) if seeds else 0} 个独立种子{seed_text}，结论的重复单位是种子。"
        )
    )
    blocks.append(
        figure(numbering.figure("各场景水平 RMSE（对数纵轴）"), figure_dir / "fig-loc-rmse.png")
    )
    blocks.append(
        table(
            numbering.table("误差与有效率汇总"),
            [
                "场景",
                "模式",
                "通信",
                "种子数",
                "RMSE 中位数 m",
                "种子范围 m",
                "P95 中位数 m",
                "最长失连续 s",
                "总有效率 %",
                "大误差仍有效 %",
            ],
            _table_rows(data),
            ["l", "l", "l", "r", "r", "r", "r", "r", "r", "r"],
        )
    )
    blocks.append(paragraph(_divergence_text(data)))
    divergence_rows = _divergence_rows(data)
    if divergence_rows:
        blocks.append(
            table(
                numbering.table("发散样本"),
                ["场景", "模式", "通信", "种子", "RMSE m", "最大误差 m", "总有效率 %", "大误差仍有效 %"],
                divergence_rows,
                ["l", "l", "l", "r", "r", "r", "r", "r"],
            )
        )
    blocks.append(
        figure(
            numbering.figure("水平有效率与大误差仍标为有效的比例"),
            figure_dir / "fig-loc-valid.png",
        )
    )
    occlusion_rows = _occlusion_rows(data)
    if occlusion_rows:
        blocks.append(
            table(
                numbering.table("传感器遮挡与射线结果（transit 窗口累计）"),
                [
                    "场景",
                    "窗口射线累计",
                    "有效返回累计",
                    "无返回累计",
                    "超量程累计",
                    "丢弃累计",
                    "遮挡累计",
                    "遮挡比例 %",
                ],
                occlusion_rows,
                ["l", *["r"] * 7],
            )
        )
    blocks.append(paragraph(_occlusion_text(data)))

    blocks.append(h1("11 多机通信对照"))
    blocks.append(
        paragraph(
            "通信对照在同一场景、同一模式与同一种子下配对比较，"
            "受限条件的误差变化定义为该条件 RMSE 减去完整共享 RMSE，正值为误差增大。"
        )
    )
    blocks.append(
        figure(
            numbering.figure("通信受限相对完整共享的 RMSE 变化（纵轴对称对数）"),
            figure_dir / "fig-comm-delta.png",
        )
    )
    group_count, consistent = fingerprint_consistency(data)
    if group_count:
        blocks.append(
            paragraph(
                f"输入指纹按窗口、场景、模式与种子分组共 {group_count} 组，"
                f"其中 {consistent} 组在三种通信条件下完全一致，"
                "用于确认配对对照使用同一批测量输入。"
            )
        )
    blocks.append(paragraph(_communication_text(data)))
    blocks.append(paragraph(_pairing_text(data)))

    blocks.append(h1("12 瓶颈与决策"))
    blocks.append(paragraph(_bottleneck_text(data, reference)))
    blocks.append(
        table(
            numbering.table("最长单次调用排序"),
            ["阶段", "最差配置", "调用数", "实测 Hz", "平均 ms", "P95 ms", "P99 ms", "最长 ms"],
            _bottleneck_rows(data),
            ["l", "l", "r", "r", "r", "r", "r", "r"],
        )
    )
    blocks.append(paragraph(_decision_text(data, reference)))

    blocks.append(h1("13 后续验证"))
    blocks.append(paragraph(_followup_text(data)))

    blocks.append(h1("14 复现附录"))
    blocks.append(h2("14.1 生成命令"))
    blocks.append(
        code(
            "$ErrorActionPreference = 'Stop'\n"
            "$reportPython = '<workspace 依赖运行时>/python.exe'\n"
            "$poppler = '<workspace 依赖运行时>/native/poppler/Library/bin'\n"
            "& '.venv/Scripts/python.exe' -X utf8 'scripts/build_research_20261023_report.py' sync\n"
            "if ($LASTEXITCODE -ne 0) { throw '输入入库失败' }\n"
            "& '.venv/Scripts/python.exe' -X utf8 'scripts/build_research_20261023_report.py' figures\n"
            "if ($LASTEXITCODE -ne 0) { throw '图表生成失败' }\n"
            "& '.venv/Scripts/python.exe' -X utf8 'scripts/build_research_20261023_report.py' markdown\n"
            "if ($LASTEXITCODE -ne 0) { throw 'Markdown 生成失败' }\n"
            "& $reportPython -X utf8 'scripts/build_research_20261023_report.py' pdf\n"
            "if ($LASTEXITCODE -ne 0) { throw 'PDF 生成失败' }\n"
            "& \"$poppler\\pdftoppm.exe\" -png -r 110 'docs/research-20261023/report.pdf' 'tmp/report-pages/page'\n"
            "if ($LASTEXITCODE -ne 0) { throw 'PDF 页面渲染失败' }"
        )
    )
    blocks.append(
        paragraph(
            "图表阶段使用仓库 .venv 的 matplotlib；Markdown 与 PDF 阶段由 workspace 依赖运行时执行，"
            "该运行时提供 reportlab；逐页 PNG 检查使用同一运行时中的 Poppler。"
            "$reportPython 与 $poppler 按该运行时在本机的实际路径填写。"
        )
    )
    blocks.append(h2("14.2 输入数据清单"))
    blocks.append(
        table(
            numbering.table("输入文件与摘要"),
            ["文件", "字节", "SHA-256 前 16 位"],
            _source_rows(data),
            ["l", "r", "l"],
        )
    )
    blocks.append(h2("14.3 图表口径"))
    blocks.append(
        table(
            numbering.table("图表输入与计算式"),
            ["图", "输入", "计算式"],
            _figure_source_rows(numbering),
            ["l", "l", "l"],
        )
    )
    blocks.append(h2("14.4 数值核对"))
    blocks.append(paragraph(_validation_text(data)))
    extra_windows = [window for window in data.localization.windows() if window != data.localization.primary_window()]
    if extra_windows:
        blocks.append(
            paragraph(
                "定位实验同时覆盖了 "
                + "、".join(extra_windows)
                + " 窗口，主表与主图只使用 "
                + data.localization.primary_window()
                + " 窗口；其余窗口按下表单独给出，差值为相对同场景同模式的 "
                + data.localization.primary_window()
                + " 窗口中位数。"
            )
        )
        blocks.append(
            table(
                numbering.table("其余窗口对照"),
                [
                    "场景",
                    "模式",
                    "通信",
                    "种子数",
                    "RMSE 中位数 m",
                    "总有效率 %",
                    "与主窗口差值 m",
                ],
                [
                    row
                    for window in extra_windows
                    for row in _window_detail_rows(data, window)
                ],
                ["l", "l", "l", "r", "r", "r", "r"],
            )
        )
    blocks.append(h2("14.5 测试状态"))
    companion = data.companion_tests
    companion_runner = ""
    if companion.runner_sha256:
        companion_runner = (
            f"该次测试的 companion runner {COMPANION_RUNNER.name} SHA-256 为 "
            f"{companion.runner_sha256}"
            + (
                f"（本地副本 {companion.runner_bytes} 字节，与该哈希一致）"
                if companion.runner_bytes
                else ""
            )
            + "。"
        )
    blocks.append(
        paragraph(
            f"2026-10-24 的测试记录：完整 CTest 通过 {companion.passed} / {companion.total}，"
            f"失败 {companion.failed}。"
            "测试命令为 `ctest --test-dir '/mnt/d/Robomaster code/drone/build/companion-tests' "
            "--output-on-failure`，逐用例日志逐字节入库为 "
            f"results/companion-20261024/{COMPANION_TEST_LOG_NAME}"
            f"（{companion.path.stat().st_size} 字节，SHA-256 {companion.log_sha256()}）。"
            + companion_runner
            + "`flight_feedback_io`（simulation/tests/test_flight_feedback_io.py）"
            "的姿态时间对齐用例修复前航向断言给出期望 -0.03、实测 -1.03，本次运行记为通过。"
            "当前 CPU 与 NPU 配置的测试见 6.1。"
        )
    )
    blocks.append(h2("14.6 来源"))
    blocks.append(
        paragraph(
            "场景噪声与占位参数、板端测量与定位消融实验分别来自场地与测距干扰、板端负载、"
            "通信消融三项实验，对应说明文档为 docs/research-20261023/tof-sources.md、"
            "docs/research-20261023/nano-findings.md 与 docs/research-20261023/localization-findings.md。"
            "完整图板端定位见 docs/research-20261023/board-localization-findings.md。"
            "NPU 迁移见 docs/research-20261023/npu-findings.md，其上游为 SZURPVision 固定提交 "
            "ccb5dfe09696edeea445ffb8f99adaa7c383ec3a（MIT），装甲模型 "
            "Infantry-v8n-fp16-20260726-D1.8w-B16.onnx 的 SHA-256 为 "
            "8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e，"
            "转换使用 TPU-MLIR 1.30.2。"
            "板端定位回放的输入可靠性与 A/B 见 "
            "docs/research-20261023/localization-realtime-findings.md 与 "
            "docs/research-20261023/localization-realtime-evidence.json。"
            "NPU 输入路径优化见 docs/research-20261023/npu-optimization-findings.md，"
            "采用批次的汇总为 docs/research-20261023/npu-optimization-evidence.json，"
            f"其 SHA-256（LF 归一化）为 {NPU_OPT_EVIDENCE_SHA256}，字节数 {NPU_OPT_EVIDENCE_BYTES}。"
            "uint8 输入与 SAH 索引见 docs/research-20261024/npu-uint8-board-findings.md、"
            "docs/research-20261024/tof-bvh-sah-findings.md 及对应 evidence.json；"
            "板端并发原始 manifest 见第 14.2 节清单。"
            "2026-10-25 的主机侧接口状态见 simulation/research/npu-runtime.md 与 "
            "docs/research-20261025/armor-corner-pnp.md；主机侧 CTest 记录见 "
            "docs/research-20261025/results/report-npu-integration-20261025/npu-detector-tests-20261025/。"
            "板端只读健康复核的原始记录见第 14.2 节清单中的 board-health-20261025。"
            "场景与定位数字来自原始 JSON（见 14.2 清单）；"
            "板端数字取自板端测量 JSON 与 summary 的 device 字段。"
        )
    )
    return blocks


# ---------------------------------------------------------------- 正文


def _fixed_metrics(localization, scenario, mode):
    """固定模式与完整共享通信下的中位数指标。"""
    records = localization.select(scenario=scenario, mode=mode, communication="full")
    if not records:
        return None
    return {
        "rmse": median([record.rmse_xy_m for record in records]),
        "valid": median([record.xy_valid_fraction for record in records]),
        "false": median([record.false_valid_fraction for record in records]),
    }


def _summary_text(data: ReportData, reference, seeds) -> list:
    """摘要拆成两段：固定模式与通信的定位数值，以及实机负载的关键风险。"""
    localization = data.localization
    window = localization.primary_window()
    counts = {}
    for record in localization.select(window="*"):
        counts[record.window] = counts.get(record.window, 0) + 1
    window_text = "、".join(f"{name} {counts[name]} 条" for name in sorted(counts))
    seed_text = f"（{', '.join(str(seed) for seed in seeds)}）" if seeds else ""

    scenarios = ("ideal", "noise", "occluders", "combined", "adverse")
    imu = [_fixed_metrics(localization, scenario, "tof_imu_height") for scenario in scenarios]
    flow = [_fixed_metrics(localization, scenario, "tof_flow_imu_height") for scenario in scenarios]

    first = [
        "截至 2026-10-25，当前开发板未连接相机与 ToF；板端性能由固定图像和仿真量测回放测得，"
        "CPU 与耗时为真板实测，定位误差来自仿真输入。",
        "同日板端只读复核显示板端网络可达，但 SSH 端口在连接建立后未发送 banner 即关闭，"
        "未完成认证，当前无法登录并复测，原因未知。",
        f"本报告汇总 {len(localization.records)} 条定位运行记录（{window_text}）、"
        f"10/23 板端负载的 {len(data.board.completed())} 组完成校验测量"
        + (f"与 {len(data.board.incomplete())} 组未完成配置。" if data.board.incomplete() else "。"),
        f"定位结论的重复单位是独立随机种子{seed_text}，同一条件下的连续帧不作为独立重复。",
    ]
    if all(imu):
        first.append(
            f"固定 ToF+IMU+高度辅助模式、完整共享通信、{window} 窗口时，"
            "水平 RMSE 中位数按理想静态、仅测距噪声、仅未知占位、噪声与占位、恶劣测距依次为 "
            + "、".join(fmt(item["rmse"]) for item in imu)
            + " m，对应总有效率中位数 "
            + "、".join(fmt_ratio(item["valid"]) for item in imu)
            + "；其中噪声与占位叠加的大误差仍标为有效比例中位数 "
            + fmt_ratio(imu[3]["false"])
            + "。"
        )
    if all(flow):
        first.append(
            "同一批输入下 ToF+光流+IMU+高度辅助模式的水平 RMSE 中位数依次为 "
            + "、".join(fmt(item["rmse"]) for item in flow)
            + " m，总有效率中位数均为 "
            + fmt_ratio(median([item["valid"] for item in flow]))
            + "。"
        )

    skipped = reference.skipped_fraction
    second = [
        f"2026-10-23 板端负载参考配置 {reference.name} 完成 "
        f"{fmt(reference.elapsed_s, 0)} s 运行：实测视觉频率 "
        f"{fmt(reference.achieved_hz('vision_detect_pnp'), 2)} Hz、导航频率 "
        f"{fmt(reference.achieved_hz('navigation'), 2)} Hz，平均进程 CPU "
        f"{fmt(reference.process_cpu_percent, 1)}%、整机 CPU "
        f"{fmt(reference.device_cpu_percent(), 1)}%，单轮 P99 "
        f"{fmt(as_float(reference.data.get('tick_work', {}).get('p99_ms')), 1)} ms、最长 "
        f"{fmt(as_float(reference.data.get('tick_work', {}).get('max_ms')), 1)} ms，"
        f"跳过槽位 {fmt(as_float(reference.data.get('skipped_ticks')), 0)} 次"
        f"（约 {fmt(100 * skipped if skipped is not None else None, 3)}%），"
        f"10 ms 截止期违例 {fmt(as_float(reference.data.get('deadline_misses')), 0)} 次"
        f"（{fmt(reference.elapsed_s, 0)} s 内累计）。"
    ]
    solo_bf16 = _npu_uint8_run(data, "bf16_then_uint8", "bf16")
    solo_uint8 = _npu_uint8_run(data, "bf16_then_uint8", "uint8")
    current = data.sah["board_coexistence"]["candidate"]
    second.append(
        "2026-10-24 的 NPU 视觉与完整地图定位板端离线回放已验证可行（见第 9 节）。"
        "NPU raw uint8 输入保持 BF16 权重，6 帧输出与 BF16 输入逐位相同；solo 200/10 端到端 "
        f"{fmt(solo_bf16.get('hz'), 4)} → {fmt(solo_uint8.get('hz'), 4)} Hz、进程 CPU "
        f"{fmt(solo_bf16.get('process_cpu_percent_of_wall'), 4)}% → "
        f"{fmt(solo_uint8.get('process_cpu_percent_of_wall'), 4)}%。"
        "SAH 索引与 NPU 并发时，定位平均 "
        f"{fmt(current.get('ticks_per_second'), 4)} Hz、定位进程 CPU "
        f"{fmt_ratio(current.get('loc_process_cpu_fraction'), 4)}，整机 busy "
        f"{fmt(current.get('machine_cpu_percent'), 4)}%，NPU 端到端 "
        f"{fmt(current.get('npu_e2e_fps'), 4)} FPS；平均吞吐达到 100 Hz 量级，"
        f"但 tick 计算 P99 {fmt(current.get('tick_compute_p99_ms'), 3)} ms、"
        f"{fmt(current.get('over_budget_ticks'), 0)} 个计算超预算、"
        f"{fmt(current.get('deadline_misses'), 0)} 次调度迟到，10 ms 硬实时仍未满足。"
        "该回放的 3.69 cm 水平 RMSE 来自仿真真值轨迹、合成 IMU 与 SIM_HEIGHT_ASSIST 高度辅助，"
        "不能作为实机传感器精度；真实相机/ISP 与飞控闭环尚未接入验证，PnP 的主机侧合成链见 6.1。"
    )
    diverged = divergence_records(data)
    if diverged:
        worst = diverged[0]
        second.append(
            f"精度结论必须与发散样本同时引用：本批 {window} 窗口 "
            f"{len(localization.select())} 条运行中有 {len(diverged)} 条水平 RMSE 超过 1.0 m"
            f"（两个窗口合计 {divergence_total(data)} 条），"
            f"最差一条为{SCENARIO_LABELS.get(worst.scenario)}、"
            f"{MODE_LABELS.get(worst.mode)}、{COMM_LABELS.get(worst.communication)}、"
            f"种子 {worst.seed}，RMSE {fmt(worst.rmse_xy_m)} m、单点最大误差 "
            f"{fmt(worst.max_xy_m)} m、总有效率 {fmt_ratio(worst.xy_valid_fraction)}；"
            "中位数不能代表这些样本。"
        )
    return ["".join(first), "".join(second)]


def _conclusion_text(data: ReportData, reference, seeds) -> str:
    parts = []
    for mode in MODE_ORDER:
        for communication in ("off", "intermittent"):
            sentence = _paired_sentence(
                data, communication, COMM_LABELS[communication], mode=mode
            )
            if sentence:
                parts.append(f"{MODE_LABELS[mode]}：{sentence}")
    if parts:
        parts.append(
            "配对差值只覆盖本批场景与种子，不构成协同融合普遍提升或普遍退化的结论。"
        )
    bottleneck = _bottleneck_rows(data, limit=3)
    if bottleneck:
        parts.append(
            "最长单次调用依次为："
            + "、".join(f"{row[0]}（{row[1]}，最长 {row[-1]} ms）" for row in bottleneck)
            + "，调度决策按该排序给出。"
        )
    if not parts:
        parts.append("本批数据不足以给出跨条件结论。")
    return "".join(parts)


def _occlusion_text(data: ReportData) -> str:
    occluders = data.localization.select(
        scenario="occluders", mode="tof_imu_height", communication="full"
    )
    ideal = data.localization.select(
        scenario="ideal", mode="tof_imu_height", communication="full"
    )
    stats = occlusion_stats(data)
    parts = []
    occluded = stats.get("occluders") or {}
    if occluded.get("occluded_rays") is not None and occluded.get("tof_frames"):
        per_frame = occluded.get("rays") / occluded["tof_frames"] if occluded.get("rays") else None
        parts.append(
            "表中射线与遮挡为单次运行窗口内的累计值，跨 3 个种子的平均；"
            f"transit 窗口累计 {fmt(occluded.get('rays'), 0)} 条射线，"
            f"对应 {fmt(occluded.get('tof_frames'), 0)} 个 ToF 帧、每帧 "
            f"{fmt(per_frame, 0)} 像素（四机 × 三传感器 × 8×8）。"
            "仅未知占位场景下，被占位体挡住的射线窗口累计 "
            f"{fmt(occluded.get('occluded_rays'), 0)} 条，"
            f"占全部射线 {fmt_ratio(occluded.get('occluded_fraction'))}，"
            f"折合每帧约 {fmt(occluded.get('occluded_rays') / occluded['tof_frames'], 1)} 条。"
        )
    ideal_stats = stats.get("ideal") or {}
    if ideal_stats.get("no_return") is not None:
        parts.append(
            f"理想场景窗口累计射线 {fmt(ideal_stats.get('rays'), 0)} 条，"
            f"有效返回 {fmt(ideal_stats.get('valid_returns'), 0)} 条，"
            f"无返回 {fmt(ideal_stats.get('no_return'), 0)} 条，"
            f"超量程 {fmt(ideal_stats.get('out_of_range'), 0)} 条。"
        )
    if occluders and ideal:
        parts.append(
            "固定 ToF+IMU+高度辅助模式与完整共享通信时，仅未知占位的 RMSE 中位数为 "
            f"{fmt(median([record.rmse_xy_m for record in occluders]))} m，"
            f"理想静态为 {fmt(median([record.rmse_xy_m for record in ideal]))} m；"
            "两者之差是占位遮挡在本仿真条件下的敏感度量。"
        )
    blackout = data.localization.select(scenario="blackout")
    if blackout:
        parts.append(
            "局部 ToF 暂停场景的最长失连续时间中位数 "
            f"{fmt(median([record.longest_invalid_s for record in blackout]))} s，"
            "用于判断暂停段是否被高度与惯性预测覆盖。"
        )
    parts.append(
        "初始位置与偏航按固定偏差施加且过程中不重置，因此表中的误差包含出生误差的收敛过程。"
    )
    return "".join(parts)


def _incomplete_text(data: ReportData, reference) -> str:
    parts = []
    for profile in data.board.incomplete():
        entry = profile.entry or {}
        verification = profile.verification
        failures = verification.get("failures")
        failures = failures if isinstance(failures, list) else []
        missing_stages = [
            str(item).split(":", 1)[1]
            for item in failures
            if isinstance(item, str) and item.startswith("missing_required_stages:")
        ]
        detail = profile.oom_line()
        parts.append(
            f"{profile.name} 在 {fmt(as_float(entry.get('wall_seconds')), 1)} s 后结束，"
            f"退出状态 {entry.get('exit_status')}"
            + (f"，内核记录显示 {detail}" if detail else "")
            + "。"
            + (
                f"该次运行没有产生任何阶段样本，缺失阶段共 {len(missing_stages[0].split(','))} 个。"
                if missing_stages
                else ""
            )
        )
    if data.board.missing:
        parts.append("未启动的配置：" + "、".join(data.board.missing) + "。")
    parts.append(
        "该配置不计入定频回放表，也不作为算力结论依据；"
        "内核记录显示进程在加载阶段被 OOM 终止，说明整幅地形加载所需内存超出当时可用额度。"
        "失败发生在主循环开始之前，只能证明加载阶段内存分配失败，"
        "不能由匿名 RSS 与 CommitLimit 的数值关系断定具体成因"
        "（overcommit_memory=0 为启发式模式，硬提交约束对应 mode=2）。"
        "该内存前提已由紧凑 BVH 与单遍加载解决，见第 5 节。"
    )
    return "".join(parts)


def _pairing_text(data: ReportData) -> str:
    checked, worst = verify_pairing(data)
    if not checked:
        return "配对差值由运行记录直接重算，输入侧没有独立的逐种子配对表可供比对。"
    return (
        "配对差值同时由运行记录重算，并与输入侧的逐种子配对表逐项比对："
        f"{checked} 项一致，最大偏差 {worst:.2e}。"
    )


def _validation_text(data: ReportData) -> str:
    checked, worst = verify_pairing(data)
    windows = data.localization.windows()
    parts = [
        "报告中的场景与定位表格由输入 JSON 重新计算；"
        "板端阶段、tick 与资源字段取自板端测量 JSON（本身为原始派生数据）。"
        f"定位记录 {len(data.localization.records)} 条，"
        f"独立种子 {len(data.localization.seeds())} 个，"
        f"窗口 {'、'.join(windows) if windows else '—'}。"
    ]
    if data.localization.sensor_model:
        parts.append(f"传感器侧记录 {len(data.localization.sensor_model)} 条，用于遮挡与射线统计。")
    if checked:
        parts.append(f"配对差值重算与逐种子配对表比对 {checked} 项，最大偏差 {worst:.2e}。")
    group_count, consistent = fingerprint_consistency(data)
    if group_count:
        parts.append(
            f"输入指纹分组 {group_count} 组，其中 {consistent} 组在三种通信条件下一致。"
        )
    parts.append(
        "定频回放表的整机 CPU 取自板端 summary 的 device 字段"
        "（监控通道对 /proc/stat 的逐间隔差分结果）；"
        "图 4 的逐秒曲线由同一通道的 device.samples 原始采样重算。"
        "完整图板端定位数字取自 docs/research-20261023/results/board-localization-20261024/ "
        "下两次运行的 result.json 与 manifest.json。"
    )
    return "".join(parts)


def _window_rows(data: ReportData, windows):
    rows = []
    for window in windows:
        records = data.localization.select(window=window)
        if not records:
            continue
        seeds = {record.seed for record in records if record.seed is not None}
        rows.append(
            [
                window,
                str(len(records)),
                str(len(seeds)),
                fmt(median([record.rmse_xy_m for record in records])),
                fmt_ratio(mean([record.xy_valid_fraction for record in records])),
            ]
        )
    return rows


def paired_deltas(data: ReportData, communication: str, mode=None):
    """受限条件相对完整共享的逐种子配对差值，仅在同场景、同模式、同种子内比较。"""
    base = {
        (record.mode, record.scenario, record.seed): record.rmse_xy_m
        for record in data.localization.select(communication="full")
    }
    deltas = []
    for record in data.localization.select(communication=communication, mode=mode):
        reference = base.get((record.mode, record.scenario, record.seed))
        if reference is not None and record.rmse_xy_m is not None:
            deltas.append(record.rmse_xy_m - reference)
    return deltas


def divergence_records(data: ReportData, threshold=1.0):
    """水平 RMSE 超过阈值的发散样本，按误差从大到小排列。"""
    records = [
        record
        for record in data.localization.select()
        if record.rmse_xy_m is not None and record.rmse_xy_m > threshold
    ]
    records.sort(key=lambda record: record.rmse_xy_m, reverse=True)
    return records


def divergence_total(data: ReportData, threshold=1.0) -> int:
    """两个窗口合计的发散样本数。"""
    return sum(
        1
        for record in data.localization.select(window="*")
        if record.rmse_xy_m is not None and record.rmse_xy_m > threshold
    )


def fingerprint_consistency(data: ReportData):
    """按窗口、场景、模式、种子分组，检查三种通信条件是否使用同一输入指纹。"""
    groups = {}
    for record in data.localization.select(window="*"):
        if record.input_fingerprint is None:
            continue
        key = (record.window, record.scenario, record.mode, record.seed)
        groups.setdefault(key, set()).add(record.input_fingerprint)
    consistent = sum(1 for values in groups.values() if len(values) == 1)
    return len(groups), consistent


def _divergence_text(data: ReportData, threshold=1.0) -> str:
    total = len(data.localization.select())
    diverged = divergence_records(data, threshold)
    if not diverged:
        return f"本批 {total} 条运行中没有水平 RMSE 超过 {threshold:.1f} m 的发散样本。"
    worst = diverged[0]
    scenarios = "、".join(
        sorted({SCENARIO_LABELS.get(record.scenario, record.scenario) for record in diverged})
    )
    modes = "、".join(sorted({MODE_LABELS.get(record.mode, record.mode) for record in diverged}))
    communications = "、".join(
        sorted({COMM_LABELS.get(record.communication, record.communication) for record in diverged})
    )
    return (
        f"本批主窗口 {total} 条运行中有 {len(diverged)} 条水平 RMSE 超过 {threshold:.1f} m，"
        f"两个窗口合计 {divergence_total(data, threshold)} 条，"
        f"出现在{scenarios}场景、{modes}模式与{communications}通信条件下。"
        f"最差一条为{SCENARIO_LABELS.get(worst.scenario)}、{MODE_LABELS.get(worst.mode)}、"
        f"{COMM_LABELS.get(worst.communication)}、种子 {worst.seed}，"
        f"RMSE {fmt(worst.rmse_xy_m)} m，总有效率 {fmt_ratio(worst.xy_valid_fraction)}。"
        "这些样本属于估计器发散，与分位数一起报告，中位数不能代表它们。"
    )


def _paired_sentence(data: ReportData, communication: str, label: str, mode=None) -> str:
    deltas = paired_deltas(data, communication, mode=mode)
    if not deltas:
        return ""
    large = [value for value in deltas if abs(value) > 0.5]
    increased = sum(1 for value in deltas if value > 0)
    return (
        f"相对完整共享，{label}的逐种子配对 RMSE 差值中位数为 {fmt(median(deltas))} m，"
        f"四分位区间 {fmt(percentile(deltas, 0.25))} 到 {fmt(percentile(deltas, 0.75))} m，"
        f"{increased} / {len(deltas)} 组误差增大，其中 {len(large)} 组绝对变化超过 0.5 m。"
    )


def _window_detail_rows(data: ReportData, window: str):
    primary = data.localization.primary_window()
    rows = []
    for scenario in SCENARIO_ORDER:
        for mode in MODE_ORDER:
            for communication in COMM_ORDER:
                records = data.localization.select(
                    scenario=scenario, mode=mode, communication=communication, window=window
                )
                if not records:
                    continue
                current = median([record.rmse_xy_m for record in records])
                base = median(
                    [
                        record.rmse_xy_m
                        for record in data.localization.select(
                            scenario=scenario,
                            mode=mode,
                            communication=communication,
                            window=primary,
                        )
                    ]
                )
                delta = current - base if current is not None and base is not None else None
                valid_mean = mean([record.xy_valid_fraction for record in records])
                rows.append(
                    [
                        SCENARIO_LABELS[scenario],
                        MODE_LABELS[mode],
                        COMM_LABELS[communication],
                        str(len({record.seed for record in records if record.seed is not None})),
                        fmt(current),
                        fmt(100 * valid_mean if valid_mean is not None else None, 1),
                        fmt(delta),
                    ]
                )
    return rows


def _communication_text(data: ReportData) -> str:
    parts = []
    for mode in MODE_ORDER:
        for communication in ("off", "intermittent"):
            deltas = paired_deltas(data, communication, mode=mode)
            if not deltas:
                continue
            large = [value for value in deltas if abs(value) > 0.5]
            increased = sum(1 for value in deltas if value > 0)
            parts.append(
                f"{MODE_LABELS[mode]}、{COMM_LABELS[communication]} 的配对差值中位数 "
                f"{fmt(median(deltas))} m，四分位区间 {fmt(percentile(deltas, 0.25))} 到 "
                f"{fmt(percentile(deltas, 0.75))} m，{increased} / {len(deltas)} 组误差增大，"
                f"其中 {len(large)} 组绝对变化超过 0.5 m。"
            )
    rates = [
        record.uwb_accept_rate
        for record in data.localization.records
        if record.uwb_accept_rate is not None
    ]
    if rates:
        parts.append(
            f"队友更新接受率平均 {fmt_ratio(mean(rates))}，"
            "因此共享与关闭的差别只来自少量被接受的队友约束。"
        )
    parts.append(
        "配对比较只在同场景、同模式、同种子内进行；关闭条件不调用队友融合，"
        "共享条件的队友状态来自估计器而非真值。"
    )
    return "".join(parts)


def _bottleneck_text(data: ReportData, reference) -> str:
    skipped = reference.skipped_fraction
    parts = [
        f"参考配置 {reference.name} 的跳过槽位比例为 "
        f"{fmt(100 * skipped if skipped is not None else None, 1)}%，"
        f"单轮 P99 {fmt(as_float(reference.data.get('tick_work', {}).get('p99_ms')), 1)} ms、"
        f"最长 {fmt(as_float(reference.data.get('tick_work', {}).get('max_ms')), 1)} ms，"
        f"截止期错过 {fmt(as_float(reference.data.get('deadline_misses')), 0)} 次。"
    ]
    heavy = [
        (stage, as_float(entry.get("max_ms")) or 0)
        for stage, entry in reference.stages.items()
        if stage in STAGE_LABELS
    ]
    heavy.sort(key=lambda item: item[1], reverse=True)
    if heavy:
        parts.append(
            "单次调用最长的阶段为："
            + "、".join(f"{STAGE_LABELS[stage]}（{fmt(value, 1)} ms）" for stage, value in heavy[:3])
            + "；调度预算应优先覆盖这些阶段，并保留最新输入策略，不补执行积压槽位。"
        )
    return "".join(parts)


def _decision_text(data: ReportData, reference) -> str:
    coexist = data.sah.get("board_coexistence") or {}
    sah_base = coexist.get("baseline") or {}
    sah_cand = coexist.get("candidate") or {}
    return (
        "决策顺序为：第一，完整 RMUC2027 地图已在板端加载并运行定位（2026-10-24，见第 5 节），"
        "10/23 的全图加载 OOM 由紧凑 BVH 与单遍加载解决，内存前提不再是阻断项；"
        "第二，定位主循环的地图匹配开销已通过离线 binned-SAH 重建 BVH 索引大幅降低（见第 9 节）："
        f"与 NPU 并发时平均吞吐 {fmt(sah_base.get('ticks_per_second'), 4)} → "
        f"{fmt(sah_cand.get('ticks_per_second'), 4)} Hz、定位进程 CPU "
        f"{fmt_ratio(sah_base.get('loc_process_cpu_fraction'), 4)} → "
        f"{fmt_ratio(sah_cand.get('loc_process_cpu_fraction'), 4)}，"
        "但 10 ms 硬实时仍未满足（tick 计算 P99 "
        f"{fmt(sah_cand.get('tick_compute_p99_ms'), 3)} ms、"
        f"{fmt(sah_cand.get('over_budget_ticks'), 0)} 个 tick 计算超预算、"
        f"{fmt(sah_cand.get('deadline_misses'), 0)} 次调度迟到），"
        "不能只按平均 100 Hz 判定达标，下一步针对剩余长尾继续削峰；"
        "第三，为 ToF、视觉与控制分别设定调度预算，保留时间戳与最新帧策略，不补执行积压槽位；"
        "第四，视觉分支已按异步方式运行，应保持现有异步并核对导航截止期与每轮预算，"
        "而不是把它当作尚未实现的新方案；"
        "第五，定位精度结论按模式与通信条件分别引用，不把理想地图同源自洽结果当作实物定位指标。"
        f"当前 {reference.name} 的实测导航频率与请求值的差距是是否需要降载的直接判据。"
    )


def _followup_text(data: ReportData) -> str:
    return (
        "板端 SSH 当前不可用（见第 2.2 节），板端复测需在连接恢复后进行；"
        "后续验证按以下顺序安排：第一，用实机采集的 ToF 与图像数据重新标定噪声参数，"
        "替换本报告的假设取值；第二，在真实多机链路上重复通信对照，覆盖丢包、延迟与断链恢复；"
        "第三，把回放链路接入飞控闭环，验证定位误差对轨迹与接触结果的传递；"
        "第四，延长板端持续运行时间，观察温度与内存的长期趋势；"
        "第五，在更多独立种子上重复遮挡与恶劣测距场景，确认误差分位数的稳定性；"
        "第六，把实机相机与 ISP 通路接入 NPU 前向链路，在板上测端到端并与主机证据对照；"
        "第七，针对 SAH 后仍存在的 10 ms 尾延迟定位具体阶段并继续削峰，用多组重复确认。"
    )


# ---------------------------------------------------------------- Markdown


def to_markdown(blocks) -> str:
    lines = []
    for block in blocks:
        kind = block[0]
        if kind == "h1":
            lines += ["", f"## {block[1]}", ""]
        elif kind == "h2":
            lines += ["", f"### {block[1]}", ""]
        elif kind == "p":
            lines += [block[1], ""]
        elif kind == "table":
            _kind, caption, headers, rows, aligns = block
            lines += [f"**{caption}**", ""]
            lines.append("| " + " | ".join(str(header) for header in headers) + " |")
            lines.append("|" + "|".join(":--" if align == "l" else "--:" for align in aligns) + "|")
            for row in rows:
                lines.append("| " + " | ".join(str(cell) for cell in row) + " |")
            lines.append("")
        elif kind == "figure":
            _kind, caption, path = block
            lines += [f"![{caption}](figures/{Path(path).name})", "", f"*{caption}*", ""]
        elif kind == "code":
            lines += ["```powershell", block[1], "```", ""]
    return "\n".join(lines).strip() + "\n"


# ---------------------------------------------------------------- PDF


PDF_FONTS = [
    ("ReportBody", r"C:\Windows\Fonts\msyh.ttc", 0),
    ("ReportBold", r"C:\Windows\Fonts\msyhbd.ttc", 0),
]


def to_pdf(blocks, output: Path):
    from PIL import Image as PILImage
    from reportlab.lib import colors
    from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY, TA_LEFT, TA_RIGHT
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.lib.units import cm
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.platypus import (
        BaseDocTemplate,
        Frame,
        Image,
        KeepTogether,
        PageTemplate,
        Paragraph,
        Table,
        TableStyle,
    )

    for name, path, index in PDF_FONTS:
        pdfmetrics.registerFont(TTFont(name, path, subfontIndex=index))

    body = ParagraphStyle(
        "body",
        fontName="ReportBody",
        fontSize=10,
        leading=15,
        alignment=TA_LEFT,
        spaceAfter=6,
        textColor=colors.black,
        wordWrap="CJK",
    )
    title_style = ParagraphStyle(
        "title",
        parent=body,
        fontName="ReportBold",
        fontSize=19,
        leading=26,
        alignment=TA_LEFT,
        spaceAfter=8,
    )
    heading1 = ParagraphStyle(
        "h1",
        parent=body,
        fontName="ReportBold",
        fontSize=14,
        leading=20,
        spaceBefore=14,
        spaceAfter=6,
        keepWithNext=1,
    )
    heading2 = ParagraphStyle(
        "h2",
        parent=body,
        fontName="ReportBold",
        fontSize=11.5,
        leading=17,
        spaceBefore=10,
        spaceAfter=4,
        keepWithNext=1,
    )
    heading2_plain = ParagraphStyle("h2plain", parent=heading2, keepWithNext=0)
    figure_caption_style = ParagraphStyle(
        "caption",
        parent=body,
        fontSize=8.5,
        leading=12,
        alignment=TA_CENTER,
        spaceBefore=3,
        spaceAfter=10,
    )
    table_caption_style = ParagraphStyle(
        "tablecaption",
        parent=body,
        fontName="ReportBold",
        fontSize=9,
        leading=13,
        alignment=TA_LEFT,
        spaceBefore=6,
        spaceAfter=4,
        keepWithNext=1,
    )
    table_caption_plain = ParagraphStyle(
        "tablecaptionplain",
        parent=table_caption_style,
        keepWithNext=0,
    )
    table_caption_cell = ParagraphStyle(
        "tablecaptioncell",
        parent=table_caption_style,
        spaceBefore=0,
        spaceAfter=2,
        keepWithNext=0,
    )
    code_style = ParagraphStyle(
        "code",
        parent=body,
        fontSize=8.5,
        leading=13,
        alignment=TA_LEFT,
        leftIndent=10,
        spaceAfter=6,
    )
    align_map = {"l": TA_LEFT, "c": TA_CENTER, "r": TA_RIGHT}
    cell_styles = {}
    for align, value in align_map.items():
        cell_styles[align] = ParagraphStyle(
            f"cell-{align}", parent=body, fontSize=8, leading=11, alignment=value, spaceAfter=0
        )
    header_styles = {}
    for align, value in align_map.items():
        header_styles[align] = ParagraphStyle(
            f"head-{align}",
            parent=body,
            fontName="ReportBold",
            fontSize=8,
            leading=11,
            alignment=value,
            spaceAfter=0,
            textColor=colors.white,
        )

    page_width, page_height = A4
    margin_x, margin_top, margin_bottom = 2.1 * cm, 1.9 * cm, 1.7 * cm
    frame = Frame(
        margin_x,
        margin_bottom,
        page_width - 2 * margin_x,
        page_height - margin_top - margin_bottom,
        id="body",
        leftPadding=0,
        rightPadding=0,
        topPadding=0,
        bottomPadding=0,
    )

    def decorate(canvas, document):
        canvas.saveState()
        canvas.setFont("ReportBody", 8)
        canvas.setFillColor(colors.HexColor("#666666"))
        canvas.drawString(margin_x, margin_bottom / 2, "无人机定位与板端算力预研报告")
        canvas.drawRightString(page_width - margin_x, margin_bottom / 2, f"第 {document.page} 页")
        canvas.restoreState()

    document = BaseDocTemplate(
        str(output),
        pagesize=A4,
        leftMargin=margin_x,
        rightMargin=margin_x,
        topMargin=margin_top,
        bottomMargin=margin_bottom,
        title="无人机定位与板端算力预研报告",
    )
    document.addPageTemplates([PageTemplate(id="body", frames=[frame], onPage=decorate)])

    available = page_width - 2 * margin_x

    def make_table(headers, rows, aligns, caption=None):
        size = 7.2 if len(headers) >= 9 else 8
        leading = size + 3
        local_cells = {}
        local_headers = {}
        for align, value in align_map.items():
            local_cells[align] = ParagraphStyle(
                f"cell-{align}-{size}",
                parent=body,
                fontSize=size,
                leading=leading,
                alignment=value,
                spaceAfter=0,
            )
            local_headers[align] = ParagraphStyle(
                f"head-{align}-{size}",
                parent=body,
                fontName="ReportBold",
                fontSize=size,
                leading=leading,
                alignment=value,
                spaceAfter=0,
                textColor=colors.white,
            )
        offset = 1 if caption is not None else 0
        data = []
        if caption is not None:
            data.append(
                [Paragraph(_pdf_text(caption), table_caption_cell)]
                + [""] * (len(headers) - 1)
            )
        data.append(
            [
                Paragraph(_pdf_text(header), local_headers[aligns[index]])
                for index, header in enumerate(headers)
            ]
        )
        for row in rows:
            data.append(
                [
                    Paragraph(_pdf_text(cell), local_cells[aligns[index]])
                    for index, cell in enumerate(row)
                ]
            )
        weights = []
        for index, header in enumerate(headers):
            units = sorted(
                [_text_units(header)] + [_text_units(row[index]) for row in rows]
            )
            floor = 6.5 if aligns[index] == "r" else 4.0
            weights.append(max(floor, min(units[int(len(units) * 0.9)], 40)))
        if len(headers) >= 9:
            weights[0] = min(weights[0], 26)
        total = sum(weights)
        widths = [available * weight / total for weight in weights]
        flow = Table(data, colWidths=widths, repeatRows=offset + 1, hAlign="LEFT")
        padding = 2 if len(headers) >= 9 else 4
        rules = [
            ("BACKGROUND", (0, offset), (-1, offset), colors.HexColor("#404040")),
            ("GRID", (0, offset), (-1, -1), 0.4, colors.HexColor("#D9D9D9")),
            ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
            ("TOPPADDING", (0, 0), (-1, -1), 4),
            ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
            ("LEFTPADDING", (0, 0), (-1, -1), padding),
            ("RIGHTPADDING", (0, 0), (-1, -1), padding),
            (
                "ROWBACKGROUNDS",
                (0, offset + 1),
                (-1, -1),
                [colors.white, colors.HexColor("#F2F2F2")],
            ),
        ]
        if caption is not None:
            rules += [
                ("SPAN", (0, 0), (-1, 0)),
                ("BACKGROUND", (0, 0), (-1, 0), colors.white),
                ("TOPPADDING", (0, 0), (-1, 0), 0),
                ("LEFTPADDING", (0, 0), (-1, 0), 0),
            ]
        flow.setStyle(TableStyle(rules))
        return flow

    story = []
    first_heading = True
    index = 0
    while index < len(blocks):
        block = blocks[index]
        following = blocks[index + 1] if index + 1 < len(blocks) else None
        kind = block[0]
        if (
            kind == "h2"
            and following is not None
            and following[0] == "table"
        ):
            _kind, caption_text, headers, rows, aligns = following
            if len(rows) <= 14:
                story.append(
                    KeepTogether(
                        [
                            Paragraph(_pdf_text(block[1]), heading2),
                            Paragraph(_pdf_text(caption_text), table_caption_style),
                            make_table(headers, rows, aligns),
                        ]
                    )
                )
            else:
                story.append(Paragraph(_pdf_text(block[1]), heading2_plain))
                story.append(make_table(headers, rows, aligns, caption=caption_text))
            index += 2
            continue
        if kind == "h1":
            style = title_style if first_heading else heading1
            first_heading = False
            story.append(Paragraph(_pdf_text(block[1]), style))
        elif kind == "h2":
            story.append(Paragraph(_pdf_text(block[1]), heading2))
        elif kind == "p":
            story.append(Paragraph(_pdf_text(block[1]), body))
        elif kind == "code":
            for line in block[1].splitlines() or [""]:
                story.append(
                    Paragraph(_pdf_text(line).replace(" ", "&nbsp;") or "&nbsp;", code_style)
                )
        elif kind == "figure":
            _kind, caption_text, path = block
            image = PILImage.open(path)
            width = available
            height = width * image.height / image.width
            if height > 16.5 * cm:
                height = 16.5 * cm
                width = height * image.width / image.height
            story.append(
                KeepTogether(
                    [
                        Image(str(path), width=width, height=height),
                        Paragraph(_pdf_text(caption_text), figure_caption_style),
                    ]
                )
            )
        elif kind == "table":
            _kind, caption_text, headers, rows, aligns = block
            if not rows:
                index += 1
                continue
            caption_flow = Paragraph(_pdf_text(caption_text), table_caption_style)
            table_flow = make_table(headers, rows, aligns)
            if len(rows) <= 14:
                story.append(KeepTogether([caption_flow, table_flow]))
            else:
                story.append(make_table(headers, rows, aligns, caption=caption_text))
        index += 1
    document.build(story)
    return output


# ---------------------------------------------------------------- 命令


def default_root() -> Path:
    return Path(__file__).resolve().parents[1]


def run_check(root: Path) -> int:
    problems = []
    try:
        scenarios = load_scenarios(root / "simulation" / "research" / "scenarios.json")
        print(f"A 场景：{len(scenarios.profiles)} 个配置，{len(scenarios.robots)} 个占位体")
    except MissingData as error:
        problems.append(str(error))
    try:
        board = load_board(root)
        print(
            f"B 板端：{board.directory.name}，{len(board.profiles)} 组测量，"
            f"配置 {'、'.join(profile.name for profile in board.profiles)}"
        )
        if board.missing:
            problems.append("板端配置尚未完成：" + ", ".join(board.missing))
    except MissingData as error:
        problems.append(str(error))
    try:
        paths, origin = localization_paths(root)
        localization = normalize_localization(paths)
        print(f"C 定位：{len(paths)} 个文件（来源 {origin}），{len(localization.records)} 条记录")
        if localization.key_map:
            print("字段映射：" + json.dumps(localization.key_map, ensure_ascii=False))
    except MissingData as error:
        problems.append(str(error))
    try:
        board_localization = load_board_localization(root)
        print(
            f"板端完整图定位：{board_localization.directory.name}（来源 {board_localization.origin}），"
            f"{len(board_localization.runs)} 组运行，"
            f"配置 {'、'.join(run.name for run in board_localization.runs)}"
        )
    except MissingData as error:
        problems.append(str(error))
    try:
        ab = load_localization_ab(root)
        paced = "、".join(
            f"{pair.label} {fmt(pair.loop('baseline', 'wall_s'), 2)}→"
            f"{fmt(pair.loop('new', 'wall_s'), 2)} s"
            for pair in ab.paced_pairs()
        )
        print(
            f"板端定位 A/B：{ab.directory.name}（来源 {ab.origin}），"
            f"{len(ab.pairs)} 组配置；定频 {paced}；同模式指纹一致 "
            f"{all(pair.same_fingerprints() for pair in ab.pairs.values())}；"
            f"跨模式输入指纹不同 {ab.mode_fingerprints_differ()}"
        )
    except MissingData as error:
        problems.append(str(error))
    try:
        npu = load_npu(root)
        print(
            f"NPU 视觉推理：{npu.directory.name}（来源 {npu.origin}），"
            f"BF16 验证帧 {len(npu.bf16_frames)}，INT8 验证帧 {len(npu.int8_frames)}，"
            f"BF16 有检测帧 {npu.detected_frames('bf16')}，INT8 有检测帧 {npu.detected_frames('int8')}"
        )
    except MissingData as error:
        problems.append(str(error))
    try:
        optimization = load_npu_optimization(root)
        adopted = optimization.adopted()
        control = optimization.batch("f32-direct")
        print(
            f"NPU 输入路径优化：批次 {optimization.stamp}（来源 {optimization.origin}），"
            f"基线 {fmt(NpuEvidence.end_to_end_hz(adopted.report('bf16')), 2)} Hz、"
            f"候选 {fmt(NpuEvidence.end_to_end_hz(adopted.report('bf16in')), 2)} Hz，"
            f"逐帧检测数相同 {adopted.frames_match()}，"
            f"输出逐位一致 {optimization.frames_bitwise_identical()}，"
            f"同 runner 控制 {control.name if control else '—'}"
        )
    except MissingData as error:
        problems.append(str(error))
    try:
        uint8 = load_json_source(root, NPU_UINT8_EVIDENCE, "板端 NPU uint8 原始输入证据")
        print(
            f"NPU uint8 原始输入：solo {len(uint8.get('solo_200_10', {}).get('runs') or [])} 组、"
            f"并发 {len(uint8.get('coexistence', {}).get('runs') or [])} 组，"
            f"输出逐位一致 {bool((uint8.get('equivalence') or {}).get('all_output_bins_equal'))}"
        )
    except MissingData as error:
        problems.append(str(error))
    try:
        sah = load_json_source(root, SAH_EVIDENCE, "离线 SAH 重建 BVH 证据")
        manifests = load_sah_manifests(root)
        coexist = sah.get("board_coexistence") or {}
        print(
            f"离线 SAH：baseline 定位 "
            f"{fmt((coexist.get('baseline') or {}).get('ticks_per_second'), 2)} Hz、"
            f"SAH 定位 {fmt((coexist.get('candidate') or {}).get('ticks_per_second'), 2)} Hz，"
            f"清单 {len(manifests)} 份，10 ms 达标 {bool(coexist.get('deadline_10ms_met'))}"
        )
    except MissingData as error:
        problems.append(str(error))
    try:
        health = load_board_health(root)
        print(
            f"板端健康复核：{health.directory.name}，入库原始文件 {len(health.sources)} 份，"
            f"网络可达 {health.network_reachable()}，SSH banner 收到 {health.ssh_banner_received()}，"
            f"已认证 {health.ssh_authenticated()}，可复测 {health.retest_possible()}，"
            f"根因已知 {health.root_cause_known()}"
        )
    except MissingData as error:
        problems.append(str(error))
    try:
        detector_sources = load_detector_tests(root)
        print(f"NPU 检测库 CTest：入库 {len(detector_sources)} 份记录，3 / 3 通过")
    except MissingData as error:
        problems.append(str(error))
    try:
        vision_counts = load_vision_tests(root)
        print(
            "集成阶段 CTest："
            + "、".join(f"{label} {count} / {count}" for label, count in vision_counts.items())
        )
    except MissingData as error:
        problems.append(str(error))
    try:
        cross_build = load_cross_build(root)
        print(
            f"RV 主程序交叉构建：{cross_build['bytes']} B，"
            f"SHA-256 {cross_build['sha256'][:16]}，解释器 {CROSS_BUILD_RUNNER_INTERPRETER}"
        )
    except MissingData as error:
        problems.append(str(error))
    for label, relative, size, digest in (
        ("NPU 优化证据", NPU_OPT_EVIDENCE, NPU_OPT_EVIDENCE_BYTES, NPU_OPT_EVIDENCE_SHA256),
        ("NPU 优化说明", NPU_OPT_FINDINGS, NPU_OPT_FINDINGS_BYTES, NPU_OPT_FINDINGS_SHA256),
    ):
        try:
            verify_text_source(root / relative, label, size, digest)
            print(f"{label}：{size} B，LF 归一化 SHA-256 与交付基线一致")
        except MissingData as error:
            problems.append(str(error))
    if problems:
        print("缺少数据：")
        for problem in problems:
            print("  - " + problem)
        return 2
    print("数据齐备")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["check", "sync", "figures", "markdown", "pdf", "all"])
    parser.add_argument("--repo-root", type=Path, default=default_root())
    parser.add_argument("--out-dir", type=Path, default=None)
    args = parser.parse_args()
    root = args.repo_root.resolve()
    out_dir = (args.out_dir or (root / "docs" / "research-20261023")).resolve()
    figure_dir = out_dir / "figures"
    if args.command == "check":
        return run_check(root)
    if args.command == "sync":
        return sync_inputs(root)
    data = collect(root)
    if args.command in ("figures", "all"):
        for path in build_figures(data, figure_dir):
            print(f"图表：{path}")
    blocks = build_blocks(data, figure_dir)
    if args.command in ("markdown", "all"):
        out_dir.mkdir(parents=True, exist_ok=True)
        write_text_lf(out_dir / "report.md", to_markdown(blocks))
        print(f"Markdown：{out_dir / 'report.md'}")
    if args.command in ("pdf", "all"):
        out_dir.mkdir(parents=True, exist_ok=True)
        to_pdf(blocks, out_dir / "report.pdf")
        print(f"PDF：{out_dir / 'report.pdf'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
