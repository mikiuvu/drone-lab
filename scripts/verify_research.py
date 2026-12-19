"""@file verify_research.py
@brief 串联离线研究单元测试、研究运行器、报告生成与审计脚本。
@note 仅覆盖离线研究链路（不包含真机/WSL/Nano 交叉编译，板端构建请使用 scripts/build_onboard.py）；
      会更新研究结果、图表、总览和 docs/research/verification.json，不是只读检查。
"""

import hashlib
import json
import os
from pathlib import Path
import subprocess
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]
PYTHON = ROOT / ".venv" / "Scripts" / "python.exe"


def main():
    """@brief 按顺序运行检查并保存退出码、输出末尾与源码/产物摘要。
    @note 每条命令限时 180 s；非零退出先保存失败记录再结束，成功后写入离线检查状态。
    """
    result = {
        "verified_utc": datetime.now(timezone.utc).isoformat(),
        "scope": "Offline research tests and report generation",
        "checks": [],
        "hardware_verified": False,
    }
    commands = [
        [
            "-m", "pytest", "-q", "-p", "no:cacheprovider",
            "tests/test_research_report.py",
            "tests/test_research_runner.py",
            "tests/test_compute_research.py",
            "tests/test_integration_research.py",
            "tests/test_control_policy.py",
            "tests/test_uncertainty.py",
        ],
        ["scripts/run_research.py"],
        ["scripts/build_research_report.py"],
        ["scripts/audit_research.py"],
    ]
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    for args in commands:
        process = subprocess.run(
            [str(PYTHON)] + args, cwd=ROOT, capture_output=True, env=env, timeout=180
        )
        output = (
            (process.stdout + process.stderr)
            .decode("utf-8", "replace")
            .replace(chr(0), "")
        )
        result["checks"].append(
            {
                "command": args,
                "exit_code": process.returncode,
                "output": output[-16000:],
            }
        )
        if process.returncode:
            result["status"] = "failed"
            (ROOT / "docs" / "research" / "verification.json").write_text(
                json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            raise SystemExit("Check failed: " + " ".join(args))
        print("PASS " + " ".join(args), flush=True)
    paths = [
        *list((ROOT / "research").glob("*.py")),
    ]
    result["sha256"] = {
        p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in paths
    }
    result["status"] = "passed_offline_checks"
    (ROOT / "docs" / "research" / "verification.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
    )


if __name__ == "__main__":
    main()
