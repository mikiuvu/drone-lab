"""@file convert_npu_armor.py
@brief 把固定 commit 的上游装甲 ONNX 转换为 LicheeRV Nano（cv181x）可用的 cvimodel。
@note 使用官方 TPU-MLIR；转换在 WSL 的 tpu-mlir venv 中执行，输入文件按 SHA256 校验。
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import textwrap
from datetime import datetime, timezone
import urllib.request
import uuid

ROOT = Path(__file__).resolve().parents[1]
DISTRO = "Ubuntu-22.04"

UPSTREAM_COMMIT = "ccb5dfe09696edeea445ffb8f99adaa7c383ec3a"
UPSTREAM_RAW = f"https://raw.githubusercontent.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models/{UPSTREAM_COMMIT}"
ONNX_NAME = "Infantry-v8n-fp16-20260726-D1.8w-B16.onnx"
ONNX_URL = f"{UPSTREAM_RAW}/%E6%89%80%E6%9C%89%E6%A8%A1%E5%9E%8B/onnx/{ONNX_NAME}"
ONNX_SHA256 = "8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e"
VIDEO_NAME = "armor_plates.mp4"
VIDEO_URL = f"{UPSTREAM_RAW}/%E6%B5%8B%E8%AF%95%E8%A7%86%E9%A2%91/%E8%A3%85%E7%94%B2%E6%9D%BF.mp4"
VIDEO_SHA256 = "a1e2f8ba8aeed2843bd5e6b6aa6f75aab7089eb061dc8baf0eee2c904c4e8c1d"

QUANTIZE_TABLE = """# op_name   quantize_mode
/model.22/Sigmoid_output_0_Sigmoid BF16
/model.22/Sigmoid_1_output_0_Sigmoid BF16
/model.22/Concat_output_0_Concat BF16
/model.22/Concat_1_output_0_Concat BF16
/model.22/Concat_2_output_0_Concat BF16
graph_output_cast_0_Concat BF16
"""

VALID_VARIANTS = ("bf16", "bf16in", "int8", "int8q")
MODEL_NAMES = {
    "bf16": "infantry_v8n_cv181x_BF16.cvimodel",
    "bf16in": "infantry_v8n_cv181x_BF16_quantinput.cvimodel",
    "int8": "infantry_v8n_cv181x_INT8.cvimodel",
    "int8q": "infantry_v8n_cv181x_INT8_qtable.cvimodel",
}


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def utc_iso(timestamp=None):
    value = datetime.now(timezone.utc) if timestamp is None else timestamp
    return value.astimezone(timezone.utc).isoformat().replace("+00:00", "Z")


def write_json_atomic(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(
        json.dumps(value, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    os.replace(temporary, path)


def fetch(url, path, expected):
    if path.is_file() and sha256_file(path) == expected:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    request = urllib.request.Request(url, headers={"User-Agent": "codex-npu-convert/1.0"})
    with urllib.request.urlopen(request, timeout=600) as response:
        path.write_bytes(response.read())
    digest = sha256_file(path)
    if digest != expected:
        raise RuntimeError(f"{path.name} SHA256 mismatch: {digest}")


def wsl(*args, check=True):
    return subprocess.run(["wsl", "-d", DISTRO, "--exec", *map(str, args)],
                          check=check, capture_output=True)


def to_wsl(path):
    return wsl("wslpath", "-a", str(path)).stdout.decode("utf-8").strip()


def resolve_venv_python(requested):
    """把 ~ 展开为 WSL 用户主目录下的绝对路径，避免 --exec 下不展开波浪号。"""
    if requested.startswith("/"):
        return requested
    result = subprocess.run(
        ["wsl", "-d", DISTRO, "--exec", "python3", "-c",
         "import os,sys;print(os.path.expanduser(sys.argv[1]))", requested],
        check=True, capture_output=True)
    return result.stdout.decode("utf-8").strip()


def decode_output(data):
    return data.decode("utf-8", "replace")


def run_tool(venv_python, tool, work, arguments):
    argv = ["wsl", "-d", DISTRO, "--cd", work, "--exec", venv_python, tool, *map(str, arguments)]
    result = subprocess.run(argv, capture_output=True)
    stdout = decode_output(result.stdout)
    stderr = decode_output(result.stderr)
    record = {
        "argv": argv,
        "workdir": work,
        "exit_code": result.returncode,
        "stdout_bytes": len(result.stdout),
        "stdout_sha256": hashlib.sha256(result.stdout).hexdigest(),
        "stdout_tail": stdout[-4000:],
        "stderr_bytes": len(result.stderr),
        "stderr_sha256": hashlib.sha256(result.stderr).hexdigest(),
        "stderr_tail": stderr[-4000:],
    }
    if result.returncode != 0:
        error = RuntimeError(stdout[-4000:] + stderr[-4000:])
        error.record = record
        raise error
    return record


def artifact_record(path, expected_sha256=None):
    digest = sha256_file(path)
    if expected_sha256 is not None and digest != expected_sha256:
        raise RuntimeError(f"{path.name} SHA256 mismatch: {digest}")
    stat = path.stat()
    return {
        "path": str(path),
        "bytes": stat.st_size,
        "sha256": digest,
        "mtime_utc": utc_iso(datetime.fromtimestamp(stat.st_mtime, timezone.utc)),
        "mtime_epoch_s": stat.st_mtime,
    }


def parse_variants(raw):
    variants = [item.strip() for item in raw.split(",") if item.strip()]
    if not variants:
        raise ValueError("variants must contain at least one value")
    unknown = [item for item in variants if item not in VALID_VARIANTS]
    if unknown:
        raise ValueError(
            f"unknown variant(s) {', '.join(unknown)}; expected {', '.join(VALID_VARIANTS)}"
        )
    if len(set(variants)) != len(variants):
        raise ValueError("variants must not contain duplicates")
    return variants


def variant_build_plan(work_dir, variant, strategy):
    model = MODEL_NAMES[variant]
    if strategy == 0:
        variant_dir = work_dir / "quantinput" if variant == "bf16in" else work_dir
    else:
        variant_dir = work_dir / f"strategy{strategy}"
        variant_dir = variant_dir / ("quantinput" if variant == "bf16in" else variant)
        model = model.removesuffix(".cvimodel") + f"_strategy{strategy}.cvimodel"
    return {"dir": variant_dir, "model": model}


def append_strategy_argument(arguments, strategy):
    result = list(arguments)
    if strategy != 0:
        result.extend(["--shape_secs_search_strategy", str(strategy)])
    return result


def prepare_variant_sources(work_dir, variant_dir, variant, strategy, mlir, cali_table):
    if variant_dir == work_dir:
        return
    variant_dir.mkdir(parents=True, exist_ok=True)
    names = [mlir, "infantry_v8n_top_f32_all_weight.npz"]
    if variant.startswith("int8"):
        names.append(cali_table)
    if variant == "int8q":
        names.append("int8_head_bf16_qtable.txt")
    for name in names:
        shutil.copy2(work_dir / name, variant_dir / name)


def probe_toolchain(venv_python):
    probe_code = textwrap.dedent(
        """
        import hashlib
        import importlib.metadata as metadata
        import json
        import os
        import sys
        from pathlib import Path
        import tpu_mlir.entry as entry

        tools = ["model_transform", "run_calibration", "model_deploy"]
        bin_dir = Path(sys.executable).parent
        entrypoints = {}
        for name in tools:
            path = bin_dir / name
            if not path.is_file():
                raise SystemExit(f"missing tool entrypoint: {path}")
            entrypoints[name] = {
                "path": str(path),
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "identity_scope": "console wrapper",
            }
        package_root = Path(entry.__file__).resolve().parent
        implementations = {}
        for name, relative in {
            "model_transform": "python/tools/model_transform.py",
            "run_calibration": "python/tools/run_calibration.py",
            "model_deploy": "python/tools/model_deploy.py",
        }.items():
            path = package_root / relative
            if not path.is_file():
                raise SystemExit(f"missing implementation: {path}")
            implementations[name] = {
                "path": str(path),
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            }
        compiler_executables = {}
        compiler_dir = package_root / "bin"
        for path in sorted(compiler_dir.iterdir()):
            if path.is_file() and os.access(path, os.X_OK):
                compiler_executables[path.name] = {
                    "path": str(path),
                    "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                }
        packages = []
        for distribution in metadata.distributions():
            name = distribution.metadata.get("Name", "")
            if "tpu" in name.lower() and "mlir" in name.lower():
                packages.append({"name": name, "version": distribution.version})
        print(json.dumps({
            "python": {
                "path": __import__("sys").executable,
                "sha256": hashlib.sha256(Path(__import__("sys").executable).read_bytes()).hexdigest(),
            },
            "packages": packages,
            "entrypoints": entrypoints,
            "entry_module": {
                "path": str(Path(entry.__file__).resolve()),
                "sha256": hashlib.sha256(Path(entry.__file__).resolve().read_bytes()).hexdigest(),
            },
            "implementations": implementations,
            "compiler_executables": compiler_executables,
        }, ensure_ascii=False, sort_keys=True))
        """
    )
    argv = ["wsl", "-d", DISTRO, "--exec", venv_python, "-c", probe_code]
    result = subprocess.run(argv, capture_output=True)
    record = {
        "argv": argv,
        "exit_code": result.returncode,
        "stdout": decode_output(result.stdout),
        "stderr": decode_output(result.stderr),
    }
    if result.returncode != 0:
        error = RuntimeError(record["stdout"] + record["stderr"])
        error.record = record
        raise error
    info = json.loads(record["stdout"])
    version_argv = [
        "wsl", "-d", DISTRO, "--exec", venv_python,
        info["entrypoints"]["model_deploy"]["path"],
        "--version",
    ]
    version_result = subprocess.run(version_argv, capture_output=True)
    version_record = {
        "argv": version_argv,
        "exit_code": version_result.returncode,
        "stdout": decode_output(version_result.stdout),
        "stderr": decode_output(version_result.stderr),
    }
    if version_result.returncode != 0:
        error = RuntimeError(version_record["stdout"] + version_record["stderr"])
        error.record = version_record
        raise error
    info["probe"] = record
    info["model_deploy_version"] = version_record
    info["project_scripts"] = {
        "converter": artifact_record(Path(__file__).resolve()),
        "dataset": artifact_record(ROOT / "scripts" / "npu_armor_datasets.py"),
    }
    return info


def deployment_artifacts(variant_dir, model_path):
    candidates = {model_path}
    for pattern in (
        "*.mlir", "*weight*.npz", "*layer_group*.json", "_weight_map.csv",
        "ref_files.json", "*cmdbuf*",
    ):
        candidates.update(path for path in variant_dir.glob(pattern) if path.is_file())
    build_dir = model_path.with_suffix("")
    if build_dir.is_dir():
        candidates.update(path for path in build_dir.rglob("*") if path.is_file())
    records = []
    for item in sorted(candidates):
        record = artifact_record(item)
        record["relative_path"] = str(item.relative_to(variant_dir))
        lower = item.name.lower()
        if lower.endswith(".cvimodel"):
            role = "model"
        elif "tpu" in lower and lower.endswith(".mlir"):
            role = "tpu_mlir"
        elif "weight" in lower and lower.endswith(".npz"):
            role = "top_weights" if "top" in lower else "tpu_weights"
        elif "layer_group" in lower:
            role = "layer_group"
        elif "cmdbuf" in lower:
            role = "cmdbuf"
        elif lower.endswith(".mlir"):
            role = "mlir"
        else:
            role = "support"
        record["role"] = role
        records.append(record)
    return records


def git_identity():
    argv = ["git", "-C", str(ROOT), "rev-parse", "HEAD"]
    result = subprocess.run(argv, capture_output=True)
    record = {
        "argv": argv,
        "exit_code": result.returncode,
        "stdout": decode_output(result.stdout).strip(),
        "stderr": decode_output(result.stderr).strip(),
    }
    if result.returncode != 0:
        error = RuntimeError("cannot resolve repository HEAD")
        error.record = record
        raise error
    return {"commit": record["stdout"], "probe": record}


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="backslashreplace")
    sys.stderr.reconfigure(encoding="utf-8", errors="backslashreplace")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--venv-python", default="~/tpumlir-venv/bin/python")
    parser.add_argument("--download-dir", type=Path, default=ROOT / "build/downloads/npu-models")
    parser.add_argument("--work-dir", type=Path, default=ROOT / "build/npu-handoff/tpumlir")
    parser.add_argument("--variants", default="bf16",
                        help="默认只产出 BF16；bf16in 为 native bf16 输入候选，"
                             "INT8 与 int8q 为研究选项，均需显式指定")
    parser.add_argument("--shape-secs-search-strategy", type=int, choices=(0, 1, 2), default=0,
                        help="model_deploy 层组搜索策略；0 保持默认命令，非 0 在独立 strategy 目录构建")
    args = parser.parse_args()
    try:
        variants = parse_variants(args.variants)
    except ValueError as error:
        parser.error(str(error))

    strategy = args.shape_secs_search_strategy
    effective_work_dir = (
        args.work_dir if strategy == 0 else args.work_dir / f"strategy{strategy}"
    )
    effective_work_dir.mkdir(parents=True, exist_ok=True)
    run_id = uuid.uuid4().hex
    started_at_utc = utc_iso()
    report_path = effective_work_dir / "conversion-report.json"
    status_path = effective_work_dir / "conversion-status.json"
    status = {
        "run_id": run_id,
        "status": "running",
        "started_at_utc": started_at_utc,
        "report_path": str(report_path),
        "variants": variants,
        "shape_secs_search_strategy": strategy,
        "effective_work_dir": str(effective_work_dir),
    }
    write_json_atomic(status_path, status)
    steps = []
    current_step = "initialize"
    try:
        source_identity = {
            "git": git_identity(),
            "converter": artifact_record(Path(__file__).resolve()),
            "dataset": artifact_record(ROOT / "scripts" / "npu_armor_datasets.py"),
        }
        status["source_identity"] = source_identity
        write_json_atomic(status_path, status)

        current_step = "fetch_inputs"
        onnx = args.download_dir / ONNX_NAME
        video = args.download_dir / VIDEO_NAME
        fetch(ONNX_URL, onnx, ONNX_SHA256)
        fetch(VIDEO_URL, video, VIDEO_SHA256)

        current_step = "probe_toolchain"
        venv_python = resolve_venv_python(args.venv_python)
        venv_bin = venv_python.rsplit("/", 1)[0]
        toolchain = probe_toolchain(venv_python)
        status["toolchain"] = toolchain
        write_json_atomic(status_path, status)

        current_step = "prepare_workdir"
        work = to_wsl(effective_work_dir)
        (effective_work_dir / "int8_head_bf16_qtable.txt").write_text(
            QUANTIZE_TABLE, encoding="utf-8"
        )

        current_step = "datasets"
        print("=== datasets ===")
        steps.append(run_tool(
            venv_python, to_wsl(ROOT / "scripts/npu_armor_datasets.py"), work,
            ["--repo-root", to_wsl(ROOT), "--video", to_wsl(video),
             "--onnx", to_wsl(onnx), "--work-dir", work]))

        mlir = "infantry_v8n.mlir"
        cali_table = "infantry_v8n_cv181x_cali_table"

        current_step = "model_transform"
        print("=== model_transform ===")
        steps.append(run_tool(venv_python, f"{venv_bin}/model_transform", work, [
            "--model_name", "infantry_v8n", "--model_def", to_wsl(onnx),
            "--input_shapes", "[[1,3,480,640]]", "--input_types", "float32",
            "--mlir", mlir]))

        if any(item.startswith("int8") for item in variants):
            current_step = "run_calibration"
            print("=== run_calibration ===")
            steps.append(run_tool(venv_python, f"{venv_bin}/run_calibration", work, [
                mlir, "--dataset", "calibration", "--input_num", "64",
                "--chip", "cv181x", "--cali_method", "kl", "-o", cali_table]))

        outputs = {}
        for variant in variants:
            current_step = f"model_deploy:{variant}"
            print(f"=== model_deploy {variant} ===")
            plan = variant_build_plan(args.work_dir, variant, strategy)
            variant_dir = plan["dir"]
            prepare_variant_sources(
                effective_work_dir, variant_dir, variant, strategy, mlir, cali_table
            )
            variant_work = to_wsl(variant_dir)
            if variant == "bf16":
                arguments = ["--mlir", mlir, "--chip", "cv181x",
                             "--quantize", "BF16", "--model", plan["model"]]
            elif variant == "bf16in":
                # native bf16 输入：去掉图首 f32→bf16 cast，由调用方按截断规则直接给出 bf16。
                # 单独目录构建，避免与 bf16 的中间文件、layer group 缓存互相影响。
                arguments = ["--mlir", mlir, "--chip", "cv181x",
                             "--quantize", "BF16", "--quant_input", "--model", plan["model"]]
            elif variant == "int8":
                arguments = ["--mlir", mlir, "--chip", "cv181x", "--quantize", "INT8",
                             "--calibration_table", cali_table, "--model", plan["model"]]
            elif variant == "int8q":
                arguments = ["--mlir", mlir, "--chip", "cv181x", "--quantize", "INT8",
                             "--calibration_table", cali_table,
                             "--quantize_table", "int8_head_bf16_qtable.txt",
                             "--model", plan["model"]]
            arguments = append_strategy_argument(arguments, strategy)
            deploy_step = run_tool(
                venv_python, f"{venv_bin}/model_deploy", variant_work, arguments
            )
            steps.append(deploy_step)

            path = variant_dir / plan["model"]
            output = artifact_record(path)
            output["effective_dir"] = str(variant_dir)
            output["shape_secs_search_strategy"] = strategy
            output["deploy"] = {
                "argv": deploy_step["argv"],
                "exit_code": deploy_step["exit_code"],
                "strategy_argument_present": strategy != 0,
            }
            output["build_artifacts"] = deployment_artifacts(variant_dir, path)
            outputs[variant] = output

        top_artifacts = {
            "mlir": artifact_record(effective_work_dir / mlir),
            "weights": artifact_record(effective_work_dir / "infantry_v8n_top_f32_all_weight.npz"),
        }
        if (effective_work_dir / cali_table).is_file():
            top_artifacts["calibration_table"] = artifact_record(
                effective_work_dir / cali_table
            )

        report = {"upstream_commit": UPSTREAM_COMMIT, "onnx": {"path": str(onnx),
                  "sha256": ONNX_SHA256}, "video": {"path": str(video), "sha256": VIDEO_SHA256},
                  "variants": outputs,
                  "shape_secs_search_strategy": strategy,
                  "effective_work_dir": str(effective_work_dir),
                  "run_id": run_id,
                  "status": "succeeded",
                  "started_at_utc": started_at_utc,
                  "generated_at_utc": utc_iso(),
                  "generated_at_epoch_s": datetime.now(timezone.utc).timestamp(),
                  "source_identity": source_identity,
                  "toolchain": toolchain,
                  "source_artifacts": top_artifacts,
                  "steps": steps}
        write_json_atomic(report_path, report)
        print(json.dumps(report, indent=2, ensure_ascii=True))
        status.update({
            "status": "succeeded",
            "completed_at_utc": utc_iso(),
            "completed_at_epoch_s": datetime.now(timezone.utc).timestamp(),
        })
        write_json_atomic(status_path, status)
    except Exception as error:
        failure_step = getattr(error, "record", None)
        if failure_step is not None:
            steps.append(failure_step)
        status.update({
            "status": "failed",
            "failed_at_utc": utc_iso(),
            "failed_at_epoch_s": datetime.now(timezone.utc).timestamp(),
            "failed_step": current_step,
            "error": {
                "type": type(error).__name__,
                "message": str(error)[-8000:],
            },
            "steps": steps,
        })
        write_json_atomic(status_path, status)
        raise


if __name__ == "__main__":
    main()
