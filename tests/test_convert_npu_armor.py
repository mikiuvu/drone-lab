"""NPU 模型转换的策略参数、目录隔离和失败传播回归。"""

import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "convert_npu_armor.py"
SPEC = importlib.util.spec_from_file_location("convert_npu_armor", SCRIPT)
CONVERT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CONVERT)


class VariantValidationTests(unittest.TestCase):
    def test_variant_list_rejects_unknown_duplicate_and_empty_values(self):
        with self.assertRaisesRegex(ValueError, "unknown variant"):
            CONVERT.parse_variants("bf16,other")
        with self.assertRaisesRegex(ValueError, "duplicates"):
            CONVERT.parse_variants("bf16,bf16")
        with self.assertRaisesRegex(ValueError, "at least one"):
            CONVERT.parse_variants(" , ")

    def test_invalid_cli_fails_before_creating_download_or_work_directories(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            download = root / "download"
            work = root / "work"
            result = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT),
                    "--variants",
                    "invalid",
                    "--download-dir",
                    str(download),
                    "--work-dir",
                    str(work),
                ],
                capture_output=True,
                text=True,
                encoding="utf-8",
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("unknown variant", result.stderr)
            self.assertFalse(download.exists())
            self.assertFalse(work.exists())

    def test_invalid_strategy_fails_before_creating_directories(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            download = root / "download"
            work = root / "work"
            result = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT),
                    "--shape-secs-search-strategy",
                    "3",
                    "--download-dir",
                    str(download),
                    "--work-dir",
                    str(work),
                ],
                capture_output=True,
                text=True,
                encoding="utf-8",
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("invalid choice", result.stderr)
            self.assertFalse(download.exists())
            self.assertFalse(work.exists())


class BuildPlanTests(unittest.TestCase):
    def test_strategy_zero_preserves_existing_directories_and_names(self):
        root = Path("work")
        self.assertEqual(CONVERT.variant_build_plan(root, "bf16", 0), {
            "dir": root,
            "model": "infantry_v8n_cv181x_BF16.cvimodel",
        })
        self.assertEqual(CONVERT.variant_build_plan(root, "bf16in", 0), {
            "dir": root / "quantinput",
            "model": "infantry_v8n_cv181x_BF16_quantinput.cvimodel",
        })

    def test_nonzero_strategy_uses_isolated_directory_and_distinct_model(self):
        root = Path("work")
        self.assertEqual(CONVERT.variant_build_plan(root, "bf16in", 1), {
            "dir": root / "strategy1" / "quantinput",
            "model": "infantry_v8n_cv181x_BF16_quantinput_strategy1.cvimodel",
        })
        self.assertNotEqual(
            CONVERT.variant_build_plan(root, "bf16in", 2)["dir"],
            CONVERT.variant_build_plan(root, "bf16in", 1)["dir"],
        )

    def test_strategy_argument_is_omitted_for_zero_and_exact_for_nonzero(self):
        base = ["--mlir", "model.mlir", "--model", "model.cvimodel"]
        self.assertEqual(CONVERT.append_strategy_argument(base, 0), base)
        self.assertEqual(
            CONVERT.append_strategy_argument(base, 1),
            base + ["--shape_secs_search_strategy", "1"],
        )

    def test_deployment_artifacts_distinguish_top_and_tpu_weights(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            model = root / "model.cvimodel"
            top_weights = root / "infantry_v8n_top_f32_all_weight.npz"
            tpu_weights = root / "infantry_v8n_tpu_addressed_cv181x_bf16_weight.npz"
            for path in (model, top_weights, tpu_weights):
                path.write_bytes(path.name.encode("utf-8"))

            records = CONVERT.deployment_artifacts(root, model)
            by_path = {record["relative_path"]: record for record in records}

            self.assertEqual(len(records), 3)
            self.assertEqual(by_path[model.name]["role"], "model")
            self.assertEqual(by_path[top_weights.name]["role"], "top_weights")
            self.assertEqual(by_path[tpu_weights.name]["role"], "tpu_weights")
            for record in records:
                self.assertTrue(
                    {
                        "path",
                        "bytes",
                        "sha256",
                        "mtime_utc",
                        "mtime_epoch_s",
                        "relative_path",
                        "role",
                    }.issubset(record)
                )


class ToolExecutionTests(unittest.TestCase):
    def test_tool_failure_preserves_exit_and_command_evidence(self):
        completed = subprocess.CompletedProcess(
            args=["wsl"],
            returncode=7,
            stdout=b"partial stdout",
            stderr=b"partial stderr",
        )
        with mock.patch.object(CONVERT.subprocess, "run", return_value=completed):
            with self.assertRaises(RuntimeError) as raised:
                CONVERT.run_tool("/venv/python", "/venv/tool", "/work", ["--flag"])
        record = raised.exception.record
        self.assertEqual(record["exit_code"], 7)
        self.assertEqual(record["argv"][-2:], ["/venv/tool", "--flag"])
        self.assertEqual(record["stdout_tail"], "partial stdout")
        self.assertEqual(record["stderr_tail"], "partial stderr")


if __name__ == "__main__":
    unittest.main()
