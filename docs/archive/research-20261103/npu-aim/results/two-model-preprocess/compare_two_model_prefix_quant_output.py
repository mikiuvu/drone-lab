"""Run the same two-model gate for the direct BF16 IO prefix variant."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import compare_two_model_prefix as base


base.PREFIX_OUTPUT_NAME = "scaled_input_Conv"
base.PREFIX_SHA256 = "1f501e8ecc03b1b4f88d6f1372438ed69235b8c8aa17227b09355aac0d630e8c"
raise SystemExit(base.main())
