"""Build the firmware and simulate the SoC with the tag camera and servo models."""
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
QSF = ROOT / "fpga" / "de2_vision_soc.qsf"
TOP = "tag_patrol_tb"
SIM = ROOT / "build" / "sim"
CASES = {
    "stop_in_return": "PASS: T/P",
    "stop_in_creep": "PASS: T/P",
    "manual_arm": "PASS: five joints",
    "manual_ball": "PASS: manual ball",
}


def sources():
    # Use the same package and module order as synthesis.
    files = re.findall(r"^set_global_assignment -name SYSTEMVERILOG_FILE (\S+)",
                       QSF.read_text(encoding="utf-8"), re.MULTILINE)
    if not files:
        raise ValueError(f"No SystemVerilog inputs in {QSF}")
    return [(QSF.parent / f).resolve().relative_to(ROOT) for f in files]


def run_cases(binary):
    for case, check in CASES.items():
        print(f"\nRunning {case}", flush=True)
        result = subprocess.run([binary, "+" + case], cwd=ROOT, text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        print(result.stdout, end="", flush=True)
        result.check_returncode()
        if check not in result.stdout:
            raise RuntimeError(f"{case} ended before its final assertion")


if __name__ == "__main__":
    subprocess.run([sys.executable, "build.py"], cwd=ROOT, check=True)
    subprocess.run(["verilator", "--binary", "--timing", "-j", "4", "-Wno-fatal",
                    "--top-module", TOP, "--Mdir", SIM.relative_to(ROOT),
                    *sources(), f"tests/{TOP}.sv"], cwd=ROOT, check=True)
    run_cases(SIM / ("V" + TOP))
