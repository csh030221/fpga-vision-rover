"""Rebuild the integrated RV32 firmware, optionally followed by Quartus."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "firmware"
OUT = ROOT / "build"
PROJECT = "de2_vision_soc"
WORDS = 4096


def firmware(prefix):
    with tempfile.TemporaryDirectory(dir=OUT) as tmp:
        elf = Path(tmp) / "firmware.elf"
        binary = elf.with_suffix(".bin")
        subprocess.run([
            prefix + "gcc", "-march=rv32i", "-mabi=ilp32", "-Os",
            "-fno-inline-functions-called-once", "-mrelax", "-msave-restore",
            "-msmall-data-limit=8", "-ffreestanding", "-nostdlib",
            "-Wall", "-Wextra", "-I", SRC, "-Wl,--build-id=none",
            "-Wl,--defsym,__global_pointer$=_bss_begin+1024", "-T", SRC / "linker.ld",
            SRC / "startup.S", SRC / "main.c", "-lgcc", "-o", elf,
        ], check=True)
        subprocess.run([prefix + "objcopy", "-O", "binary", elf, binary], check=True)
        data = binary.read_bytes()
    if len(data) > 4 * WORDS:
        raise ValueError("Image exceeds the 16 KiB program RAM")
    padded = data.ljust(4 * WORDS, b"\0")
    words = [f"{int.from_bytes(padded[i:i + 4], 'little'):08x}"
             for i in range(0, len(padded), 4)]
    image = ("\n".join(words) + "\n").encode("ascii")
    mif = (f"WIDTH=32;\nDEPTH={WORDS};\nADDRESS_RADIX=UNS;\nDATA_RADIX=HEX;\nCONTENT BEGIN\n"
           + "".join(f"{i} : {word};\n" for i, word in enumerate(words)) + "END;\n")
    (OUT / "firmware.hex").write_bytes(image)
    (OUT / "firmware.mif").write_bytes(mif.encode("ascii"))
    print(f"Firmware: {len(data)} bytes before padding, HEX SHA256 {hashlib.sha256(image).hexdigest()}", flush=True)


def quartus():
    # Build in a sibling of fpga/ so the relative paths in the QSF still resolve.
    for ext in ("qpf", "qsf"):
        shutil.copyfile(ROOT / "fpga" / f"{PROJECT}.{ext}", OUT / f"{PROJECT}.{ext}")
    subprocess.run(["quartus_sh", "--flow", "compile", PROJECT], cwd=OUT, check=True)
    for ext in ("sof", "pof"):
        artifact = OUT / "output_files" / f"{PROJECT}.{ext}"
        if not artifact.is_file():
            raise FileNotFoundError(artifact)
        print(artifact.relative_to(ROOT))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", default=os.getenv("CROSS_COMPILE", "riscv64-unknown-elf-"),
                        help="Bare-metal toolchain prefix, including the trailing hyphen")
    parser.add_argument("--fpga", action="store_true", help="Run Quartus after rebuilding firmware")
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True)
    firmware(args.prefix)
    if args.fpga:
        quartus()

