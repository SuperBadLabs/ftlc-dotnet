#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$DIR/../.." && pwd)"
FTLC="${FTLC_PLUGINS:-$(command -v ftlc-plugins || true)}"
if [ -z "$FTLC" ]; then
  echo "Error: set FTLC_PLUGINS=/path/to/ftlc-plugins or put ftlc-plugins on PATH" >&2
  exit 1
fi

OUT="/tmp/ftlc_stress_out"
GEN="/tmp/ftlc_stress_gen"
rm -rf "$OUT" "$GEN"
mkdir -p "$OUT" "$GEN"

python3 - "$FTLC" "$ROOT" "$OUT" "$GEN" <<'PY'
import os, re, subprocess, sys, time
ftlc, root, out_dir, gen_root = sys.argv[1:5]
kernels = [
    ("robot", os.path.join(root, "examples/robotics-ik"), "robot_ik.cpp"),
    ("cad",   os.path.join(root, "examples/cad-csg"),     "cad_kernel.cpp"),
    ("fluid", os.path.join(root, "examples/fluid-sim"),   "fluid_sim.cpp"),
]
print("=== Native Kernel Compile Speed & Size ===")
for name, kdir, cpp in kernels:
    out_so = os.path.join(out_dir, f"lib{name}_ftlc.so")
    gen_dir = os.path.join(gen_root, f"gen_{name}")
    t0 = time.perf_counter()
    subprocess.run([ftlc, "-shared", "-O3", cpp, "-o", out_so, f"--plugin-out={gen_dir}"], cwd=kdir, check=True)
    ftlc_ms = (time.perf_counter() - t0) * 1000
    ftlc_kb = os.path.getsize(out_so) / 1024.0

    # Optional g++ -O3 reference using FTLC's emitted ImportedModels.g.hpp + InteropTrampolines.g.cpp
    src = open(os.path.join(kdir, cpp)).read()
    src_gcc = re.sub(r'__import\([^)]+\);', f'#include "{gen_dir}/ImportedModels.g.hpp"', src)
    src_gcc = re.sub(r'\[\[dotnet::[^\]]+\]\]', '', src_gcc)
    src_gcc += f'\n#include "{gen_dir}/InteropTrampolines.g.cpp"\n'
    gcc_cpp = os.path.join(gen_root, f"gcc_{name}.cpp")
    open(gcc_cpp, "w").write(src_gcc)
    gcc_so = os.path.join(out_dir, f"lib{name}_gcc.so")
    t1 = time.perf_counter()
    r = subprocess.run(["g++", "-O3", "-std=c++23", "-shared", "-fPIC", gcc_cpp, "-o", gcc_so], capture_output=True, text=True)
    gcc_ms = (time.perf_counter() - t1) * 1000
    if r.returncode == 0:
        gcc_kb = os.path.getsize(gcc_so) / 1024.0
        print(f"  {name:6s} | FTLC -O3: {ftlc_ms:6.1f} ms ({ftlc_kb:5.1f} KB) | g++ -O3: {gcc_ms:6.1f} ms ({gcc_kb:5.1f} KB) | {gcc_ms/ftlc_ms:4.1f}x faster compile")
    else:
        print(f"  {name:6s} | FTLC -O3: {ftlc_ms:6.1f} ms ({ftlc_kb:5.1f} KB) | g++ skipped")
PY

dotnet run --project "$DIR/StressBench.csproj" -c Release -- "$OUT"
