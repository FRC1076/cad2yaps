# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""Assemble the web page into a static site folder that works from any host, such as GitHub Pages.

The site is web/, cad2yaps's own wheel, MuJoCo's web build, and three things from cad2ascope's site, which this script
builds from the tag pinned in pyproject.toml: cad2ascope's wheels, its copy of Pyodide, and a small sample robot.

Usage: uv run python scripts/build-web.py [--out _site] [--fs-wheel <fast_simplification...wasm32.whl>]

Without --fs-wheel, cad2ascope's script compiles that wheel, which takes a few minutes and needs a C++ toolchain.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import io
import json
import re
import shutil
import subprocess
import tarfile
import tempfile
import tomllib
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
# The npm package for the mujoco version in pyproject.toml, and the hash npm publishes for it.
MUJOCO = "4.1.0"
MUJOCO_SHA512 = "o24tXKVpfg/cxTam0mw5jijh8X76yz3HFaCWmrgdV+e1/7+Fd/09HD6QXlLssF0YHSg8JlEhcfUDDwjg5k3ZZA=="
LICENSES = """\
This site contains:

cad2yaps and cad2ascope: BSD 3-Clause, Copyright (c) 2026, The Pioneer Robotics Developers. The full text follows.
MuJoCo (Google DeepMind): Apache License 2.0, https://github.com/google-deepmind/mujoco/blob/main/LICENSE
Pyodide: Mozilla Public License 2.0, https://github.com/pyodide/pyodide/blob/main/LICENSE
trimesh and fast-simplification: MIT License
The fonts Lexend and Prompt: SIL Open Font License 1.1, in fonts/
numpy, scipy, PyYAML, jsonschema, Jinja2 and the other Python packages: their licenses are inside the wheels in pyodide/

"""


def run(*args: str | Path, cwd: Path = ROOT) -> str:
    return subprocess.run([str(a) for a in args], cwd=cwd, check=True, stdout=subprocess.PIPE, text=True).stdout.strip()


def cad2ascope_site(work: Path, fs_wheel: Path | None) -> Path:
    project = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    (pin,) = [d for d in project["dependency-groups"]["dev"] if d.startswith("cad2ascope")]
    url, tag = re.fullmatch(r"cad2ascope @ git\+(https://.+)@(v[\d.]+)", pin).groups()
    source, site = work / "cad2ascope", work / "ascope-site"
    run("git", "clone", "--quiet", "--depth", "1", "--branch", tag, url, source)
    if fs_wheel is None:
        fs_wheel = Path(run("bash", "scripts/build-pyodide-wheel.sh", work / "fs", cwd=source).splitlines()[-1])
    run("uv", "run", "--locked", "python", "scripts/build-web.py", "--fs-wheel", fs_wheel, "--out", site, cwd=source)
    return site


def mujoco_files(dest: Path) -> None:
    if f'"mujoco=={MUJOCO}"' not in (ROOT / "pyproject.toml").read_text(encoding="utf-8"):
        raise SystemExit(
            "pyproject.toml pins another mujoco version. Change MUJOCO and MUJOCO_SHA512 here to match it."
        )
    with urllib.request.urlopen(f"https://registry.npmjs.org/@mujoco/mujoco/-/mujoco-{MUJOCO}.tgz", timeout=120) as r:
        package = r.read()
    if base64.b64encode(hashlib.sha512(package).digest()).decode() != MUJOCO_SHA512:
        raise SystemExit("The MuJoCo package does not match its hash. Not using it.")
    dest.mkdir()
    with tarfile.open(fileobj=io.BytesIO(package)) as tar:
        for name in ("mujoco.js", "mujoco.wasm"):
            (dest / name).write_bytes(tar.extractfile(f"package/{name}").read())


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=ROOT / "_site")
    ap.add_argument("--fs-wheel", type=Path, help="a fast-simplification wheel already compiled for this Pyodide")
    args = ap.parse_args()
    out, fs_wheel = args.out.resolve(), args.fs_wheel and args.fs_wheel.resolve()
    if out.exists() and not (out / "site-info.json").is_file():
        raise SystemExit(f"{out} exists and is not a site this script made. Choose another --out.")

    with tempfile.TemporaryDirectory() as tmp:
        ascope = cad2ascope_site(Path(tmp), fs_wheel)
        info = json.loads((ascope / "site-info.json").read_text(encoding="utf-8"))
        shutil.rmtree(out, ignore_errors=True)
        shutil.copytree(ROOT / "web", out)
        for name in ("wheels", "pyodide"):
            shutil.copytree(ascope / name, out / name)
        shutil.copy(ascope / info["sample"]["zip"], out / "sample.zip")
    mujoco_files(out / "mujoco")
    run("uv", "build", "--quiet", "--wheel", "--out-dir", out / "wheels")
    (wheel,) = (out / "wheels").glob("cad2yaps-*.whl")
    (out / "wheels" / ".gitignore").unlink(missing_ok=True)  # uv build adds one
    (out / "licenses.txt").write_text(LICENSES + (ROOT / "LICENSE").read_text(encoding="utf-8"), encoding="utf-8")
    site_info = {
        "cad2yaps": wheel.name.split("-")[1],
        "commit": run("git", "rev-parse", "--short", "HEAD"),
        "cad2ascope": info["cad2ascope"],
        "mujoco": MUJOCO,
        "pyodide_packages": info["pyodide_packages"],
        "wheels": info["wheels"] | {"cad2yaps": f"wheels/{wheel.name}"},
    }
    (out / "site-info.json").write_text(json.dumps(site_info, indent=2) + "\n", encoding="utf-8")
    size = sum(f.stat().st_size for f in out.rglob("*") if f.is_file())
    print(f"Wrote {out} ({size / 1e6:.0f} MB)")


if __name__ == "__main__":
    main()
