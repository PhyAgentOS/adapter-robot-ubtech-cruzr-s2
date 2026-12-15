#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build and validate a PAOS Forge 2 `directory_tar_gz` Node bundle for `robots_ubtech_cruzr_s2`.

Bundles standalone CPython 3.12 + Forge 2 dependencies (including MuJoCo) directly
into site-packages (zero `..` symlinks for strict PAOS Core ArchiveValidator) plus
the `assets/mjcf` and 46 STL meshes so `--backend mujoco` runs fully self-contained.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import posixpath
import shutil
import stat
import subprocess
import tarfile
import tempfile
from pathlib import Path, PurePosixPath

REPO_ROOT = Path(__file__).resolve().parents[1]
ENTRYPOINT = "robots_ubtech_cruzr_s2"
NODE_MANIFEST_DIR = REPO_ROOT / "nodes" / ENTRYPOINT
LAUNCHER_SRC = NODE_MANIFEST_DIR / "launcher.sh"
VERIFY_SRC = NODE_MANIFEST_DIR / "verify.py"
APP_PKG_SRC = REPO_ROOT / "src" / "robots_ubtech_cruzr_s2"
ASSETS_SRC = REPO_ROOT / "assets"

APP_IGNORE_NAMES = {"__pycache__", "tests", ".pytest_cache", ".DS_Store"}
PRUNE_SITE_DIR_NAMES = {"__pycache__", "tests", "test", "testing", "examples", "benchmarks"}
MAX_DIRECTORY_ARCHIVE_MEMBERS = 50_000


def _copy_app_tree(app_dst: Path) -> None:
    app_dst.mkdir(parents=True, exist_ok=True)

    def _ignore(_d: str, entries: list[str]) -> set[str]:
        return {n for n in entries if n in APP_IGNORE_NAMES or n.endswith((".pyc", ".pyo"))}

    shutil.copytree(APP_PKG_SRC, app_dst / "robots_ubtech_cruzr_s2", ignore=_ignore, symlinks=False)
    # Bundle MJCF + 46 STL meshes so MuJoCo simulation runs standalone inside PAOS Forge runtime
    shutil.copytree(ASSETS_SRC / "mjcf", app_dst / "assets" / "mjcf", ignore=_ignore, symlinks=False)
    shutil.copytree(ASSETS_SRC / "meshes", app_dst / "assets" / "meshes", ignore=_ignore, symlinks=False)


def _prune_site_packages(site_packages_dir: Path) -> None:
    if not site_packages_dir.is_dir():
        return
    for root, dirs, files in os.walk(site_packages_dir, topdown=True):
        root_path = Path(root)
        for dname in list(dirs):
            if dname not in PRUNE_SITE_DIR_NAMES:
                continue
            rel_parts = (root_path / dname).relative_to(site_packages_dir).parts
            if dname == "testing" and rel_parts and rel_parts[0] in {"numpy", "pyarrow"}:
                continue
            shutil.rmtree(root_path / dname, ignore_errors=True)
            dirs.remove(dname)
        for fname in files:
            if fname.endswith((".pyc", ".pyo")):
                try:
                    (root_path / fname).unlink()
                except OSError:
                    pass


def _prune_standalone_python(py_root: Path) -> None:
    for rel in ("share/terminfo", "share/man", "share/doc", "include"):
        target = py_root / rel
        if target.exists():
            shutil.rmtree(target, ignore_errors=True)
    for py_lib in py_root.glob("lib/python*"):
        for sub in ("test", "idlelib", "tkinter", "turtledemo", "ensurepip"):
            t = py_lib / sub
            if t.exists():
                shutil.rmtree(t, ignore_errors=True)
        # Drop heavy optional mujoco-studio web WASM assets not needed by headless Dora nodes
        for sub in ("site-packages/mujoco_studio", "site-packages/mujoco_studio_wasm"):
            t = py_lib / sub
            if t.exists():
                shutil.rmtree(t, ignore_errors=True)
        _prune_site_packages(py_lib / "site-packages")
    for root, dirs, files in os.walk(py_root, topdown=True):
        root_path = Path(root)
        if "__pycache__" in dirs:
            shutil.rmtree(root_path / "__pycache__", ignore_errors=True)
            dirs.remove("__pycache__")
        for fname in files:
            if fname.endswith((".pyc", ".pyo", ".a")):
                try:
                    (root_path / fname).unlink()
                except OSError:
                    pass


def _sanitize_symlinks(bundle_root: Path) -> None:
    resolved_root = bundle_root.resolve()
    for root, dirs, files in os.walk(bundle_root, topdown=False):
        root_path = Path(root)
        for name in files + dirs:
            link_path = root_path / name
            if not link_path.is_symlink():
                continue
            raw_target = os.readlink(link_path)
            target_abs = (
                Path(raw_target).resolve()
                if os.path.isabs(raw_target)
                else (link_path.parent / raw_target).resolve()
            )
            try:
                target_abs.relative_to(resolved_root)
                inside = True
            except ValueError:
                inside = False

            if inside:
                rel_link = os.path.relpath(target_abs, link_path.parent.resolve())
                if ".." not in PurePosixPath(rel_link).parts:
                    link_path.unlink()
                    link_path.symlink_to(rel_link)
                    continue

            if not target_abs.exists():
                link_path.unlink()
                continue
            link_path.unlink()
            if target_abs.is_dir():
                shutil.copytree(target_abs, link_path, symlinks=False)
            else:
                shutil.copy2(target_abs, link_path)


def _read_manifest_dependencies(pyproject_path: Path) -> list[str]:
    import tomllib

    data = tomllib.loads(pyproject_path.read_text(encoding="utf-8"))
    return list(data.get("project", {}).get("dependencies", []))


def _install_bundled_env(
    bundle_root: Path,
    env_dir: Path,
    *,
    python_version: str,
    standalone_python_dir: Path | None = None,
) -> None:
    if platform.system().lower() != "linux" or platform.machine().lower() not in {"x86_64", "amd64"}:
        raise RuntimeError("--bundle-env must run on Linux x86_64")
    python_install_dir = env_dir / "python"
    python_install_dir.mkdir(parents=True, exist_ok=True)
    run_env = os.environ.copy()
    run_env["UV_LINK_MODE"] = "copy"

    src_py_root: Path | None = None
    if standalone_python_dir is not None:
        src_py_root = standalone_python_dir.expanduser().resolve()
    else:
        found = subprocess.run(
            ["uv", "python", "find", "--managed-python", python_version],
            env=run_env,
            text=True,
            capture_output=True,
        )
        if found.returncode == 0 and found.stdout.strip():
            src_py_root = Path(found.stdout.strip()).resolve().parents[1]

    if src_py_root is not None and src_py_root.is_dir():
        dst_py_root = python_install_dir / src_py_root.name
        shutil.copytree(src_py_root, dst_py_root, symlinks=True)
    else:
        run_env["UV_PYTHON_INSTALL_DIR"] = str(python_install_dir)
        run_env["UV_PYTHON_DOWNLOADS"] = "automatic"
        subprocess.run(["uv", "python", "install", python_version], env=run_env, check=True)
        found_exe = subprocess.check_output(
            ["uv", "python", "find", "--managed-python", python_version], env=run_env, text=True
        ).strip()
        dst_py_root = Path(found_exe).resolve().parents[1]

    py_candidates = sorted(dst_py_root.glob("bin/python3.*"))
    py_exe = str(next((p for p in py_candidates if p.name.count(".") == 1), dst_py_root / "bin" / "python3"))
    deps = _read_manifest_dependencies(env_dir / "pyproject.toml")
    subprocess.run(["uv", "pip", "install", "--python", py_exe, "--break-system-packages", *deps], env=run_env, check=True)

    for py_root in python_install_dir.iterdir():
        if py_root.is_dir() and not py_root.is_symlink():
            _prune_standalone_python(py_root)
    _sanitize_symlinks(bundle_root)


def validate_node_archive(archive_path: Path, entrypoint: str = ENTRYPOINT) -> list[str]:
    errors: list[str] = []
    with tarfile.open(archive_path, "r:gz") as archive:
        members = archive.getmembers()
    if not members:
        return ["archive is empty"]
    if len(members) > MAX_DIRECTORY_ARCHIVE_MEMBERS:
        errors.append(f"too many members: {len(members)}")
    names: set[str] = set()
    lower_names: set[str] = set()
    root = entrypoint
    prefix = f"{root}/"
    for m in members:
        p = PurePosixPath(m.name)
        if not m.name or p.is_absolute() or ".." in p.parts:
            errors.append(f"unsafe path: {m.name!r}")
        if m.name in names:
            errors.append(f"duplicate path: {m.name!r}")
        names.add(m.name)
        low = m.name.lower()
        if low in lower_names:
            errors.append(f"case-colliding path: {m.name!r}")
        lower_names.add(low)
        if m.name != root and not m.name.startswith(prefix):
            errors.append(f"member outside root: {m.name!r}")
        if m.islnk():
            errors.append(f"hardlink forbidden: {m.name!r}")
        elif m.issym():
            lp = PurePosixPath(m.linkname)
            if lp.is_absolute() or ".." in lp.parts:
                errors.append(f"forbidden symlink: {m.name!r} -> {m.linkname!r}")
            else:
                tgt = posixpath.normpath(posixpath.join(posixpath.dirname(m.name), m.linkname))
                if tgt != root and not tgt.startswith(prefix):
                    errors.append(f"escaping symlink: {m.name!r} -> {m.linkname!r}")
        elif not (m.isfile() or m.isdir()):
            errors.append(f"special file forbidden: {m.name!r}")
    exe = next((m for m in members if m.name == f"{root}/{entrypoint}"), None)
    if exe is None or not exe.isfile() or not (exe.mode & 0o111):
        errors.append(f"missing executable entrypoint {root}/{entrypoint}")
    return errors


def _tar_filter(info: tarfile.TarInfo) -> tarfile.TarInfo:
    info.uid = 0
    info.gid = 0
    info.uname = "root"
    info.gname = "root"
    return info


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", default="2.0.0")
    parser.add_argument("--platform", default="linux")
    parser.add_argument("--arch", default="x86_64")
    parser.add_argument("--python-version", default="3.12")
    parser.add_argument("--standalone-python-dir", type=Path, default=None)
    parser.add_argument("--output-dir", type=Path, default=REPO_ROOT / "dist")
    parser.add_argument("--bundle-env", action="store_true")
    parser.add_argument("--unbundled", action="store_true")
    args = parser.parse_args()
    bundle_env = not args.unbundled

    with tempfile.TemporaryDirectory(prefix="cruzr_s2_node_stage_") as tmp:
        bundle_root = Path(tmp) / ENTRYPOINT
        bundle_root.mkdir(parents=True, exist_ok=True)
        launcher_dst = bundle_root / ENTRYPOINT
        shutil.copy2(LAUNCHER_SRC, launcher_dst)
        launcher_dst.chmod(stat.S_IRWXU | stat.S_IRGRP | stat.S_IXGRP | stat.S_IROTH | stat.S_IXOTH)
        _copy_app_tree(bundle_root / "app")
        runtime_dir = bundle_root / "runtime"
        env_dir = runtime_dir / "env"
        env_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(VERIFY_SRC, runtime_dir / "verify.py")
        for fname in (".python-version", "pyproject.toml"):
            shutil.copy2(NODE_MANIFEST_DIR / fname, env_dir / fname)
        if bundle_env:
            _install_bundled_env(
                bundle_root,
                env_dir,
                python_version=args.python_version,
                standalone_python_dir=args.standalone_python_dir,
            )
        else:
            _sanitize_symlinks(bundle_root)

        artifact_name = f"{ENTRYPOINT}-{args.version}-{args.platform}-{args.arch}.tar.gz"
        out_path = (args.output_dir / artifact_name).resolve()
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with tarfile.open(out_path, "w:gz", dereference=False) as tf:
            tf.add(bundle_root, arcname=ENTRYPOINT, filter=_tar_filter)
        h = hashlib.sha256()
        with out_path.open("rb") as f:
            for chunk in iter(lambda: f.read(1024 * 1024), b""):
                h.update(chunk)
        sha = h.hexdigest()
        errors = validate_node_archive(out_path, entrypoint=ENTRYPOINT)
        out_path.with_suffix(".gz.sha256").write_text(f"{sha}  {out_path.name}\n", encoding="utf-8")
        print(
            json.dumps(
                {
                    "artifact_id": f"{ENTRYPOINT}-{args.version}-{args.platform}-{args.arch}",
                    "archive": str(out_path),
                    "size_bytes": out_path.stat().st_size,
                    "sha256": sha,
                    "bundled_env": bundle_env,
                    "node_archive_valid": not errors,
                    "errors": errors,
                },
                indent=2,
            )
        )
        return 0 if not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())
