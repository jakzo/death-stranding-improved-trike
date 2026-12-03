"""Build a release ZIP from an explicit allowlist, then verify its contents."""
import argparse
import ctypes as c
from ctypes import wintypes as w
import hashlib
import json
from pathlib import Path
import re
import zipfile

DLLS = ("DSDevHost", "DSDevInputHost", "DSDevConstraintHost", "DSDevPoseHost",
        "DSDevImpactHost", "TrikePhysics", "ScreenAspect")


def file_version(path):
    api = c.WinDLL("version", use_last_error=True)
    api.GetFileVersionInfoSizeW.argtypes = [w.LPCWSTR, c.POINTER(w.DWORD)]
    api.GetFileVersionInfoSizeW.restype = w.DWORD
    api.GetFileVersionInfoW.argtypes = [w.LPCWSTR, w.DWORD, w.DWORD, c.c_void_p]
    api.GetFileVersionInfoW.restype = w.BOOL
    api.VerQueryValueW.argtypes = [c.c_void_p, w.LPCWSTR, c.POINTER(c.c_void_p), c.POINTER(w.UINT)]
    api.VerQueryValueW.restype = w.BOOL
    size = api.GetFileVersionInfoSizeW(str(path), None)
    if not size:
        raise c.WinError(c.get_last_error())
    data = c.create_string_buffer(size)
    value, length = c.c_void_p(), w.UINT()
    if not api.GetFileVersionInfoW(str(path), 0, size, data) or not api.VerQueryValueW(
            data, r"\StringFileInfo\040904b0\FileVersion", c.byref(value), c.byref(length)):
        raise c.WinError(c.get_last_error())
    return c.wstring_at(value, length.value).rstrip("\0")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=Path("build"))
    parser.add_argument("--config", choices=("Release", "Debug"), default="Release")
    parser.add_argument("--version", required=True)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not re.fullmatch(r"[0-9]+", args.version):
        parser.error("version must be the numeric CI build number")
    root = Path(__file__).resolve().parents[1]
    output = args.output or root / "dist"
    output.mkdir(parents=True, exist_ok=True)
    files = {}
    for name in DLLS:
        path = args.build_dir / "bin" / args.config / (name + ".dll")
        if file_version(path) != args.version:
            raise RuntimeError(f"DLL version mismatch: {name}")
        data = path.read_bytes()
        if not data.startswith(b"MZ"):
            raise RuntimeError(f"Invalid DLL: {name}")
        # Binaries must not expose compiler paths into a developer's user profile.
        for encoding in ("utf-8", "utf-16le"):
            text = data.decode(encoding, errors="ignore")
            if re.search(r"[A-Za-z]:[\\/]+Users[\\/]+", text, re.IGNORECASE):
                raise RuntimeError(f"Personal build path in {name}")
        files["bin/" + path.name] = data
    for name in ("README.md", "LICENSE", "Start-Mod.ps1", "Start-Mod.cmd", "tools/client.py"):
        files[name] = (root / name).read_bytes()
    files["licenses/MinHook.txt"] = (root / "third_party/minhook/LICENSE.txt").read_bytes()
    files["VERSION.txt"] = (args.version + "\n").encode()
    manifest = {name: hashlib.sha256(data).hexdigest() for name, data in files.items()}
    files["manifest.json"] = json.dumps({"version": args.version, "sha256": manifest}, indent=2).encode()
    archive = output / f"ImprovedTrikePhysics-{args.version}.zip"
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in sorted(files.items()):
            z.writestr(name, data)
    with zipfile.ZipFile(archive) as z:
        if z.testzip() or set(z.namelist()) != set(files):
            raise RuntimeError("Archive verification failed")
        for name, expected in manifest.items():
            if hashlib.sha256(z.read(name)).hexdigest() != expected:
                raise RuntimeError(f"Archive hash mismatch: {name}")
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    archive.with_suffix(".zip.sha256").write_text(f"{digest}  {archive.name}\n")
    print(f"Verified release {args.version}: {archive.name}")


if __name__ == "__main__":
    main()
