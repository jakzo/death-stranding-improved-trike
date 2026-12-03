"""Reject personal paths and credential literals in maintained source files."""
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
PATTERNS = (
    re.compile(r"[A-Za-z]:[\\/]+Users[\\/]+", re.I),
    re.compile(r"/(?:home|Users)/[A-Za-z0-9_.-]+/"),
    re.compile(r"(?:gh[pousr]_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{30,})"),
)


def main():
    errors = []
    for path in ROOT.rglob("*"):
        relative = path.relative_to(ROOT)
        if not path.is_file() or any(part.startswith(".") and part != ".github" for part in relative.parts):
            continue
        if relative.parts[0].startswith("build") or relative.parts[0] in ("dist", "bin", "__pycache__"):
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except (UnicodeError, OSError):
            continue
        for number, line in enumerate(text.splitlines(), 1):
            if any(pattern.search(line) for pattern in PATTERNS):
                errors.append(f"{relative.as_posix()}:{number}")
    if errors:
        print("Personal path or credential literal found in: " + ", ".join(errors), file=sys.stderr)
        return 1
    print("Source privacy audit passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
