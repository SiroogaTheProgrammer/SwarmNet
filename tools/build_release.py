"""Package the current SwarmNet code as a drone software release image.

    python tools/build_release.py out/swarmnet-1.1.0.tar.gz --version 1.1.0

The image is a reproducible tar.gz of ``src/swarmnet`` (no caches, fixed timestamps)
plus a VERSION file. Sign it with ``tools/sign_release.py sign`` before pushing.
"""

from __future__ import annotations

import argparse
import gzip
import io
import sys
import tarfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def build(out: Path, version: str) -> int:
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w") as tar:
        def add(name: str, data: bytes) -> None:
            info = tarfile.TarInfo(name)
            info.size, info.mtime, info.mode = len(data), 0, 0o644
            tar.addfile(info, io.BytesIO(data))

        add("swarmnet/VERSION", f"{version}\n".encode())
        for path in sorted((ROOT / "src" / "swarmnet").rglob("*")):
            if path.is_file() and "__pycache__" not in path.parts and path.suffix != ".pyc":
                add(str(path.relative_to(ROOT / "src")), path.read_bytes())
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(gzip.compress(buf.getvalue(), mtime=0))
    return len(out.read_bytes())


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", type=Path)
    ap.add_argument("--version", required=True)
    a = ap.parse_args(argv)
    size = build(a.out, a.version)
    print(f"wrote {a.out} ({size // 1024} KB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
