"""Publish a signed build of SwarmNet Ground Control for its self-updater.

    python tools/gcs_publish.py gcs/build/swarmnet-gcs --version 0.2.0 --out gcs/dist --key release.key

Copies the binary to ``<out>/swarmnet-gcs-<version>`` and writes ``<out>/manifest.json``:
  {"version", "file", "sha256", "signature"}  with an Ed25519 signature over
  "swarmnet-gcs|<version>|<sha256>"  (verified by gcs/src/UpdateVerifier.cpp).
Serve ``<out>`` over https, or point the app at the folder.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from swarmnet.backbone.comms.security import sign_release  # noqa: E402


def publish(binary: Path, version: str, out: Path, key: Path) -> dict:
    data = binary.read_bytes()
    sha = hashlib.sha256(data).hexdigest()
    name = f"swarmnet-gcs-{version}"
    out.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(binary, out / name)
    (out / name).chmod(0o755)
    sig = sign_release(key.read_bytes(), f"swarmnet-gcs|{version}|{sha}".encode())
    manifest = {"version": version, "file": name, "sha256": sha, "signature": base64.b64encode(sig).decode()}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("binary", type=Path)
    ap.add_argument("--version", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--key", type=Path, required=True)
    a = ap.parse_args(argv)
    m = publish(a.binary, a.version, a.out, a.key)
    print(f"published {m['file']} ({m['version']}) to {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
