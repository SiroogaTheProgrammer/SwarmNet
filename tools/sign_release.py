"""Offline release signing for SwarmNet software updates.

    python tools/sign_release.py keygen --out release            # release.key (keep offline!) + release.pub
    python tools/sign_release.py sign IMAGE --version 1.4.0 --campaign 7 --key release.key
    python tools/sign_release.py verify IMAGE --version 1.4.0 --campaign 7 --sig IMAGE.sig --pub release.pub

The release key signs ``release_manifest(campaign, version, size, sha256)``.
Drones carry only the public half (``DroneConfig.release_key``). Neither swarm
keys nor the ground station can sign releases. Keep the private key on an
offline machine or a hardware token; whoever holds it can update every drone.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from swarmnet.backbone.comms.security import release_keypair, sign_release, verify_release  # noqa: E402
from swarmnet.contracts import release_manifest  # noqa: E402


def _manifest(image: Path, version: str, campaign: int) -> bytes:
    data = image.read_bytes()
    return release_manifest(campaign, version, len(data), hashlib.sha256(data).hexdigest())


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    kg = sub.add_parser("keygen")
    kg.add_argument("--out", default="release")
    for name in ("sign", "verify"):
        p = sub.add_parser(name)
        p.add_argument("image", type=Path)
        p.add_argument("--version", required=True)
        p.add_argument("--campaign", type=int, required=True)
        if name == "sign":
            p.add_argument("--key", type=Path, required=True)
        else:
            p.add_argument("--sig", type=Path, required=True)
            p.add_argument("--pub", type=Path, required=True)
    a = ap.parse_args(argv)
    if a.cmd == "keygen":
        priv, pub = release_keypair()
        key_path, pub_path = Path(f"{a.out}.key"), Path(f"{a.out}.pub")
        fd = os.open(key_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)  # never overwrite a key
        with os.fdopen(fd, "wb") as f:
            f.write(priv)
        pub_path.write_bytes(pub)
        print(f"wrote {key_path} (private, keep offline) and {pub_path} (load onto drones)")
        return 0
    manifest = _manifest(a.image, a.version, a.campaign)
    if a.cmd == "sign":
        sig = sign_release(a.key.read_bytes(), manifest)
        out = a.image.with_name(a.image.name + ".sig")
        out.write_bytes(sig)
        print(f"wrote {out}")
        return 0
    ok = verify_release(a.pub.read_bytes(), a.sig.read_bytes(), manifest)
    print("valid" if ok else "INVALID")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
