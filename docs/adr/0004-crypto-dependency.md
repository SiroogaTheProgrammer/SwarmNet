# ADR 0004: `cryptography` as the one third-party dependency in the backbone

**Status:** accepted by the project owner · 2026-12-06

## Context
The backbone is standard-library only, so it runs on a bare companion computer. Secure comms need Ed25519 signatures and an AEAD cipher. Python's standard library has HMAC and hashing, but no public-key signatures and no authenticated encryption. Writing our own cryptography is not an option.

## Decision
- `backbone/comms/security.py` may import `cryptography` (a pyca package, widely audited, with wheels for ARM). No other backbone file may.
- It is an optional extra (`pip install -e ".[secure]"`). Without it, everything else works and secure transport raises a clear error.
- `tests/test_architecture.py` gets an explicit, per-file exception list (`THIRD_PARTY_EXCEPTIONS`). Each entry names its file and its ADR, so the rule stays strict everywhere else.

## Alternatives
- Move secure transport to its own layer outside the backbone. This is cleaner for the rule, but drones need it, so it would be an on-board layer anyway.
- HMAC-only authentication with stdlib (pre-shared per-pair keys). No confidentiality, and key management grows with the square of the fleet size.

## Consequences
Real authentication and encryption without home-made crypto. One audited dependency to track for updates on drones. Revisit if we move to a hardware secure element (keys never leave the chip).
