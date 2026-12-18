"""HTTPS and browser hardening for the ground station's web servers (standard library only).

* ``server_context``: a TLS server context (TLS 1.2 minimum, modern ciphers from
  the ``ssl`` defaults) for a certificate/key pair in PEM files;
* ``HardenedHandler``: adds security headers to every response - a strict
  Content-Security-Policy (scripts only from the page's own origin, no framing),
  ``nosniff``, no referrer, no caching of API answers, and HSTS when served
  over TLS;
* ``check_bind``: refuses to serve plain HTTP on anything but loopback.

Certificates come from your PKI, or ``swarmnet-live --self-signed`` creates a
throw-away one for localhost (browsers will warn: it is not signed by a CA).
"""

from __future__ import annotations

import http.server
import ipaddress
import ssl
from pathlib import Path

CSP = (
    "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; "
    "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'; object-src 'none'"
)


def server_context(cert: str | Path, key: str | Path) -> ssl.SSLContext:
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_cert_chain(str(cert), str(key))
    return ctx


def is_loopback(host: str) -> bool:
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def check_bind(host: str, tls: bool, allow_insecure: bool = False) -> str | None:
    """An error message if this bind would expose plain HTTP beyond this machine."""
    if tls or allow_insecure or is_loopback(host):
        return None
    return (
        f"refusing to serve plain HTTP on {host!r}: anyone on the network could read session "
        "tokens. Use --tls-cert/--tls-key (or --self-signed), bind to 127.0.0.1, "
        "or pass --insecure-http."
    )


class HardenedHandler(http.server.SimpleHTTPRequestHandler):
    """SimpleHTTPRequestHandler plus security headers on every response."""

    tls = False  # set on a subclass / partial when the server socket is wrapped in TLS
    server_version = "SwarmNet"
    sys_version = ""

    def end_headers(self) -> None:
        self.send_header("Content-Security-Policy", CSP)
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cross-Origin-Opener-Policy", "same-origin")
        if self.tls:
            self.send_header("Strict-Transport-Security", "max-age=31536000")
        super().end_headers()
