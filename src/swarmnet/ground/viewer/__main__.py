"""Serve the replay viewer: ``python -m swarmnet.ground.viewer out/run.json [--port 8765]``.

Standard library only. Serves the static viewer and maps ``/run.json`` to the
given recording. The page can also open any recording with its file picker.
"""

from __future__ import annotations

import argparse
import contextlib
import functools
import http.server
import sys
import webbrowser
from pathlib import Path

from swarmnet.ground.tls import HardenedHandler, check_bind

STATIC = Path(__file__).resolve().parent / "static"


class Handler(HardenedHandler):
    def __init__(self, *args, run_file: Path | None = None, **kwargs) -> None:
        self.run_file = run_file
        super().__init__(*args, directory=str(STATIC), **kwargs)

    def do_GET(self) -> None:  # noqa: N802 - http.server API
        if self.path.split("?")[0] == "/run.json":
            if self.run_file is None or not self.run_file.exists():
                self.send_error(404, "no recording given; use the 'Open replay' button")
                return
            data = self.run_file.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
            return
        super().do_GET()

    def log_message(self, fmt: str, *args) -> None:  # keep the terminal quiet
        pass


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="swarmnet-viewer", description=__doc__)
    ap.add_argument("recording", nargs="?", type=Path, help="a .json file from `swarmnet.sim --record`")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args(argv)
    problem = check_bind(args.host, tls=False)
    if problem:
        print(problem, file=sys.stderr)
        return 2
    run_file = args.recording.resolve() if args.recording else None
    if run_file and not run_file.exists():
        print(f"no such file: {run_file}", file=sys.stderr)
        return 2
    server = http.server.ThreadingHTTPServer((args.host, args.port),
                                             functools.partial(Handler, run_file=run_file))
    url = f"http://{args.host}:{args.port}/"
    print(f"SwarmNet viewer on {url}  (Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(url)
    with contextlib.suppress(KeyboardInterrupt):
        server.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
