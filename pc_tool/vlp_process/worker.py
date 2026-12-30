"""Runs one job in its own process for the GUI, so a crash or a huge scan
can't freeze the window. Reads a JSON job from argv[1], prints JSON lines:
  {"type": "progress", "f": 0.42, "text": "decoding"}
  {"type": "done", "report": {...}}   or   {"type": "error", "error": "..."}
"""

from __future__ import annotations

import json
import sys
import traceback


def _emit(obj):
    sys.stdout.write(json.dumps(obj, default=str) + "\n")
    sys.stdout.flush()


def main(argv=None) -> int:
    argv = argv if argv is not None else sys.argv[1:]
    job = json.loads(argv[0])
    try:
        from . import convert
        last = [-1.0]

        def progress(f, text=""):
            if f - last[0] >= 0.01 or f >= 1.0:
                last[0] = f
                _emit({"type": "progress", "f": round(float(f), 3), "text": text})

        report = convert.convert(job["pcap"], job.get("targets", {}), job.get("mount"), progress,
                                 level=bool(job.get("level", True)))
        _emit({"type": "done", "report": report})
        return 0
    except Exception as e:  # noqa: BLE001 - report everything to the GUI
        _emit({"type": "error", "error": f"{type(e).__name__}: {e}", "trace": traceback.format_exc()})
        return 1


if __name__ == "__main__":
    sys.exit(main())
