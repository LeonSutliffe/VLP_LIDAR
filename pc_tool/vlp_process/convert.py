"""One scan in, point clouds out. Shared by the GUI worker and the CLI."""

from __future__ import annotations

import json
import os
import re
import time

import numpy as np

from . import __version__, bumpcheck, calib, pipeline, records
from . import mount as mountmod
from .pcapio import read_udp_records, scan_parts

FORMATS = ("pcd", "e57", "laz")
REPORT_FILE = "process_report.json"
CAL_RESULT_FILE = "calibration_result.json"


# ---------------------------------------------------------------- finding scans

def find_scans(path: str, max_depth: int = 6) -> list[str]:
    """scan.pcap paths under path (a .pcap file, a scan folder, or any parent)."""
    path = os.path.abspath(path)
    if os.path.isfile(path):
        # A later part (scan_002.pcap ...) stands for its whole scan.
        first = os.path.join(os.path.dirname(path), "scan.pcap")
        if os.path.isfile(first) and path in scan_parts(first)[1:]:
            return [first]
        return [path] if path.lower().endswith(".pcap") else []
    direct = os.path.join(path, "scan.pcap")
    if os.path.isfile(direct):
        return [direct]
    out = []
    base_depth = path.rstrip(os.sep).count(os.sep)
    for root, dirs, files in os.walk(path):
        if root.count(os.sep) - base_depth >= max_depth:
            dirs[:] = []
        dirs[:] = sorted(d for d in dirs if not d.startswith((".", "$")))
        if "scan.pcap" in files:
            out.append(os.path.join(root, "scan.pcap"))
            dirs[:] = []
    return out


def read_header(pcap: str, max_records: int = 4000) -> dict:
    """The HEADER JSON, read from the start of the file without decoding it."""
    try:
        with open(pcap, "rb") as f:
            for i, rec in enumerate(read_udp_records(f)):
                if i > max_records:
                    break
                if rec.dst_port == records.HEAD_PORT:
                    parsed = records.parse(rec.payload)
                    if parsed and parsed[0] == records.HEADER:
                        return parsed[1]
    except (OSError, ValueError):
        pass
    return {}


def read_summary(pcap: str) -> dict | None:
    """scan.json next to the pcap (the head's footer copy), if any."""
    p = os.path.join(os.path.dirname(pcap), "scan.json")
    try:
        with open(p, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _safe(text: str) -> str:
    text = re.sub(r"[^A-Za-z0-9._-]+", "_", str(text)).strip("._")
    return text or "scan"


def scan_note(pcap: str, header: dict | None = None) -> str:
    """The note typed on the phone for this scan ("" if none): header, else scan.json."""
    header = header if header is not None else read_header(pcap)
    note = header.get("note") or (read_summary(pcap) or {}).get("note") or ""
    return " ".join(str(note).split())   # one line for tables and the file list


def scan_names(pcap: str, header: dict | None = None) -> tuple[str, str]:
    """(project, scan name), from the header, else from the folders."""
    header = header if header is not None else read_header(pcap)
    d = os.path.dirname(os.path.abspath(pcap))
    folder = os.path.basename(d) if os.path.basename(pcap) == "scan.pcap" else os.path.splitext(os.path.basename(pcap))[0]
    parent = os.path.basename(os.path.dirname(d)) if os.path.basename(pcap) == "scan.pcap" else os.path.basename(d)
    return _safe(header.get("project") or parent), _safe(header.get("scan_name") or folder)


def name_has_project(name: str, project: str) -> bool:
    """True if the scan name already carries the project: "home_..." or the
    head's own "0007_home_..." (firmware from 2026-12-30 on)."""
    # The head puts at most the first 12 characters of the project in names.
    projects = "|".join(re.escape(p) for p in {project, project[:12]})
    return bool(re.match(r"(\d+_)?(" + projects + r")(_|$)", name))


def output_base(pcap: str, header: dict | None = None) -> str:
    """Output file name (no extension); always has the project in it."""
    project, name = scan_names(pcap, header)
    return name if name_has_project(name, project) else f"{project}_{name}"


def next_free(path: str) -> str:
    """path, or path with _2, _3 ... before the extension if it exists."""
    if not os.path.exists(path):
        return path
    stem, ext = os.path.splitext(path)
    i = 2
    while os.path.exists(f"{stem}_{i}{ext}"):
        i += 1
    return f"{stem}_{i}{ext}"


# ---------------------------------------------------------------- converting

def write_outputs(proc: pipeline.Processing, scan: pipeline.RawScan, targets: dict, info: dict,
                  progress=None) -> dict:
    """Decode the scan a chunk at a time and stream every chunk into every
    target at once, so memory use doesn't grow with scan length. info gets
    the final stats added once the last chunk is in."""
    from .writers.e57 import E57StreamWriter
    from .writers.laz import LazStreamWriter
    from .writers.pcd import PcdStreamWriter

    say = progress or (lambda f, t="": None)
    dual = proc.stats.get("return_mode") == "dual"
    writers, tmps = {}, {}
    try:
        for fmt, path in targets.items():
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            tmp = path + ".part"
            if fmt == "pcd":
                writers[fmt] = PcdStreamWriter(tmp, ("x", "y", "z", "intensity"), comments=[
                    f"project {info.get('project', '')}", f"scan {info.get('scan_name', '')}"])
            elif fmt == "e57":
                meta = {"description": f"VLP_LIDAR scan, project {info.get('project', '')}",
                        "station_name": info.get("scan_name") or scan.header.get("scan_name", "scan"),
                        "sensor_vendor": "Velodyne", "sensor_model": "VLP-16",
                        "coordinate_metadata": "metres; origin on the head's turning axis, X = head direction at scan start, "
                                               + ("Z up, levelled to the floor" if proc.level_rot is not None
                                                  else "Z = head turning axis (not levelled)")}
                writers[fmt] = E57StreamWriter(tmp, metadata=meta)
            elif fmt in ("laz", "las"):
                tmp = path + ".part." + fmt   # laspy picks compression from the extension
                writers[fmt] = LazStreamWriter(tmp, dual=dual, info=info)
            else:
                raise ValueError(f"unknown format {fmt!r}")
            tmps[fmt] = tmp

        bump = bumpcheck.BumpCheck(proc)
        label = "converting" if writers else "decoding"
        for res in proc.chunks(progress=lambda f, t="": say(0.05 + 0.9 * f, f"{label} ({proc.stats['chunks']}/{proc.n_chunks})")):
            for fmt, w in writers.items():
                if fmt in ("pcd", "e57"):
                    w.append([res.xyz[:, 0], res.xyz[:, 1], res.xyz[:, 2], res.intensity])
                else:
                    w.append(res.xyz, res.intensity, ring=res.ring, return_idx=res.return_idx, t_s=res.t_s)
            bump.add(res)
            del res

        say(0.95, "checking for tripod movement")
        try:
            proc.stats["bump_check"] = bump.result()
        except Exception as e:  # noqa: BLE001 - never lose a conversion to the check
            proc.stats["bump_check"] = {"checked": False, "moved": False, "note": f"check failed: {e}"}
        info["stats"] = proc.stats
        say(0.96, "finishing files")
        written = {}
        for fmt, w in list(writers.items()):
            if fmt == "e57":
                w.close({"extra_string_fields": {"vlpLidarScanInfoJson": json.dumps(info, default=str)}})
            elif fmt == "pcd":
                w.close()
            else:
                w.close(info)
            del writers[fmt]
            os.replace(tmps[fmt], targets[fmt])
            written[fmt] = targets[fmt]
        return written
    except BaseException:
        for w in writers.values():
            w.abort()
        raise


def level_summary(lv: dict | None) -> str:
    """One line for the GUI / CLI about auto-level."""
    if not lv:
        return "not levelled (off)"
    if not lv.get("found"):
        return "not levelled: " + lv.get("reason", "no floor found")
    return f"levelled {lv['tilt_deg']:.2f}° (floor {lv['floor_below_head_m']:.2f} m below)"


def convert(pcap: str, targets: dict, app_mount: dict | None = None, progress=None,
            level: bool = True) -> dict:
    """Convert one scan. targets: {format: output path}. Calibration scans are
    solved instead (targets ignored). level: find the floor first and turn
    the cloud so it is flat (level.py). Returns a report dict."""
    say = progress or (lambda f, t="": None)
    t0 = time.time()
    say(0.0, "reading")
    scan = pipeline.load(pcap)
    scan_dir = os.path.dirname(os.path.abspath(pcap))
    mount, source = mountmod.resolve(scan.header, scan_dir, app_mount)
    report = {"tool": f"vlp_process {__version__}", "scan": pcap, "header": scan.header,
              "footer": scan.footer, "mount_source": source, "processed_at": time.strftime("%Y-%m-%dT%H:%M:%S")}

    if scan.header.get("calibration"):
        start = dict(mountmod.DEFAULT_MOUNT)
        start.update(mountmod.clean(app_mount) or {})
        result = calib.solve(scan, start, progress=lambda f, t="": say(0.05 + 0.9 * f, t))
        report.update({"kind": "calibration", "calibration": result})
        if result["success"]:
            solved = dict(start, **{k: result[k] for k in ("mount_roll_deg", "mount_pitch_deg", "mount_yaw_deg")})
            rec = mountmod.calibration_record(solved, os.path.basename(scan_dir) or pcap, extra={
                "plane_rms_before_mm": result["plane_rms_before_mm"],
                "plane_rms_after_mm": result["plane_rms_after_mm"]})
            report["calibration_record"] = rec
            mountmod.write_calibration(os.path.join(scan_dir, CAL_RESULT_FILE), rec)
    else:
        say(0.02, "fitting clocks")
        rot, lv = None, None
        if level:
            lv = pipeline.find_level(scan, mount, progress=lambda f, t="": say(0.02 + 0.08 * f, "finding the floor"))
            rot = lv.pop("rotation", None)
            report["level"] = lv
        proc = pipeline.Processing(scan, mount, level_rot=rot)
        proc.stats["level"] = lv
        project, name = scan_names(pcap, scan.header)
        info = {"project": project, "scan_name": name, "header": scan.header, "mount_source": source,
                "tool": f"vlp_process {__version__}", "level": lv}
        report["kind"] = "scan"
        start = 0.1 if level else 0.0
        report["outputs"] = write_outputs(proc, scan, targets, info,
                                          progress=lambda f, t="": say(start + (1 - start) * f, t))
        report["stats"] = proc.stats
    report["seconds"] = round(time.time() - t0, 1)
    warnings = []
    bc = (report.get("stats") or {}).get("bump_check") or {}
    if bc.get("moved"):
        report["bump_warning"] = bumpcheck.summary(bc)
        warnings.append(report["bump_warning"])
    if scan.footer is None:
        warnings.append("scan has no footer (power lost mid-scan?); processed what was recorded")
    if warnings:
        report["warning"] = "; ".join(warnings)
    try:
        with open(os.path.join(scan_dir, REPORT_FILE), "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2, default=str)
    except OSError:
        pass  # read-only card etc: the report is a nice-to-have
    say(1.0, "done")
    return report


def preview(pcap: str, app_mount: dict | None = None, max_points: int = 600_000,
            level: bool = False) -> tuple[np.ndarray, np.ndarray, dict]:
    """Low-res cloud for the preview pane: decodes every Nth packet."""
    scan = pipeline.load(pcap)
    m, source = mountmod.resolve(scan.header, os.path.dirname(os.path.abspath(pcap)), app_mount)
    n_pk = scan.n_packets
    est = n_pk * 300  # ~ points per packet that survive
    step = max(1, int(np.ceil(est / max_points)))
    res = pipeline.process(scan, m, packet_step=step)
    info = dict(res.stats, mount_source=source, header=scan.header, footer=scan.footer)
    if level:
        from . import level as levelmod
        lv = levelmod.find_floor(res.xyz)
        if lv["found"]:
            res.xyz = levelmod.apply(res.xyz, levelmod.rotation_to_up(lv["normal"]))
        info["level"] = lv
    return res.xyz.astype(np.float32), res.intensity.astype(np.float32), info
