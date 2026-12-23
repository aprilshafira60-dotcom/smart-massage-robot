"""Command line planning without the GUI.

    ros2 run smm_pijat plan_cli sessions
    ros2 run smm_pijat plan_cli templates
    ros2 run smm_pijat plan_cli import ~/Documents/ros2_scans/scan_20260728_190924.pcd \\
        --panorama ~/Documents/ros2_scans/stitched_20260728_190924.png \\
        --manifest ~/Documents/ros2_scans/scan_session_20260728_190924/manifest.json
    ros2 run smm_pijat plan_cli describe <session folder>
    ros2 run smm_pijat plan_cli plan <session folder> -t relaksasi_punggung bahu
    ros2 topic pub --once /smm/massage/plan_file std_msgs/msg/String "{data: <plan.json>}"
"""

import argparse
import os
import sys
import time

from ..config import load_config, templates_dir
from ..scan.body_model import body_params_from, describe
from ..scan.session import import_cloud, list_sessions, load_session
from .generator import generate_plan
from .library import list_templates


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="plan_cli", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=None)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("sessions", help="daftar sesi scan")
    sub.add_parser("templates", help="daftar template")
    p = sub.add_parser("import", help="buat sesi dari point cloud lama (.pcd)")
    p.add_argument("pcd")
    p.add_argument("--panorama")
    p.add_argument("--manifest")
    p.add_argument("--segmented", action="store_true",
                   help="cloud sudah tanpa kasur (body_*.pcd); otomatis untuk nama body_*")
    p = sub.add_parser("describe", help="landmark sebuah sesi")
    p.add_argument("session")
    p = sub.add_parser("plan", help="buat rencana pijat dari template")
    p.add_argument("session")
    p.add_argument("-t", "--templates", nargs="+", required=True)
    p.add_argument("-o", "--out")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    s = cfg["safety"]

    if args.cmd == "sessions":
        for f in list_sessions(cfg.data_dir):
            print(f)
        return 0
    if args.cmd == "templates":
        tpls, errors = list_templates(templates_dir(), float(s["max_depth_mm"]), float(s["force_limit_n"]))
        for t in tpls:
            print(f"{t.key:22s} {t.name} — {t.description}")
        for e in errors:
            print(f"! {e}", file=sys.stderr)
        return 1 if errors else 0
    if args.cmd == "import":
        segmented = args.segmented or os.path.basename(args.pcd).startswith("body_")
        ses = import_cloud(os.path.expanduser(args.pcd), cfg.data_dir,
                           body_params_from(cfg["body"], {"detect_bed": not segmented}),
                           args.panorama and os.path.expanduser(args.panorama),
                           args.manifest and os.path.expanduser(args.manifest))
        print(ses.folder)
        print("\n".join(describe(ses.model)))
        return 0
    ses = load_session(args.session)
    if args.cmd == "describe":
        print("\n".join(describe(ses.model)))
        return 0
    tpls, errors = list_templates(templates_dir(), float(s["max_depth_mm"]), float(s["force_limit_n"]))
    by_key = {t.key: t for t in tpls}
    missing = [k for k in args.templates if k not in by_key]
    if missing:
        print(f"template tidak ada: {missing} (ada: {sorted(by_key)})", file=sys.stderr)
        return 2
    plan, warnings = generate_plan([by_key[k] for k in args.templates], ses.model,
                                   float(s["max_depth_mm"]), float(s["force_limit_n"]),
                                   float(cfg["body"].get("max_neighbor_mm", 30.0)), ses.folder)
    for w in warnings:
        print(f"! {w}", file=sys.stderr)
    plan.validate(float(s["max_depth_mm"]), float(s["force_limit_n"]))
    out = args.out or os.path.join(ses.plans_dir(), f"plan_{time.strftime('%Y%m%d_%H%M%S')}.json")
    plan.save(out)
    for t in plan.tasks:
        print(f"{t.index + 1:2d}. {t.title:40s} {t.technique:14s} {len(t.geometry()):3d} titik")
    print(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
