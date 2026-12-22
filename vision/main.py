"""Entry point: python -m vision.main --weights best.pt [--source 1] [--ip ...]."""

from __future__ import annotations

import argparse
import logging
import os
import sys

from vision.camera import open_camera, parse_source
from vision.detector import LoopConfig, run
from vision.udp_communication import CommandLink

DEFAULT_ROBOT_IP = "192.168.137.72"  # ESP8266 address on the Windows hotspot (2024 setup)
DEFAULT_PORT = 4210

log = logging.getLogger("vision")


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="YOLOv8 traffic-sign detection -> robot commands over UDP")
    p.add_argument("--weights", required=True, help="trained YOLOv8 weights (best.pt)")
    p.add_argument("--source", default="1", help="camera index, video file or stream URL")
    p.add_argument("--ip", default=os.environ.get("ROBOT_IP", DEFAULT_ROBOT_IP))
    p.add_argument("--port", type=int, default=DEFAULT_PORT, help="UDP port (env ROBOT_PORT)")
    p.add_argument("--conf", type=float, default=0.8, help="detection confidence threshold")
    p.add_argument("--confirm-frames", type=int, default=3)
    p.add_argument("--release-frames", type=int, default=5)
    p.add_argument("--dry-run", action="store_true", help="log commands instead of sending them")
    p.add_argument("--no-show", action="store_true", help="do not open a preview window")
    p.add_argument("--save-dir", help="save the annotated frame that triggered each command here")
    return p


def validate(args: argparse.Namespace) -> str | None:
    """Return an error message for invalid arguments, else None."""
    if not os.path.isfile(args.weights):
        return f"weights file not found: {args.weights}"
    if not 0.0 < args.conf <= 1.0:
        return "--conf must be in (0, 1]"
    if not 0 < args.port < 65536:
        return "--port must be in 1..65535"
    if args.confirm_frames < 1 or args.release_frames < 1:
        return "--confirm-frames and --release-frames must be >= 1"
    return None


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    env_port = os.environ.get("ROBOT_PORT")
    if env_port is not None:
        if not env_port.isdigit():
            parser.error(f"ROBOT_PORT must be a number, got {env_port!r}")
        parser.set_defaults(port=int(env_port))
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    error = validate(args)
    if error:
        log.error(error)
        return 2

    from ultralytics import YOLO

    model = YOLO(args.weights)
    cap = open_camera(parse_source(args.source))
    cfg = LoopConfig(
        args.conf, args.confirm_frames, args.release_frames, show=not args.no_show, save_dir=args.save_dir
    )
    if args.dry_run:
        run(cap, model, None, cfg)
    else:
        with CommandLink(args.ip, args.port) as link:
            run(cap, model, link, cfg)
    return 0


if __name__ == "__main__":
    sys.exit(main())
