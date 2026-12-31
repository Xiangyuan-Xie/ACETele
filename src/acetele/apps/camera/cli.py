"""Independent preview publisher. Never opens an arm control socket."""

import signal
from threading import Event

from acetele.transport.zmq.options import CurveCredentials

from .camera import (
    CameraApplication,
    CameraOptions,
    RealSenseCameraSource,
    discover_realsense_devices,
)
from .image_transport import ImagePublisher, ImageTransportOptions


def camera_main(args):
    if args.command == "cameras":
        for device in discover_realsense_devices():
            print(device.serial, device.name, device.firmware)
        return
    if bool(args.curve_secret_key) != bool(args.curve_peer_key):
        raise ValueError("CURVE requires both key paths")
    keys = (
        CurveCredentials(args.curve_secret_key, args.curve_peer_key)
        if args.curve_peer_key
        else None
    )
    options = CameraOptions({"front": args.front_serial, "wrist": args.wrist_serial})
    publisher = ImagePublisher(
        ImageTransportOptions(f"tcp://{args.bind_host}:{args.camera_port}", True, curve=keys)
    )
    runner = CameraApplication(RealSenseCameraSource(options), publisher, options)
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    try:
        runner.open()
        runner.run(stop.is_set)
    finally:
        runner.close()
