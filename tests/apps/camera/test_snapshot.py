import numpy as np
import pytest

from acetele.apps.camera.snapshot import CameraSnapshot


def test_snapshot_detaches_image_data():
    image = np.zeros((2, 3, 3), dtype=np.uint8)
    snapshot = CameraSnapshot(
        images={"front_color": image},
    )

    image[:] = 5
    assert not snapshot.images["front_color"].any()
    with pytest.raises(ValueError):
        snapshot.images["front_color"][0, 0, 0] = 1


def test_decode_real_sense_preview_formats():
    import cv2

    from acetele.apps.camera.ros import decode_image

    depth = np.arange(24, dtype=np.uint16).reshape((4, 6))
    packet = b"\0" * 12 + cv2.imencode(".png", depth)[1].tobytes()
    assert np.array_equal(decode_image(packet, depth=True), depth)
    color = np.zeros((8, 8, 3), dtype=np.uint8)
    jpg = cv2.imencode(".jpg", color)[1].tobytes()
    assert decode_image(jpg, depth=False).shape == color.shape
    with pytest.raises(ValueError, match="PNG"):
        decode_image(jpg, depth=True)
