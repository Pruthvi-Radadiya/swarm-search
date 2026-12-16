"""Unit tests for explore_swarm.camera_wall (tile rendering, no bag needed)."""

from explore_swarm import camera_wall as cw
import numpy as np
from sensor_msgs.msg import Image


def test_tile_has_role_border_badge_and_size():
    img = np.zeros((240, 320, 3), np.uint8)
    tile = cw.render_tile(img, 'MEDIC ROVER', (255, 215, 0))
    assert tile.shape == (cw.TILE_H, cw.TILE_W, 3)
    # Border pixel bottom-right and badge pixel top-left are the role color (BGR)
    assert tuple(tile[cw.TILE_H - 2, cw.TILE_W // 2]) == (0, 215, 255)
    assert tuple(tile[cw.BORDER_PX + 1, cw.BORDER_PX + 1]) == (0, 215, 255)


def test_tile_without_image_and_grid_size():
    tile = cw.render_tile(None, 'DRONE', cw.DRONE_RGB)
    assert tile.shape == (cw.TILE_H, cw.TILE_W, 3)
    assert cw.compose([tile] * 4).shape == (cw.TILE_H, 4 * cw.TILE_W, 3)  # 1920x360
    assert cw.compose([tile] * 4, 'grid').shape == (2 * cw.TILE_H, 2 * cw.TILE_W, 3)


def test_rgb8_image_is_converted_to_bgr():
    m = Image()
    m.height, m.width, m.encoding, m.step = 1, 2, 'rgb8', 6
    m.data = bytes([255, 0, 0, 0, 0, 255])  # red, blue
    out = cw.image_to_bgr(m)
    assert tuple(out[0, 0]) == (0, 0, 255) and tuple(out[0, 1]) == (255, 0, 0)


def test_slots_follow_scenario_roles():
    titles = [t for _, t, _ in cw.wall_slots(cw.load_scenario())]
    assert titles == ['DRONE', 'SECURITY ROVER', 'MEDIC ROVER', 'MAPPER ROVER']
    assert cw.DRONE_DETECTIONS in cw.RECORD_TOPICS and len(cw.RECORD_TOPICS) == 5
