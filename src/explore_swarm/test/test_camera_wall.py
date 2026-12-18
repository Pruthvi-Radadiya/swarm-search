"""Unit tests for explore_swarm.camera_wall (tile rendering, no bag needed)."""

from explore_swarm import camera_wall as cw
from explore_swarm.core.mission_events import format_event, parse_event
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
    assert cw.DRONE_DETECTIONS in cw.RECORD_TOPICS and len(cw.RECORD_TOPICS) == 6
    assert cw.MISSION_EVENTS_TOPIC in cw.RECORD_TOPICS


def test_mission_event_round_trip_and_junk():
    ev = parse_event(format_event('found', 'medical', 'TB3_3', -6.0, 3.0))
    assert ev == ('found', 'medical', 'TB3_3', -6.0, 3.0)
    assert parse_event('hello world') is None
    assert parse_event('found enemy drone x 1.0') is None


def test_event_track_first_finder_only_and_banner_time():
    track = cw.EventTrack(banner_s=10)
    s = 1_000_000_000
    assert track.add(parse_event('found enemy drone 4.88 2.93'), 5 * s)
    assert not track.add(parse_event('found enemy TB3_3 4.90 2.90'), 6 * s)  # same target
    assert track.add(parse_event('cleared enemy TB3_1 4.88 2.93'), 20 * s)
    assert track.active(4 * s) == {}
    assert track.active(7 * s) == {'drone': ('FOUND ENEMY TARGET', cw.CLASS_RGB['enemy'])}
    assert track.active(16 * s) == {}
    assert track.active(21 * s) == {
        '/TB3_1/camera/image_raw': ('ENEMY TARGET CLEARED', cw.CLEARED_RGB)}


def test_banner_draws_bar_and_thick_border():
    img = np.zeros((240, 320, 3), np.uint8)
    tile = cw.render_tile(img, 'MAPPER ROVER', (40, 120, 235),
                          banner=('FOUND MEDICAL TARGET', cw.CLASS_RGB['medical']))
    # bar near the bottom, left edge inside the border, is the banner color (BGR)
    y = cw.TILE_H - cw.BANNER_BORDER_PX - 4
    assert tuple(tile[y, cw.BANNER_BORDER_PX + 2]) == (0, 215, 255)
    # border is thicker than without a banner
    assert tuple(tile[cw.TILE_H // 2, cw.BANNER_BORDER_PX - 2]) == (235, 120, 40)
