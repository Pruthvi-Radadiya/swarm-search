#!/usr/bin/env python3
"""
camera_wall.py - turn a mission bag into a "camera wall" video.

    ros2 run explore_swarm camera_wall ~/Videos/swarm-search/mission_<time>
    ros2 run explore_swarm camera_wall <bag> -o cams.mp4 --clock --speed 10
    ros2 run explore_swarm camera_wall <bag> --layout grid

Layouts: strip (default) = the four cameras in one row, 1920x360, the bottom
strip of a 1920x1080 video under RViz and Gazebo; grid = 2x2, 960x720.

Tiles, in this order: drone, then the rovers as listed in the scenario config.
Each tile has a border in the robot's role color (the same colors as Gazebo and
RViz) and a badge with its type: DRONE, SECURITY ROVER, MEDIC ROVER, MAPPER
ROVER. The drone tile shows /drone/camera/detections (detection boxes) while
the scout publishes it (tour only), else the raw /drone/camera/image_raw.

Banners: from /mission_events (who found / cleared which target), the robot's
tile gets a banner for --banner-s seconds of recording (default 45 s, so it is
still ~3 s long after a 15x speed-up) and a thicker border: FOUND ENEMY TARGET
(red), FOUND MEDICAL TARGET (yellow), ENEMY / MEDICAL TARGET CLEARED (green).
Only the first robot to find a target gets the banner. Events happen in
parallel, so the strip shows the ones a single Gazebo close-up misses.

Timing: frames are placed by the bag's receive timestamps, which are wall-clock
time when recorded without --use-sim-time (bringup record:=true). The wall
then plays at the same speed as an OBS screen recording of the same run, so in
the editor the two only need one shift to line up; speed both up by the same
factor. --speed N writes the wall already N times faster.

The bag comes from `ros2 launch launch/phase3/bringup.launch.py record:=true`
(RECORD_TOPICS below). If the run was killed with pkill -9, the bag has no
metadata.yaml: run `ros2 bag reindex <bag>` first.
"""

import argparse
import os

import cv2
import numpy as np
import yaml

from explore_swarm.core.mission_events import MISSION_EVENTS_TOPIC, parse_event
from explore_swarm.scenario import load_scenario

DRONE_DETECTIONS = "/drone/camera/detections"
DRONE_RAW = "/drone/camera/image_raw"
RECORD_TOPICS = [DRONE_DETECTIONS, DRONE_RAW] + [
    f"/{name}/camera/image_raw" for name in load_scenario().rover_names
] + [MISSION_EVENTS_TOPIC]

# Role colors (RGB), same as robot_markers / Gazebo / rviz/phase3.rviz
ROLE_RGB = {"enemy": (230, 40, 40), "medical": (255, 215, 0), None: (40, 120, 235)}
ROLE_TITLE = {"enemy": "SECURITY ROVER", "medical": "MEDIC ROVER", None: "MAPPER ROVER"}
DRONE_RGB = (242, 242, 242)
DRONE_TITLE = "DRONE"

TILE_W, TILE_H = 480, 360  # 4:3 like the 320x240 cameras
LAYOUTS = {"strip": (4, 1), "grid": (2, 2)}  # (columns, rows): 1920x360, 960x720
BORDER_PX = 6
FPS = 30
DETECTIONS_FRESH_S = 0.6  # prefer the boxed drone image while it keeps coming
BG_BGR = (32, 28, 28)
BANNER_S = 45.0  # recording seconds a banner stays up
BANNER_H = 46
BANNER_BORDER_PX = 14  # border width while the tile has a banner
CLASS_RGB = {"enemy": (230, 40, 40), "medical": (255, 215, 0)}
CLEARED_RGB = (40, 170, 70)
SAME_TARGET_M = 0.6  # events this close (same class) are the same target
FONT = cv2.FONT_HERSHEY_DUPLEX


def _bgr(rgb):
    return (rgb[2], rgb[1], rgb[0])


def _text_bgr(rgb):
    """Black text on light badges (yellow, white), white on dark ones."""
    luma = 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2]
    return (20, 20, 20) if luma > 150 else (250, 250, 250)


def image_to_bgr(msg):
    """sensor_msgs/Image (rgb8, bgr8 or mono8) -> HxWx3 BGR array, or None."""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    h, w = msg.height, msg.width
    if msg.encoding in ("rgb8", "bgr8"):
        img = data.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img.copy()
    if msg.encoding == "mono8":
        return cv2.cvtColor(data.reshape(h, msg.step)[:, :w], cv2.COLOR_GRAY2BGR)
    return None


def banner_for(event):
    """(text, rgb) of the banner for a MissionEvent."""
    if event.kind == "found":
        return f"FOUND {event.cls.upper()} TARGET", CLASS_RGB.get(event.cls, (200, 200, 200))
    return f"{event.cls.upper()} TARGET CLEARED", CLEARED_RGB


def event_slot(robot):
    """Tile key of the robot named in an event."""
    return "drone" if robot == "drone" else f"/{robot}/camera/image_raw"


class EventTrack:
    """Mission events in recording time -> active banner per tile."""

    def __init__(self, banner_s=BANNER_S):
        self.banner_ns = int(banner_s * 1e9)
        self.items = []  # (t_ns, slot, text, rgb)
        self._seen = []  # (kind, cls, x, y) already shown

    def add(self, event, t_ns):
        """Add one event; False if that target already had this kind of event."""
        for kind, cls, x, y in self._seen:
            if (kind == event.kind and cls == event.cls
                    and (x - event.x) ** 2 + (y - event.y) ** 2 <= SAME_TARGET_M ** 2):
                return False
        self._seen.append((event.kind, event.cls, event.x, event.y))
        text, rgb = banner_for(event)
        self.items.append((t_ns, event_slot(event.robot), text, rgb))
        return True

    def active(self, t_ns):
        """{slot: (text, rgb)}: the latest banner still up on each tile."""
        out = {}
        for t, slot, text, rgb in self.items:
            if t <= t_ns < t + self.banner_ns:
                out[slot] = (text, rgb)
        return out


def render_tile(img_bgr, title, rgb, clock=None, w=TILE_W, h=TILE_H, banner=None):
    """
    One camera tile: image (or "waiting" panel), role-color border, type badge.

    banner: (text, rgb) for a mission event: a bar across the bottom of the
    tile and a thicker border.
    """
    tile = np.full((h, w, 3), BG_BGR, np.uint8)
    inner_w, inner_h = w - 2 * BORDER_PX, h - 2 * BORDER_PX
    if img_bgr is not None:
        tile[BORDER_PX:BORDER_PX + inner_h, BORDER_PX:BORDER_PX + inner_w] = cv2.resize(
            img_bgr, (inner_w, inner_h), interpolation=cv2.INTER_LINEAR
        )
    else:
        msg = "waiting for camera"
        (tw, _), _ = cv2.getTextSize(msg, FONT, 0.6, 1)
        cv2.putText(tile, msg, ((w - tw) // 2, h // 2), FONT, 0.6, (150, 150, 150), 1,
                    cv2.LINE_AA)
    color = _bgr(rgb)
    if banner is not None:
        text, brgb = banner
        y0 = h - BORDER_PX - BANNER_H
        cv2.rectangle(tile, (0, y0), (w - 1, h - 1), _bgr(brgb), -1)
        (tw, th), _ = cv2.getTextSize(text, FONT, 0.8, 2)
        cv2.putText(tile, text, ((w - tw) // 2, y0 + (BANNER_H + th) // 2), FONT, 0.8,
                    _text_bgr(brgb), 2, cv2.LINE_AA)
    bpx = BANNER_BORDER_PX if banner is not None else BORDER_PX
    cv2.rectangle(tile, (bpx // 2, bpx // 2), (w - 1 - bpx // 2, h - 1 - bpx // 2), color, bpx)
    # Type badge, top-left, filled in the role color
    scale, thick, pad = 0.62, 1, 7
    (tw, th), base = cv2.getTextSize(title, FONT, scale, thick)
    x0, y0 = BORDER_PX, BORDER_PX
    cv2.rectangle(tile, (x0, y0), (x0 + tw + 2 * pad, y0 + th + base + 2 * pad), color, -1)
    cv2.putText(tile, title, (x0 + pad, y0 + pad + th), FONT, scale, _text_bgr(rgb), thick,
                cv2.LINE_AA)
    if clock is not None:
        (cw, ch), _ = cv2.getTextSize(clock, FONT, 0.55, 1)  # top-right: banners use the bottom
        cv2.putText(tile, clock, (w - BORDER_PX - cw - 10, BORDER_PX + ch + 10), FONT, 0.55,
                    (235, 235, 235), 1, cv2.LINE_AA)
    return tile


def compose(tiles, layout="strip"):
    """Four tiles in one row (strip) or a 2x2 grid, row by row."""
    cols, rows = LAYOUTS[layout]
    return np.vstack([np.hstack(tiles[r * cols:(r + 1) * cols]) for r in range(rows)])


def wall_slots(scenario):
    """[(key, title, rgb)]: the drone, then each rover with its role title/color."""
    slots = [("drone", DRONE_TITLE, DRONE_RGB)]
    for r in scenario.rovers[:3]:
        slots.append((f"/{r.name}/camera/image_raw", ROLE_TITLE.get(r.role, r.name),
                      ROLE_RGB.get(r.role, ROLE_RGB[None])))
    return slots


def _mmss(seconds):
    seconds = max(0, int(seconds))
    return f"T+{seconds // 60:02d}:{seconds % 60:02d}"


def _open_reader(bag):
    import rosbag2_py

    meta_path = os.path.join(bag, "metadata.yaml")
    if not os.path.exists(meta_path):
        raise SystemExit(f"{meta_path} missing: run `ros2 bag reindex {bag}` first")
    with open(meta_path) as f:
        storage = yaml.safe_load(f)["rosbag2_bagfile_information"]["storage_identifier"]
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id=storage),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                    output_serialization_format="cdr"),
    )
    return reader


def _writer(path, size):
    for fourcc in ("avc1", "mp4v"):  # H.264 if available (editors like it), else MPEG-4
        w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*fourcc), FPS, size)
        if w.isOpened():
            return w, fourcc
    raise SystemExit(f"cannot open a video writer for {path}")


def build_wall(bag, out, speed=1.0, clock=False, layout="strip", banner_s=BANNER_S, log=print):
    """Read the bag in time order and write the wall video; returns frames written."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    slots = wall_slots(load_scenario())
    keys = [k for k, _, _ in slots]
    reader = _open_reader(bag)
    images = {k: None for k in keys}
    last_det_t = None
    t0 = sim0 = None
    sim_now = 0.0
    frame = None
    dirty = True
    events = EventTrack(banner_s)
    shown = {}  # banners on the current frame
    period_ns = int(1e9 * speed / FPS)  # recording time covered by one output frame
    cols, rows = LAYOUTS[layout]
    writer, fourcc = _writer(out, (cols * TILE_W, rows * TILE_H))
    next_t = None
    n = 0

    def emit_until(t_ns):
        nonlocal frame, dirty, next_t, n, shown
        while next_t is not None and next_t <= t_ns:
            banners = events.active(next_t)
            if banners != shown:
                shown, dirty = banners, True
            if dirty or frame is None:
                stamp = _mmss(sim_now - sim0) if clock and sim0 is not None else None
                frame = compose([
                    render_tile(images[k], title, rgb, stamp if k == "drone" else None,
                                banner=banners.get(k))
                    for k, title, rgb in slots
                ], layout)
                dirty = False
            writer.write(frame)
            n += 1
            next_t += period_ns

    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic not in (DRONE_DETECTIONS, DRONE_RAW, MISSION_EVENTS_TOPIC) and topic not in keys:
            continue
        if t0 is None:
            t0 = next_t = t
        emit_until(t)
        if topic == MISSION_EVENTS_TOPIC:
            ev = parse_event(deserialize_message(data, String).data)
            if ev is not None and events.add(ev, t):
                log(f"  event at +{(t - t0) * 1e-9:6.1f} s: {ev.kind} {ev.cls} by {ev.robot}")
            continue
        msg = deserialize_message(data, Image)
        img = image_to_bgr(msg)
        if img is None:
            continue
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp_s > 0:
            sim_now = stamp_s
            sim0 = stamp_s if sim0 is None else sim0
        if topic == DRONE_DETECTIONS:
            images["drone"], last_det_t, dirty = img, t, True
        elif topic == DRONE_RAW:
            if last_det_t is None or (t - last_det_t) * 1e-9 > DETECTIONS_FRESH_S:
                images["drone"], dirty = img, True
        else:
            images[topic], dirty = img, True
    if next_t is not None:
        emit_until(next_t)  # last frame
        # keep the last banner up for its full time
        last_banner = max((t for t, *_ in events.items), default=None)
        if last_banner is not None:
            emit_until(last_banner + events.banner_ns)
    writer.release()
    if t0 is None:
        raise SystemExit(f"no camera messages in {bag} (topics: {RECORD_TOPICS})")
    log(f"wrote {out}: {cols * TILE_W}x{rows * TILE_H}, {n} frames, {n / FPS:.1f} s "
        f"at {FPS} fps ({fourcc}), speed x{speed:g}")
    return n


def main(args=None):
    p = argparse.ArgumentParser(description="Mission bag -> camera wall video")
    p.add_argument("bag", help="bag folder from bringup record:=true")
    p.add_argument("-o", "--out", help="output .mp4 (default <bag>/camera_wall.mp4)")
    p.add_argument("--speed", type=float, default=1.0,
                   help="write N times faster than recorded (default 1: edit speed later)")
    p.add_argument("--clock", action="store_true",
                   help="mission clock (sim time since the first frame) in the drone tile")
    p.add_argument("--banner-s", type=float, default=BANNER_S,
                   help="recording seconds each found/cleared banner stays up (default 45)")
    p.add_argument("--layout", choices=sorted(LAYOUTS), default="strip",
                   help="strip: 1920x360 row under RViz+Gazebo (default); grid: 2x2 960x720")
    a = p.parse_args(args)
    bag = os.path.abspath(os.path.expanduser(a.bag.rstrip("/")))
    out = a.out or os.path.join(bag, "camera_wall.mp4")
    build_wall(bag, out, speed=a.speed, clock=a.clock, layout=a.layout, banner_s=a.banner_s)


if __name__ == "__main__":
    main()
