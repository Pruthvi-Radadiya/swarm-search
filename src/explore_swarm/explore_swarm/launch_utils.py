"""Helpers for launch files: per-robot params from a shared template."""

import os
import tempfile

ROBOT_NS_PLACEHOLDER = '<robot_ns>'


def render_robot_params(template_path: str, robot_ns: str) -> str:
    """
    Return a params file for one robot, built from a shared template.

    Every ``<robot_ns>`` in the template (frame ids, scan topics, ...) is
    replaced with ``robot_ns`` and the result is written to a temp file.
    A file without the placeholder is returned unchanged, so per-robot
    params files still work.
    """
    with open(template_path, encoding='utf-8') as f:
        text = f.read()
    if ROBOT_NS_PLACEHOLDER not in text:
        return template_path

    out_dir = os.path.join(tempfile.gettempdir(), 'swarm_params')
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, f'{robot_ns}_{os.path.basename(template_path)}')
    with open(out_path, 'w', encoding='utf-8') as f:
        f.write(text.replace(ROBOT_NS_PLACEHOLDER, robot_ns))
    return out_path
