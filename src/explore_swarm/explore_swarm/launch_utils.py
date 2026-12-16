"""Helpers for launch files: per-robot params, Gazebo spawn commands."""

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


def gz_spawn_process(world, sdf_path, name, pose, **kwargs):
    """
    Return an ExecuteProcess that spawns an SDF model into a running gz sim world.

    pose has x, y, z (scenario.SpawnPose). Extra kwargs (e.g. condition) go to
    ExecuteProcess. The process exits once the world's create service answers.
    """
    from launch.actions import ExecuteProcess

    req = (
        f'sdf_filename: "{sdf_path}", name: "{name}", '
        f'pose: {{position: {{x: {pose.x}, y: {pose.y}, z: {pose.z}}}}}'
    )
    return ExecuteProcess(
        cmd=[
            'gz', 'service', '-s', f'/world/{world}/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', req,
        ],
        name=f'spawn_{name}',
        output='screen',
        **kwargs,
    )
