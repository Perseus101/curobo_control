#!/usr/bin/env python3

import os
import shlex
from pathlib import Path

from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node


def find_venv_python() -> str | None:
    """Return the Python interpreter of the activated venv ($VIRTUAL_ENV)."""
    venv = os.environ.get("VIRTUAL_ENV")
    if not venv:
        return None
    python = Path(venv) / "bin" / "python"
    return str(python) if os.access(python, os.X_OK) else None


def generate_launch_description() -> LaunchDescription:
    venv_python = find_venv_python()
    # Running the entry-point script through the venv interpreter bypasses its
    # shebang (/usr/bin/python3 under --symlink-install), so torch etc. resolve.
    prefix = shlex.quote(venv_python) if venv_python else None

    return LaunchDescription(
        [
            LogInfo(
                msg=f"curobo_control: using venv interpreter {venv_python}"
                if venv_python
                else "curobo_control: no venv found, using the script's default interpreter"
            ),
            Node(
                package="joy",
                executable="joy_node",
                name="joy_node",
                output="screen",
            ),
            Node(
                package="curobo_control",
                executable="joy_cmd_vel_node",
                name="joy_cmd_vel_node",
                output="screen",
                prefix=prefix,
            ),
            Node(
                package="curobo_control",
                executable="curobo_control",
                name="curobo_control",
                output="screen",
                prefix=prefix,
            ),
        ]
    )
