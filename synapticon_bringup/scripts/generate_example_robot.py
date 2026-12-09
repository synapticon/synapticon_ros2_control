#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2025 Elevate Robotics Inc
# Copyright (c) 2025-2026 Synapticon GmbH
# Copyright (c) 2026 b-robotized GmbH

"""
Create an example robot with as many joints as you like.

It writes two files into the config folder of this package: the robot definition example_<name>.yaml and the
controller configuration example_<name>_controllers.yaml. Joint n sits on the drive at ring position n - 1.
Rebuild the package afterwards, then launch the robot with robot:=<name>.
With --out-dir the files go elsewhere, for example a test bench's own robot for run_hil_tests.py --robot <file>.

Examples:
    python3 scripts/generate_example_robot.py --joints 5
    python3 scripts/generate_example_robot.py --joints 3 --robot gantry --names x_axis,y_axis,z_axis
"""

import argparse
from dataclasses import dataclass
from pathlib import Path
import sys

# Where the files go: the config folder next to this script's folder.
CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"


@dataclass
class Hint:
    """A setting written as a comment, for the reader to switch on."""

    value: object
    note: str = ""


def robot_data(names):
    """The robot definition as data, with a note per key."""
    bus = {
        "master_id": (0, "IgH master, for ethercat_icube"),
        "control_frequency": (
            500,
            "Hz, equal to the update_rate of the controller manager",
        ),
        "readiness_timeout_s": (
            20.0,
            "the time start() gives every drive to send valid data",
        ),
        "network_interface": (
            Hint("eth0"),
            "network interface of the drives, for ethercat_soem",
        ),
        "quick_stop_hold": (
            Hint(False),
            "tests only: no frozen target after a quick stop in impedance mode",
        ),
        "sdo_read_attempts": (
            Hint(5),
            "tries of a bring-up SDO read that gets no valid answer",
        ),
        "sdo_retry_wait_s": (Hint(1.0), "s between those tries"),
        "units_recheck_wait_s": (
            Hint(0.5),
            "s between two reads of each drive's units at bring-up, 0 reads once",
        ),
    }
    command_defaults = {
        "stiffness": (0.4, "Nm/rad"),
        "damping": (0.1, "Nm s/rad"),
        "max_joint_torque": (50.0, "Nm, the torque ceiling of the drive"),
        "keep_last_given": (
            Hint(True),
            "repeat the last given value instead of the default",
        ),
    }
    drive_defaults = {
        "rest_speed_rad_s": (Hint(0.1), "below this speed a joint counts as still"),
        "rest_time_s": (Hint(0.05), "s below that speed before it does"),
        "quick_stop_ramp_wait_s": (
            Hint(3.0),
            "s a ramped stop waits for a still joint before the power goes off",
        ),
        "drive_action_timeout_s": (
            Hint(5.0),
            "s for enable, disable or a drive action to reach its state",
        ),
        "coarse_velocity_step_rad_s": (
            Hint(0.002),
            "bring-up warns about a coarser velocity unit (0x60A9)",
        ),
    }
    joints = [
        {"name": name, "position": position} for position, name in enumerate(names)
    ]
    return {
        "bus": bus,
        "command_defaults": command_defaults,
        "drive_defaults": drive_defaults,
        "joints": joints,
    }


JOINT_KEYS_HELP = """\
command_defaults fills the stiffness, damping and max_joint_torque wherever a command leaves them out.
Impedance joints need all three, from here or from their own entry.
drive_defaults tunes when a joint counts as still and the time limits of the drive logic.

Each joint needs a name. The other keys are optional:
  position          ring position of its drive on the bus (default 0)
  alias             EtherCAT alias, only 0 works: drives are found by ring position
  slave_config      slave_config file of the drive (default: the launch argument slave_config)
  stiffness         Nm/rad, damping Nm s/rad, max_joint_torque Nm: this joint's own command defaults
  rest_speed_rad_s, quick_stop_ramp_wait_s, coarse_velocity_step_rad_s: this joint's own drive defaults
  energize: false   read and report the drive, but never power it
  invert: true      flip position, velocity and effort, for a drive mounted the other way round"""

CONTROLLER_TYPES = {
    "joint_state_broadcaster": ("joint_state_broadcaster/JointStateBroadcaster", ""),
    "drive_controller": (
        "synapticon_controllers/DriveController",
        "drive states, drive actions, fault reaction",
    ),
    "ethercat_bus_monitor_controller": (
        "synapticon_controllers/EthercatBusMonitorController",
        "bus health on /diagnostics",
    ),
    "forward_position_controller": (
        "forward_command_controller/ForwardCommandController",
        "commands in CSP",
    ),
    "forward_velocity_controller": (
        "forward_command_controller/ForwardCommandController",
        "commands in CSV",
    ),
    "motor_command_controller": (
        "synapticon_controllers/MotorCommandController",
        "commands in impedance mode",
    ),
}


# Longest line of a generated file.
LINE_LIMIT = 120
# The example launch overrides these joint lists, because they change when it runs a robot without its transmissions.
SET_BY_LAUNCH = "the example launch sets it from the robot definition"


def controller_data(names):
    """The controller configuration as data, with a note per key."""
    manager = {
        "update_rate": (500, "Hz, equal to control_frequency of the robot definition"),
        "lock_memory": (
            True,
            "keep the process in RAM, so it never waits for the disk",
        ),
        "thread_priority": (60, "real-time priority of the control loop"),
        "cpu_affinity": (1, "the CPU core that runs the control loop"),
        "hardware_components_initial_state": {
            "shutdown_on_initial_state_failure": (
                False,
                "keep running when the hardware fails to start",
            ),
        },
    }
    for controller, (kind, note) in CONTROLLER_TYPES.items():
        manager[controller] = ({"type": kind}, note)
    return {
        "controller_manager": {"ros__parameters": manager},
        "joint_state_broadcaster": {
            "ros__parameters": {
                "joints": (names, SET_BY_LAUNCH),
                "interfaces": (
                    ["position", "velocity", "effort"],
                    "the joint motion only, the drive states are on drive_status",
                ),
            }
        },
        "drive_controller": {
            "ros__parameters": {
                "joints": (names, SET_BY_LAUNCH),
                "fault_reaction": (
                    Hint({"enabled": True}),
                    "quick stop all joints when one fails",
                ),
            }
        },
        "forward_position_controller": {
            "ros__parameters": {"joints": names, "interface_name": "position"}
        },
        "forward_velocity_controller": {
            "ros__parameters": {"joints": names, "interface_name": "velocity"}
        },
        "motor_command_controller": {"ros__parameters": {"joints": names}},
    }


def scalar(value):
    """A value in YAML notation."""
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def flow(items, indent, width=118):
    """A list of names in brackets, wrapped to `width` characters."""
    lines, line = [], "["
    for item in items:
        if len(line) + len(item) + 2 > width - indent and line != "[":
            lines.append(line.rstrip())
            line = " " * (indent + 2)
        line += item + ", "
    lines.append(line[:-2] + "]")
    return "\n".join(lines)


def yaml_lines(data, indent=0):
    """
    The lines of `data` in YAML, with the notes as comments.

    A value may be (value, note). A Hint becomes a commented-out line.
    """
    pad = " " * indent
    lines = []
    for key, item in data.items():
        value, note = item if isinstance(item, tuple) else (item, "")
        comment = f"  # {note}" if note else ""
        if isinstance(value, Hint):
            if isinstance(value.value, dict):
                lines.append(f"{pad}# {key}:{comment}")
                lines += [f"{pad}#   {k}: {scalar(v)}" for k, v in value.value.items()]
            else:
                lines.append(f"{pad}# {key}: {scalar(value.value)}{comment}")
        elif isinstance(value, dict):
            lines.append(f"{pad}{key}:{comment}")
            lines += yaml_lines(value, indent + 2)
        elif isinstance(value, list) and value and isinstance(value[0], dict):
            lines.append(f"{pad}{key}:{comment}")
            for entry in value:
                lines.append(
                    pad
                    + "  - {"
                    + ", ".join(f"{k}: {scalar(v)}" for k, v in entry.items())
                    + "}"
                )
        elif isinstance(value, list):
            text = f"{pad}{key}: {flow(value, len(pad) + len(key) + 2)}"
            # A note that would make the last line too long goes on a line of its own, above the key.
            if len(text.splitlines()[-1] + comment) > LINE_LIMIT:
                lines.append(f"{pad}# {note}")
                comment = ""
            lines.append(text + comment)
        else:
            lines.append(f"{pad}{key}: {scalar(value)}{comment}")
    return lines


def document(header, data):
    """A YAML file: the header as comments, then the data."""
    comments = "".join(f"# {line}".rstrip() + "\n" for line in header.splitlines())
    sections = ["\n".join(yaml_lines({key: value})) for key, value in data.items()]
    return comments + "\n" + "\n\n".join(sections) + "\n"


def robot_definition(name, names):
    """The text of example_<name>.yaml for joints `names`."""
    header = (
        f"Example robot '{name}' with {len(names)} joint(s), made by generate_example_robot.py.\n"
        f"Its controllers are in example_{name}_controllers.yaml.\n\n{JOINT_KEYS_HELP}"
    )
    return document(header, robot_data(names))


def controller_config(name, names):
    """The text of example_<name>_controllers.yaml for joints `names`."""
    header = (
        f"Controllers of the example robot '{name}', made by generate_example_robot.py.\n"
        f"The joint lists follow example_{name}.yaml. forward_position_controller takes one position in rad per\n"
        "joint, forward_velocity_controller one velocity in rad/s per joint, and motor_command_controller takes\n"
        "synapticon_control_msgs/MotorCommand."
    )
    return document(header, controller_data(names))


def joint_names(count, given):
    """The joint names: the comma separated `given` ones, or joint_1 to joint_<count>."""
    if given is None:
        return [f"joint_{number}" for number in range(1, count + 1)]
    names = [name.strip() for name in given.split(",") if name.strip()]
    if len(names) != count:
        raise ValueError(f"--names lists {len(names)} name(s) for --joints {count}")
    return names


def write(path, text):
    """Write `text` to `path`, creating its folder when needed."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    print(f"Created {path}")


def parse(argv):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--joints", type=int, required=True, help="how many joints, at least 1"
    )
    parser.add_argument(
        "--robot",
        help="the robot's name for robot:= and the file names (default: <joints>dof)",
    )
    parser.add_argument(
        "--names", help="comma separated joint names (default: joint_1, joint_2, ...)"
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        help="write both files here instead of the config folder of this package, for example for a test bench",
    )
    parser.add_argument("--force", action="store_true", help="replace files that exist")
    return parser.parse_args(argv)


def main(argv=None):
    """Write both files. Exit code 0 on success, 1 when a file exists, 2 when the robot cannot be made."""
    args = parse(argv)
    try:
        if args.joints < 1:
            raise ValueError("--joints needs at least 1 joint")
        names = joint_names(args.joints, args.names)
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    name = args.robot or f"{args.joints}dof"
    folder = args.out_dir or CONFIG_DIR
    robot_file = folder / f"example_{name}.yaml"
    files = {
        robot_file: robot_definition(name, names),
        folder / f"example_{name}_controllers.yaml": controller_config(name, names),
    }
    # Both files are checked before either is written, so that they always come as a matching pair.
    existing = [path for path in files if path.exists()]
    if existing and not args.force:
        for path in existing:
            print(
                f"{path} is already there, left as it is (--force overwrites).",
                file=sys.stderr,
            )
        return 1
    for path, text in files.items():
        write(path, text)
    if args.out_dir:
        print(
            f"Next: run the hardware tests with run_hil_tests.py --robot {robot_file.resolve()}"
        )
    else:
        print(
            f"Next: rebuild the package and start the robot with "
            f"ros2 launch synapticon_bringup example_synapticon.launch.py robot:={name}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
