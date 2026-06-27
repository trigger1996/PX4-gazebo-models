#!/usr/bin/env python3
"""Synchronize Gazebo arm extension and PX4 rotor geometry for x500_variable."""

import argparse
import math
import subprocess
import time

from pymavlink import mavutil


BASE_COORDINATE_M = 0.21584434495719362
MIN_EXTENSION_M = 0.0
MAX_EXTENSION_M = 0.15
SQRT_HALF = math.sqrt(0.5)


def publish_joint_positions(model_name: str, extension_m: float) -> None:
    joint_topics = [
        *(f"arm_{index}" for index in range(4)),
        *(f"ring_rotor_body_part_{index}" for index in range(4)),
    ]

    for topic in joint_topics:
        subprocess.run(
            [
                "gz",
                "topic",
                "-t",
                f"/model/{model_name}/{topic}",
                "-m",
                "gz.msgs.Double",
                "-p",
                f"data: {extension_m}",
            ],
            check=True,
        )


def rotor_positions(extension_m: float) -> list[tuple[float, float]]:
    """Gazebo model rotor positions in the model frame."""
    offset = BASE_COORDINATE_M + extension_m * SQRT_HALF
    return [
        (offset, -offset),
        (-offset, offset),
        (offset, offset),
        (-offset, -offset),
    ]


def px4_control_allocation_positions(extension_m: float) -> list[tuple[float, float]]:
    """PX4 CA rotor positions for the same physical rotors.

    Gazebo's model-frame lateral axis is opposite to the PX4 control allocation
    convention used by the stock gz_x500 airframe, so CA_ROTOR*_PY is inverted.
    """
    return [(position_x, -position_y) for position_x, position_y in rotor_positions(extension_m)]


def update_px4_geometry(px4_udp_port: int, positions: list[tuple[float, float]]) -> None:
    connection = mavutil.mavlink_connection(f"udpout:127.0.0.1:{px4_udp_port}")

    for index, (position_x, position_y) in enumerate(positions):
        for suffix, value in (("PX", position_x), ("PY", position_y)):
            parameter_name = f"CA_ROTOR{index}_{suffix}".encode("ascii")
            connection.mav.param_set_send(
                1,
                1,
                parameter_name,
                value,
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
            time.sleep(0.03)

    connection.close()


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Set the synchronized x500_variable arm extension while SITL is running."
    )
    parser.add_argument(
        "extension_m",
        type=float,
        help="Radial extension relative to the default geometry, in meters.",
    )
    parser.add_argument("--model-name", default="x500_variable_0")
    parser.add_argument("--px4-udp-port", type=int, default=14580)
    parser.add_argument(
        "--gazebo-only",
        action="store_true",
        help="Move Gazebo joints without updating the PX4 control allocation geometry.",
    )
    args = parser.parse_args()

    if not MIN_EXTENSION_M <= args.extension_m <= MAX_EXTENSION_M:
        parser.error(
            f"extension_m must be between {MIN_EXTENSION_M} and {MAX_EXTENSION_M}"
        )

    publish_joint_positions(args.model_name, args.extension_m)

    if not args.gazebo_only:
        update_px4_geometry(
            args.px4_udp_port,
            px4_control_allocation_positions(args.extension_m),
        )

    positions = rotor_positions(args.extension_m)
    diagonal_m = 2.0 * math.hypot(*positions[0])
    print(
        f"Set extension={args.extension_m:.3f} m, "
        f"motor-to-motor diagonal={diagonal_m:.3f} m"
    )


if __name__ == "__main__":
    main()
