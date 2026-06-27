#!/usr/bin/env python3
"""Run an automatic arm-length sequence for the x500_variable demo."""

import argparse
import math
import os
import time

from pymavlink import mavutil

from set_x500_variable_arm_length import (
    MIN_EXTENSION_M,
    MAX_EXTENSION_M,
    px4_control_allocation_positions,
    publish_joint_positions,
    rotor_positions,
    update_px4_geometry,
)


DEFAULT_SEQUENCE = (0.0, 0.075, 0.15, 0.0)


class Color:
    RESET = "\033[0m"
    BOLD = "\033[1m"
    GREEN = "\033[32m"
    YELLOW = "\033[33m"
    CYAN = "\033[36m"


def color_text(color: str, text: str) -> str:
    if os.environ.get("NO_COLOR"):
        return text

    return f"{color}{text}{Color.RESET}"


def print_step(message: str) -> None:
    print(color_text(Color.BOLD + Color.CYAN, f"==> {message}"), flush=True)


def print_wait(message: str) -> None:
    print(color_text(Color.YELLOW, f"[WAIT] {message}"), flush=True)


def print_ok(message: str) -> None:
    print(color_text(Color.GREEN, f"[OK] {message}"), flush=True)


def send_gcs_heartbeat(connection) -> None:
    connection.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0,
        0,
        mavutil.mavlink.MAV_STATE_ACTIVE,
    )


def request_message_interval(connection, message_id: int, rate_hz: float) -> None:
    interval_us = 0 if rate_hz <= 0 else int(1_000_000 / rate_hz)
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,
        message_id,
        interval_us,
        0,
        0,
        0,
        0,
        0,
    )


def request_position_telemetry(connection, rate_hz: float = 10.0) -> None:
    connection.mav.request_data_stream_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_POSITION,
        int(rate_hz),
        1,
    )
    request_message_interval(
        connection,
        mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
        rate_hz,
    )
    request_message_interval(
        connection,
        mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
        rate_hz,
    )


def wait_until_airborne(mavlink_url: str, altitude_m: float, timeout_s: float) -> None:
    connection = mavutil.mavlink_connection(mavlink_url)
    deadline = time.monotonic() + timeout_s
    next_report = 0.0
    next_telemetry_request = 0.0
    last_altitude_m = float("nan")
    last_altitude_source = "none"
    recent_message_types: dict[str, int] = {}

    try:
        print_step("Waiting for PX4 heartbeat")
        heartbeat = connection.wait_heartbeat(timeout=10)

        if heartbeat is None:
            raise TimeoutError("Timed out waiting for PX4 MAVLink heartbeat")

        print_ok(
            f"Connected to PX4 heartbeat: system={connection.target_system}, "
            f"component={connection.target_component}"
        )

        while time.monotonic() < deadline:
            now = time.monotonic()

            send_gcs_heartbeat(connection)

            if now >= next_telemetry_request:
                request_position_telemetry(connection)
                next_telemetry_request = now + 5.0

            for _ in range(100):
                message = connection.recv_match(blocking=False)

                if message is None:
                    break

                message_type = message.get_type()
                recent_message_types[message_type] = (
                    recent_message_types.get(message_type, 0) + 1
                )

                if message_type == "GLOBAL_POSITION_INT":
                    last_altitude_m = message.relative_alt / 1000.0
                    last_altitude_source = "GLOBAL_POSITION_INT.relative_alt"

                elif message_type == "LOCAL_POSITION_NED":
                    last_altitude_m = -message.z
                    last_altitude_source = "LOCAL_POSITION_NED.z"

            if now >= next_report:
                altitude_text = (
                    "unknown"
                    if not math.isfinite(last_altitude_m)
                    else f"{last_altitude_m:.2f} m"
                )
                seen_text = ", ".join(
                    f"{name}:{count}"
                    for name, count in sorted(recent_message_types.items())[:6]
                ) or "none"
                print_wait(
                    f"altitude={altitude_text} "
                    f"(target={altitude_m:.1f} m, "
                    f"source={last_altitude_source}, seen={seen_text})"
                )
                recent_message_types.clear()
                next_report = now + 1.0

            if math.isfinite(last_altitude_m) and last_altitude_m >= altitude_m:
                print_ok(
                    f"Airborne altitude reached: {last_altitude_m:.2f} m "
                    f"from {last_altitude_source}"
                )
                return

            time.sleep(0.1)

    finally:
        connection.close()

    raise TimeoutError(
        f"Timed out waiting for vehicle altitude >= {altitude_m:.1f} m; "
        f"last altitude={last_altitude_m:.2f} m, source={last_altitude_source}"
    )


def apply_extension(
    extension_m: float,
    model_name: str,
    px4_udp_port: int,
    gazebo_only: bool,
) -> None:
    positions = rotor_positions(extension_m)
    publish_joint_positions(model_name, extension_m)

    if not gazebo_only:
        update_px4_geometry(
            px4_udp_port,
            px4_control_allocation_positions(extension_m),
        )

    diagonal_m = 2.0 * math.hypot(*positions[0])
    print_ok(
        f"Set extension={extension_m:.3f} m, "
        f"motor-to-motor diagonal={diagonal_m:.3f} m"
    )


def parse_sequence(values: list[float]) -> list[float]:
    sequence = values if values else list(DEFAULT_SEQUENCE)

    for extension_m in sequence:
        if not MIN_EXTENSION_M <= extension_m <= MAX_EXTENSION_M:
            raise argparse.ArgumentTypeError(
                f"extension values must be between {MIN_EXTENSION_M} and {MAX_EXTENSION_M}"
            )

    return sequence


def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Wait until x500_variable is airborne, then cycle arm extension "
            "commands for the variable-arm-length demo."
        )
    )
    parser.add_argument("--model-name", default="x500_variable_0")
    parser.add_argument("--px4-udp-port", type=int, default=14580)
    parser.add_argument("--mavlink-url", default="udpin:127.0.0.1:14540")
    parser.add_argument("--airborne-altitude", type=float, default=1.0)
    parser.add_argument("--wait-timeout", type=float, default=120.0)
    parser.add_argument("--dwell", type=float, default=8.0)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument(
        "--sequence",
        type=float,
        nargs="*",
        default=None,
        help="Extension values in meters. Defaults to 0.0 0.075 0.15 0.0.",
    )
    parser.add_argument(
        "--gazebo-only",
        action="store_true",
        help="Move Gazebo joints without updating PX4 control allocation geometry.",
    )
    args = parser.parse_args()

    if args.repeat < 1:
        parser.error("--repeat must be >= 1")

    sequence = parse_sequence(args.sequence)
    print_step(
        f"Waiting for altitude >= {args.airborne_altitude:.1f} m before moving arms"
    )
    wait_until_airborne(args.mavlink_url, args.airborne_altitude, args.wait_timeout)

    for _ in range(args.repeat):
        for extension_m in sequence:
            apply_extension(
                extension_m,
                args.model_name,
                args.px4_udp_port,
                args.gazebo_only,
            )
            time.sleep(args.dwell)


if __name__ == "__main__":
    main()
