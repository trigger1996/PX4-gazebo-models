#!/usr/bin/env python3
"""Launch PX4 SITL and run the x500_variable ring-rotor demo."""

import argparse
import math
import os
import signal
import subprocess
import sys
import time

from pymavlink import mavutil

from demo_x500_variable_arm_length import (
    apply_extension,
)


POSITION_TARGET_TYPEMASK_POSITION_YAW = 2552
DEFAULT_HOVER_SEQUENCE = (0.0, 0.075, 0.15, 0.0)
DEFAULT_CIRCLE_EXTENSION_MIN = 0.0
DEFAULT_CIRCLE_EXTENSION_MAX = 0.15
TELEMETRY_RATE_HZ = 10
PX4_FORCE_ARM_MAGIC = 21196
COMMANDER_PARAM_REFRESH_S = 1.2


class Color:
    RESET = "\033[0m"
    BOLD = "\033[1m"
    DIM = "\033[2m"
    RED = "\033[31m"
    GREEN = "\033[32m"
    YELLOW = "\033[33m"
    BLUE = "\033[34m"
    MAGENTA = "\033[35m"
    CYAN = "\033[36m"


def color_text(color: str, text: str) -> str:
    if os.environ.get("NO_COLOR"):
        return text

    return f"{color}{text}{Color.RESET}"


def print_step(message: str) -> None:
    print(color_text(Color.BOLD + Color.CYAN, f"==> {message}"), flush=True)


def print_ok(message: str) -> None:
    print(color_text(Color.GREEN, f"[OK] {message}"), flush=True)


def print_wait(message: str) -> None:
    print(color_text(Color.YELLOW, f"[WAIT] {message}"), flush=True)


def print_warn(message: str) -> None:
    print(color_text(Color.MAGENTA, f"[INFO] {message}"), flush=True)


def print_error(message: str) -> None:
    print(color_text(Color.RED, f"[ERROR] {message}"), flush=True)


def start_sitl(command: list[str]) -> subprocess.Popen:
    print_step(f"Starting SITL: {' '.join(command)}")
    return subprocess.Popen(command, stdin=subprocess.PIPE, preexec_fn=os.setsid)


def stop_sitl(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return

    os.killpg(os.getpgid(process.pid), signal.SIGINT)

    try:
        process.wait(timeout=10)

    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(process.pid), signal.SIGTERM)


def wait_for_heartbeat(
    mavlink_url: str,
    process: subprocess.Popen,
    timeout_s: float,
):
    deadline = time.monotonic() + timeout_s
    connection = mavutil.mavlink_connection(mavlink_url)

    while time.monotonic() < deadline:
        if process.poll() is not None:
            connection.close()
            raise RuntimeError(f"SITL exited early with code {process.returncode}")

        heartbeat = connection.wait_heartbeat(timeout=1)

        if heartbeat is not None:
            print_ok(
                f"Connected to PX4 heartbeat: system={connection.target_system}, "
                f"component={connection.target_component}"
            )
            return connection

    connection.close()
    raise TimeoutError("Timed out waiting for PX4 MAVLink heartbeat")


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


def request_position_telemetry(connection, rate_hz: float = TELEMETRY_RATE_HZ) -> None:
    print_step(f"Requesting position telemetry at {rate_hz:.0f} Hz")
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


def wait_armed(connection, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline:
        heartbeat = connection.recv_match(type="HEARTBEAT", blocking=True, timeout=1)

        if heartbeat is None:
            continue

        armed = (
            heartbeat.base_mode
            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        ) != 0

        if armed:
            print_ok("Vehicle armed")
            return

    raise TimeoutError("Timed out waiting for vehicle to arm")


def set_px4_param(
    connection,
    name: str,
    value: float,
    param_type: int,
    timeout_s: float = 3.0,
) -> None:
    encoded_name = name.encode("ascii")
    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline:
        connection.mav.param_set_send(
            connection.target_system,
            connection.target_component,
            encoded_name,
            value,
            param_type,
        )

        while time.monotonic() < deadline:
            message = connection.recv_match(
                type="PARAM_VALUE",
                blocking=True,
                timeout=0.25,
            )

            if message is None:
                break

            param_id = message.param_id

            if isinstance(param_id, bytes):
                param_id = param_id.decode("ascii", errors="ignore")

            param_id = param_id.rstrip("\x00")

            if param_id == name and math.isclose(
                float(message.param_value),
                float(value),
                rel_tol=0.0,
                abs_tol=1e-4,
            ):
                return

    raise TimeoutError(f"Timed out setting PX4 parameter {name}={value}")


def configure_demo_params(connection) -> None:
    print_step("Configuring PX4 parameters for the demo")
    set_px4_param(connection, "NAV_DLL_ACT", 0, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    set_px4_param(connection, "COM_RCL_EXCEPT", 4, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    set_px4_param(connection, "CBRK_SUPPLY_CHK", 894281, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    set_px4_param(connection, "COM_LOW_BAT_ACT", 0, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    set_px4_param(connection, "MIS_TAKEOFF_ALT", 4.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    set_px4_param(connection, "MPC_THR_HOVER", 0.45, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    print_wait("Waiting for commander to refresh updated parameters")
    time.sleep(COMMANDER_PARAM_REFRESH_S)
    print_ok("PX4 demo parameters sent")


def send_position_setpoint(
    connection,
    x_m: float,
    y_m: float,
    z_m: float,
    yaw_rad: float,
) -> None:
    connection.mav.set_position_target_local_ned_send(
        int(time.monotonic() * 1000) & 0xFFFFFFFF,
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        POSITION_TARGET_TYPEMASK_POSITION_YAW,
        x_m,
        y_m,
        z_m,
        0,
        0,
        0,
        0,
        0,
        0,
        yaw_rad,
        0,
    )


def stream_position(
    connection,
    x_m: float,
    y_m: float,
    z_m: float,
    yaw_rad: float,
    duration_s: float,
    rate_hz: float,
) -> None:
    end_time = time.monotonic() + duration_s
    interval_s = 1.0 / rate_hz

    while time.monotonic() < end_time:
        send_gcs_heartbeat(connection)
        send_position_setpoint(connection, x_m, y_m, z_m, yaw_rad)
        time.sleep(interval_s)


def arm_for_offboard(
    connection,
    arm_timeout_s: float,
    force_arm_after_checks: bool,
) -> None:
    print_step("Arming for Offboard position control")
    deadline = time.monotonic() + arm_timeout_s
    normal_arm_deadline = time.monotonic() + min(10.0, arm_timeout_s)
    force_arm = False

    while time.monotonic() < deadline:
        send_gcs_heartbeat(connection)

        if (
            force_arm_after_checks
            and not force_arm
            and time.monotonic() >= normal_arm_deadline
        ):
            force_arm = True
            print_warn(
                "Preflight checks still block arming; using PX4 force-arm "
                "for this SITL demo"
            )

        connection.mav.command_long_send(
            connection.target_system,
            connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            PX4_FORCE_ARM_MAGIC if force_arm else 0,
            0,
            0,
            0,
            0,
            0,
        )

        try:
            wait_armed(connection, 3.0)
            break

        except TimeoutError:
            if force_arm:
                print_wait("Force arm not accepted yet; retrying...")

            else:
                print_wait("Arm not accepted yet; waiting for preflight checks...")

    else:
        raise TimeoutError("Timed out waiting for vehicle to arm")


def enter_offboard(
    connection,
    target_altitude_m: float,
    rate_hz: float,
) -> None:
    print_step(
        f"Priming Offboard setpoints at {target_altitude_m:.1f} m target altitude"
    )
    stream_position(connection, 0.0, 0.0, -target_altitude_m, 0.0, 2.0, rate_hz)
    connection.set_mode("OFFBOARD")
    print_ok("Requested OFFBOARD mode")


def heartbeat_status(message) -> str:
    armed = (
        message.base_mode
        & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
    ) != 0
    mode = mavutil.mode_string_v10(message)
    arm_state = "armed" if armed else "disarmed"

    return f"mode={mode}, {arm_state}"


def wait_until_airborne(args: argparse.Namespace, connection) -> None:
    print_step(f"Waiting for altitude >= {args.airborne_altitude:.1f} m")
    deadline = time.monotonic() + args.wait_timeout
    next_report = 0.0
    next_telemetry_request = 0.0
    last_altitude_m = float("nan")
    last_altitude_source = "none"
    last_heartbeat_status = "heartbeat not received yet"
    recent_message_types: dict[str, int] = {}

    while time.monotonic() < deadline:
        now = time.monotonic()

        if now >= next_telemetry_request:
            request_position_telemetry(connection)
            next_telemetry_request = now + 5.0

        stream_position(
            connection,
            0.0,
            0.0,
            -args.takeoff_altitude,
            0.0,
            0.2,
            args.setpoint_rate,
        )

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

            elif message_type == "HEARTBEAT":
                last_heartbeat_status = heartbeat_status(message)

        if now >= next_report:
            remaining_s = max(0.0, deadline - now)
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
                f"(target={args.airborne_altitude:.1f} m, "
                f"source={last_altitude_source}, {last_heartbeat_status}, "
                f"seen={seen_text}, timeout in {remaining_s:.0f}s)"
            )
            recent_message_types.clear()
            next_report = now + 1.0

        if (
            math.isfinite(last_altitude_m)
            and last_altitude_m >= args.airborne_altitude
        ):
            print_ok(
                f"Airborne altitude reached: {last_altitude_m:.2f} m "
                f"from {last_altitude_source}"
            )
            return

    altitude_text = (
        "unknown"
        if not math.isfinite(last_altitude_m)
        else f"{last_altitude_m:.2f} m"
    )
    raise TimeoutError(
        f"Timed out waiting for altitude >= {args.airborne_altitude:.1f} m; "
        f"last altitude={altitude_text}, source={last_altitude_source}, "
        f"{last_heartbeat_status}"
    )


def run_hover_extension_demo(args: argparse.Namespace, connection) -> None:
    print_step("Stage 1: hover and change arm length")
    print_wait(f"Settling hover for {args.hover_settle:.1f}s")
    stream_position(
        connection,
        0.0,
        0.0,
        -args.takeoff_altitude,
        0.0,
        args.hover_settle,
        args.setpoint_rate,
    )

    for extension_m in args.hover_sequence:
        print_step(f"Hover extension command: {extension_m:.3f} m")
        apply_extension(
            extension_m,
            args.model_name,
            args.px4_udp_port,
            args.gazebo_only,
        )
        stream_position(
            connection,
            0.0,
            0.0,
            -args.takeoff_altitude,
            0.0,
            args.hover_extension_dwell,
            args.setpoint_rate,
        )


def run_circle_extension_demo(args: argparse.Namespace, connection) -> None:
    print_step("Stage 2: fly a circle while changing arm length")
    start_time = time.monotonic()
    next_extension_update = start_time
    next_progress_report = start_time
    interval_s = 1.0 / args.setpoint_rate
    extension_mid = 0.5 * (args.circle_extension_min + args.circle_extension_max)
    extension_amp = 0.5 * (args.circle_extension_max - args.circle_extension_min)

    while True:
        now = time.monotonic()
        elapsed = now - start_time

        if elapsed > args.circle_duration:
            break

        phase = 2.0 * math.pi * elapsed / args.circle_period
        x_m = args.circle_radius * math.cos(phase)
        y_m = args.circle_radius * math.sin(phase)
        yaw_rad = phase + math.pi / 2.0
        send_gcs_heartbeat(connection)
        send_position_setpoint(
            connection,
            x_m,
            y_m,
            -args.takeoff_altitude,
            yaw_rad,
        )

        if now >= next_extension_update:
            extension_m = extension_mid + extension_amp * math.sin(phase)
            apply_extension(
                extension_m,
                args.model_name,
                args.px4_udp_port,
                args.gazebo_only,
            )
            next_extension_update = now + args.arm_update_interval

        if now >= next_progress_report:
            print_wait(
                f"circle progress={elapsed:.1f}/{args.circle_duration:.1f}s, "
                f"setpoint=({x_m:.2f}, {y_m:.2f}, {-args.takeoff_altitude:.2f}), "
                f"yaw={yaw_rad:.2f} rad"
            )
            next_progress_report = now + 5.0

        time.sleep(interval_s)


def finish_demo(args: argparse.Namespace, connection) -> None:
    print_step("Stage 3: return to center hover")
    apply_extension(0.0, args.model_name, args.px4_udp_port, args.gazebo_only)
    stream_position(
        connection,
        0.0,
        0.0,
        -args.takeoff_altitude,
        0.0,
        args.final_hover,
        args.setpoint_rate,
    )


def run_demo(args: argparse.Namespace, sitl_process: subprocess.Popen) -> None:
    connection = wait_for_heartbeat(
        args.mavlink_url,
        sitl_process,
        args.heartbeat_timeout,
    )

    try:
        configure_demo_params(connection)

        if args.no_takeoff:
            print_step("Waiting for manual takeoff before arm-length demo")
            stream_position(
                connection,
                0.0,
                0.0,
                -args.takeoff_altitude,
                0.0,
                2.0,
                args.setpoint_rate,
            )

        else:
            arm_for_offboard(
                connection,
                args.arm_timeout,
                args.force_arm_after_checks,
            )
            enter_offboard(connection, args.takeoff_altitude, args.setpoint_rate)

        wait_until_airborne(args, connection)

        run_hover_extension_demo(args, connection)
        run_circle_extension_demo(args, connection)
        finish_demo(args, connection)

    finally:
        connection.close()


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Single-terminal launcher for the PX4 x500_variable ring-rotor demo."
        )
    )
    parser.add_argument("--model-name", default="x500_variable_0")
    parser.add_argument("--px4-udp-port", type=int, default=14580)
    parser.add_argument(
        "--mavlink-url",
        default="udpin:127.0.0.1:14540",
        help="MAVLink connection used for telemetry and commands.",
    )
    parser.add_argument("--heartbeat-timeout", type=float, default=90.0)
    parser.add_argument("--arm-timeout", type=float, default=90.0)
    parser.add_argument("--takeoff-altitude", type=float, default=4.0)
    parser.add_argument("--airborne-altitude", type=float, default=2.0)
    parser.add_argument("--wait-timeout", type=float, default=120.0)
    parser.add_argument(
        "--hover-sequence",
        type=float,
        nargs="*",
        default=list(DEFAULT_HOVER_SEQUENCE),
        help="Hover-stage extension values in meters.",
    )
    parser.add_argument("--hover-settle", type=float, default=4.0)
    parser.add_argument("--hover-extension-dwell", type=float, default=4.0)
    parser.add_argument("--circle-radius", type=float, default=2.0)
    parser.add_argument("--circle-duration", type=float, default=45.0)
    parser.add_argument("--circle-period", type=float, default=15.0)
    parser.add_argument("--circle-extension-min", type=float, default=DEFAULT_CIRCLE_EXTENSION_MIN)
    parser.add_argument("--circle-extension-max", type=float, default=DEFAULT_CIRCLE_EXTENSION_MAX)
    parser.add_argument("--arm-update-interval", type=float, default=1.0)
    parser.add_argument("--setpoint-rate", type=float, default=20.0)
    parser.add_argument("--final-hover", type=float, default=5.0)
    parser.add_argument(
        "--no-takeoff",
        action="store_true",
        help="Start SITL and wait for manual takeoff instead of arming automatically.",
    )
    parser.add_argument(
        "--gazebo-only",
        action="store_true",
        help="Move Gazebo joints without updating PX4 control allocation geometry.",
    )
    parser.add_argument(
        "--exit-after-demo",
        action="store_true",
        help="Stop SITL when the arm-length sequence finishes.",
    )
    parser.add_argument(
        "--no-force-arm-after-checks",
        dest="force_arm_after_checks",
        action="store_false",
        help=(
            "Do not use PX4 force-arm after normal arming is blocked by "
            "SITL-only preflight checks."
        ),
    )
    parser.set_defaults(force_arm_after_checks=True)
    args = parser.parse_args()

    if args.setpoint_rate <= 0:
        parser.error("--setpoint-rate must be > 0")

    if args.arm_update_interval <= 0:
        parser.error("--arm-update-interval must be > 0")

    if args.circle_period <= 0:
        parser.error("--circle-period must be > 0")

    sitl_process = start_sitl(["make", "px4_sitl", "gz_x500_variable"])

    try:
        run_demo(args, sitl_process)

        if args.exit_after_demo:
            return 0

        print_ok("Demo sequence finished. Press Ctrl-C to stop SITL.")
        return sitl_process.wait()

    except KeyboardInterrupt:
        print_warn("\nStopping demo...")
        return 130

    except Exception as error:
        print_error(str(error))
        raise

    finally:
        if args.exit_after_demo or sitl_process.poll() is None:
            stop_sitl(sitl_process)


if __name__ == "__main__":
    sys.exit(main())
