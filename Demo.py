from __future__ import annotations

import argparse
import logging
import threading
import time
from pathlib import Path

from Cybergear import Cybergear, YOURCEE_ENTER_AT_MODE_COMMAND
from communication.metrics import summarize_timing_records
from config_loader import load_config
from control.experiment_logger import ExperimentLogger
from control.safety import MotorSafetyWatchdog
from control.scheduler import CraneControlScheduler


PROJECT_ROOT = Path(__file__).resolve().parent


def resolve_project_path(relative_path: str) -> Path:
    path = (PROJECT_ROOT / relative_path).resolve()
    try:
        path.relative_to(PROJECT_ROOT)
    except ValueError as exc:
        raise ValueError(f"Configured path escapes project root: {relative_path}") from exc
    return path


def motor_configs_by_id(config: dict) -> dict[int, dict]:
    configured = {
        int(motor["can_id"]): motor for motor in config["motors"].values()
    }
    order = tuple(int(motor_id) for motor_id in config["control"]["motor_order"])
    missing = [motor_id for motor_id in order if motor_id not in configured]
    if missing:
        raise ValueError(f"Motor order references missing configurations: {missing}")
    return {motor_id: configured[motor_id] for motor_id in order}


def log_run_metrics(controller, scheduler) -> None:
    bus = controller.bus
    if bus is None:
        return

    timing = summarize_timing_records(bus.get_timing_records())
    logging.info(
        "Run metrics: submitted=%d rejected=%d skipped=%d overwritten=%d "
        "parser_invalid_bytes=%d tx_errors=%d rx_errors=%d "
        "max_missing_feedback_cycles=%d",
        scheduler.submitted_cycles,
        scheduler.rejected_cycles,
        scheduler.skipped_cycles,
        bus.overwritten_commands,
        bus.parser_invalid_bytes,
        bus.tx_errors,
        bus.rx_errors,
        scheduler.maximum_consecutive_missing_feedback_cycles,
    )
    for name, summary in timing.items():
        logging.info(
            "%s ms: median=%s p95=%s p99=%s max=%s",
            name,
            summary["median_ms"],
            summary["p95_ms"],
            summary["p99_ms"],
            summary["max_ms"],
        )


def validate_hardware_execution(
    config: dict,
    *,
    allow_multi_motor: bool,
    allow_can_id_remap: bool,
    allow_zero_position: bool,
    acknowledge_current_limits: bool,
) -> None:
    """Reject hardware-affecting behavior that was not explicitly acknowledged."""
    motor_configs = motor_configs_by_id(config)
    errors = []
    if len(motor_configs) != 1 and not allow_multi_motor:
        errors.append(
            f"configured motor count is {len(motor_configs)}; the first gate permits one"
        )

    remap = config["startup"].get("can_id_remap", {})
    if remap and not allow_can_id_remap:
        errors.append("CAN-ID remap is configured but --allow-can-id-remap is absent")

    if config["startup"].get("set_zero_position", False) and not allow_zero_position:
        errors.append(
            "mechanical zeroing is configured but --allow-zero-position is absent"
        )

    current_limits = {
        motor_id: float(motor["current_limit_a"])
        for motor_id, motor in motor_configs.items()
        if motor.get("current_limit_a") is not None
    }
    invalid_limits = {
        motor_id: limit
        for motor_id, limit in current_limits.items()
        if not 0.0 < limit <= 23.0
    }
    if invalid_limits:
        errors.append(f"current limits are outside (0, 23] A: {invalid_limits}")
    if current_limits and not acknowledge_current_limits:
        errors.append(
            "configured current limits require --acknowledge-current-limits"
        )

    if errors:
        detail = "\n- ".join(errors)
        raise ValueError(f"Hardware execution blocked:\n- {detail}")


def collect_frame_dump(config: dict) -> tuple[tuple[str, int | None, bytes], ...]:
    """Build the exact startup and first-cycle frames without opening serial I/O."""
    motor_configs = motor_configs_by_id(config)
    motor_order = tuple(motor_configs)
    controller = Cybergear(motor_order=motor_order)
    frames: list[tuple[str, int | None, bytes]] = [
        ("adapter_enter_at_mode", None, YOURCEE_ENTER_AT_MODE_COMMAND)
    ]

    # Discovery deliberately uses the hardware-verified DLC=1 identify frame;
    # keep the offline dump identical to the frame used by real startup.
    for motor_id in range(128):
        frames.append(
            ("discover", motor_id, controller.build_identify_frame(motor_id))
        )

    for source_id_text, target_id_value in config["startup"].get(
        "can_id_remap", {}
    ).items():
        source_id = int(source_id_text)
        target_id = int(target_id_value)
        frames.append(
            (
                f"conditional_set_can_id_to_{target_id}",
                source_id,
                controller.build_set_can_id_frame(source_id, target_id),
            )
        )

    if config["startup"].get("set_zero_position", False):
        for motor_id in motor_order:
            frames.append(
                ("set_zero", motor_id, controller.build_zero_position_frame(motor_id))
            )

    frames.extend(controller.build_configuration_frame_plan(config))

    scheduler = CraneControlScheduler(
        controller=controller,
        trajectory_path=resolve_project_path(config["trajectory"]["file"]),
        frequency_hz=float(config["control"]["frequency_hz"]),
        stop_event=threading.Event(),
        motor_configs=motor_configs,
        direction=float(config["trajectory"].get("direction", 1.0)),
    )
    first_commands = scheduler.commands_for_trajectory_index(0)
    for motor_id, command in first_commands.items():
        command_type, frame = controller.build_control_frame(motor_id, command)
        frames.append((f"first_cycle_{command_type}", motor_id, frame))
    return tuple(frames)


def print_frame_dump(config: dict) -> None:
    print("NO TRANSMIT: serial port was not opened")
    for index, (command_type, motor_id, frame) in enumerate(
        collect_frame_dump(config), start=1
    ):
        motor = "adapter" if motor_id is None else f"motor={motor_id}"
        print(f"{index:04d} {command_type:28} {motor:12} {frame.hex(' ')}")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="CyberGear crane hardware runtime")
    parser.add_argument("--config", default="config.json", help="Configuration file")
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument(
        "--dump-frames",
        action="store_true",
        help="Print exact frames without opening the serial port",
    )
    action.add_argument(
        "--execute-hardware",
        action="store_true",
        help="Permit serial/CAN startup after all safety checks pass",
    )
    parser.add_argument("--allow-multi-motor", action="store_true")
    parser.add_argument("--allow-can-id-remap", action="store_true")
    parser.add_argument("--allow-zero-position", action="store_true")
    parser.add_argument("--acknowledge-current-limits", action="store_true")
    return parser.parse_args(argv)


def run_hardware(config: dict) -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s - %(levelname)s - %(message)s",
    )
    serial_config = config["serial"]
    control_config = config["control"]
    motor_configs = motor_configs_by_id(config)
    motor_order = tuple(motor_configs)
    trajectory_path = resolve_project_path(config["trajectory"]["file"])
    log_path = resolve_project_path(config["experiment_logging"]["file"])

    if not trajectory_path.is_file():
        raise FileNotFoundError(f"Trajectory file not found: {trajectory_path}")

    controller = Cybergear(
        baud_rate=int(serial_config["baud_rate"]),
        port=str(serial_config["port"]),
        timeout=float(serial_config["read_timeout_s"]),
        write_timeout=float(serial_config["write_timeout_s"]),
        motor_order=motor_order,
    )
    stop_event = threading.Event()
    watchdog = None
    watchdog_thread = None
    experiment_logger = ExperimentLogger(
        motor_ids=motor_order,
        output_path=log_path,
        history_size=int(config["experiment_logging"]["history_size"]),
    )
    scheduler = None
    bus_started = False

    try:
        # Startup is deliberately synchronous and completes before runtime I/O.
        controller.enter_at_mode()
        detected_motor_ids = controller.discover_motors()
        logging.info("Detected motors: %s", detected_motor_ids)

        controller.start_bus_workers()
        bus_started = True

        for source_id_text, target_id in config["startup"].get(
            "can_id_remap", {}
        ).items():
            source_id = int(source_id_text)
            target_id = int(target_id)
            if source_id in controller.current_motor_motion_type:
                if not controller.set_can_id(source_id, target_id):
                    raise TimeoutError(
                        f"Failed to remap motor CAN ID {source_id} to {target_id}"
                    )
                time.sleep(0.1)

        expected = set(motor_order)
        available = set(controller.current_motor_motion_type)
        if missing := sorted(expected - available):
            raise RuntimeError(f"Configured motors were not discovered: {missing}")

        if config["startup"].get("set_zero_position", False):
            for motor_id in motor_order:
                if not controller.set_zero_position(motor_id):
                    raise TimeoutError(f"Failed to zero motor {motor_id}")

        # Preserve the manual's per-motor startup sequence. In speed mode the
        # current limit is written only after the motor has been enabled.
        controller.configure_and_enable_motors(config)
        if not controller.wait_until_configuration_sent(timeout_s=2.0):
            raise TimeoutError("Motor configuration queue did not drain")

        experiment_logger.start()
        watchdog = MotorSafetyWatchdog(
            controller=controller,
            motor_ids=motor_order,
            maximum_feedback_age_s=float(control_config["feedback_timeout_s"]),
            check_interval_s=float(
                control_config["watchdog_check_interval_s"]
            ),
            startup_grace_s=float(control_config["watchdog_startup_grace_s"]),
        )
        watchdog_thread = threading.Thread(
            target=watchdog.run,
            name="Safety-Watchdog",
            daemon=True,
        )
        watchdog_thread.start()

        scheduler = CraneControlScheduler(
            controller=controller,
            trajectory_path=trajectory_path,
            frequency_hz=float(control_config["frequency_hz"]),
            stop_event=stop_event,
            motor_configs=motor_configs,
            experiment_logger=experiment_logger,
            direction=float(config["trajectory"].get("direction", 1.0)),
        )
        scheduler.run()

    except KeyboardInterrupt:
        logging.warning("Interrupted by operator; emergency stop requested")
        if bus_started:
            controller.emergency_stop_all()
    except Exception:
        logging.exception("Fatal control error")
        if bus_started:
            controller.emergency_stop_all()
        raise
    finally:
        stop_event.set()
        if watchdog is not None:
            watchdog.stop()
        if watchdog_thread is not None:
            watchdog_thread.join(timeout=1.0)

        if bus_started:
            controller.emergency_stop_all()
            if not controller.wait_until_emergency_sent(timeout_s=1.0):
                logging.error("Emergency-disable queue did not drain before shutdown")
        experiment_logger.close()

        if scheduler is not None:
            log_run_metrics(controller, scheduler)
        controller.close()


def main(argv: list[str] | None = None) -> None:
    args = parse_args(argv)
    config = load_config(args.config)
    if args.dump_frames:
        print_frame_dump(config)
        return

    try:
        validate_hardware_execution(
            config,
            allow_multi_motor=args.allow_multi_motor,
            allow_can_id_remap=args.allow_can_id_remap,
            allow_zero_position=args.allow_zero_position,
            acknowledge_current_limits=args.acknowledge_current_limits,
        )
    except ValueError as exc:
        raise SystemExit(str(exc)) from None
    run_hardware(config)


if __name__ == "__main__":
    main()
