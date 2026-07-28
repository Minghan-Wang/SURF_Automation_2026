#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Automated Multi-Die Matrix Testing Loop Sequencer.

Hardware:
    Micromanipulator P200L Prober + netProbe 7 Video/Router
    Keysight/Agilent B1500A Parameter Analyzer
"""

from dataclasses import dataclass
import datetime
import os
import re
import socket
import sys
import time

import numpy as np
import pandas as pd
import pyvisa

from automation_config import DEFAULT_CONFIG
from automation_main import ProbeAutomationMain
from automation_outputs import (
    OutputFiles,
    TeeStream,
    format_elapsed,
)
from automation_user import UserInput


IP_DIRECT = DEFAULT_CONFIG.hardware.ip_direct
IP_NETWORK = DEFAULT_CONFIG.hardware.ip_network

# The P200L server port used successfully by the existing motion commands.
PROBER_PORT = DEFAULT_CONFIG.hardware.prober_port

# Per netProbe 7 P200L Rev. E, Router exposes the Video/PAT command set.
PAT_ROUTER_PORT = DEFAULT_CONFIG.hardware.pat_router_port
PAT_ENDPOINT_PORT = PAT_ROUTER_PORT

B1500A_VISA = DEFAULT_CONFIG.hardware.b1500a_visa
SMU_A = DEFAULT_CONFIG.hardware.default_smu
SMU_RETURN: int | str = DEFAULT_CONFIG.hardware.default_return_channel
MM_TO_MIL = 39.3701
IV_SWEEP_MODE = DEFAULT_CONFIG.measurement.iv_sweep_mode
IV_START_V = DEFAULT_CONFIG.measurement.iv_start_v
IV_STOP_V = DEFAULT_CONFIG.measurement.iv_stop_v
IV_STEPS = DEFAULT_CONFIG.measurement.iv_steps
IV_COMPLIANCE_A = DEFAULT_CONFIG.measurement.iv_compliance_a

RRAM_SWEEP_PROFILES = DEFAULT_CONFIG.measurement.sweep_profiles
MEASUREMENT_MODE_NAMES = DEFAULT_CONFIG.measurement.mode_names

DEFAULT_ROW_COUNT = DEFAULT_CONFIG.chip.default_row_count
DEFAULT_COLUMN_COUNT = DEFAULT_CONFIG.chip.default_column_count
MAX_ROW_COUNT = DEFAULT_CONFIG.chip.max_row_count
DIE_PITCH_MILS = DEFAULT_CONFIG.chip.die_pitch_mils


def make_row_labels(row_count: int) -> list[str]:
    if row_count < 2 or row_count > MAX_ROW_COUNT:
        raise ValueError(f"row_count must be from 2 to {MAX_ROW_COUNT}")
    return [chr(code) for code in range(ord("A"), ord("A") + row_count)]


def make_column_labels(column_count: int) -> list[int]:
    if column_count < 2:
        raise ValueError("column_count must be at least 2")
    return list(range(1, column_count + 1))


ROW_LABELS = make_row_labels(DEFAULT_ROW_COUNT)
COLUMN_LABELS = make_column_labels(DEFAULT_COLUMN_COUNT)

# Saved example die-center coordinates from one earlier mounting.
# These are useful as a fallback, but live calibration is better because each
# chip placement changes the effective row/column vectors.
CAL_A1_XY = DEFAULT_CONFIG.chip.cal_a1_xy
CAL_A16_XY = DEFAULT_CONFIG.chip.cal_a16_xy
CAL_Q1_XY = DEFAULT_CONFIG.chip.cal_q1_xy
CAL_COLUMN_VECTOR = DEFAULT_CONFIG.chip.saved_column_vector
CAL_ROW_VECTOR = DEFAULT_CONFIG.chip.saved_row_vector

PAT_CAMERA_INDEX = DEFAULT_CONFIG.pat.camera_index
PAT_MATCH_THRESHOLD = DEFAULT_CONFIG.pat.match_threshold
PAT_MAX_CORRECTION_MIL = DEFAULT_CONFIG.pat.max_correction_mil
PAT_CORRECTION_ATTEMPTS = DEFAULT_CONFIG.pat.correction_attempts
PAT_VERIFY_MAX_RESIDUAL_MIL = DEFAULT_CONFIG.pat.verify_max_residual_mil
PROBE_UP_MIN_DELTA_MIL = DEFAULT_CONFIG.pat.probe_up_min_delta_mil
PROBE_UP_RETRY_COUNT = DEFAULT_CONFIG.pat.probe_up_retry_count
ROW_ANCHOR_FAILURE_ACTION = DEFAULT_CONFIG.pat.row_anchor_failure_action
NETPROBE_TEMPLATE_CAPTURE_PATH = DEFAULT_CONFIG.pat.template_capture_path

DEFAULT_DATA_DIR = DEFAULT_CONFIG.output.default_data_dir
DATA_DIR = DEFAULT_CONFIG.output.data_dir
session_id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
ACTIVE_PROBER_IP = IP_DIRECT
RUN_LOG_PATH = ""
OUTPUT_FILES = OutputFiles(DATA_DIR, session_id)
ACTIVE_TOUCHDOWN_Z_MIL: float | None = None


SPOLL_BUSY = "#080"
SPOLL_DATA = "#192"
SPOLL_DONE = "#064"
SPOLL_ERROR = "#066"
SPOLL_ABORT = "#079"
SPOLL_CODES = (SPOLL_BUSY, SPOLL_DATA, SPOLL_DONE, SPOLL_ERROR, SPOLL_ABORT)


@dataclass
class ProberResponse:
    command: str
    raw: str
    data: str = ""
    done: bool = False
    error: bool = False
    aborted: bool = False


class ProbeSafetyInterlock(RuntimeError):
    """Raised when probe-up cannot be verified and all automation must stop."""


@dataclass
class DieSite:
    row: str
    column: int
    index: int
    dx_mils: float
    dy_mils: float
    starts_row: bool
    calibrated_x_from_a1_mils: float | None = None
    calibrated_y_from_a1_mils: float | None = None

    @property
    def label(self) -> str:
        return f"{self.row}{self.column:02d}"


@dataclass
class PatCorrectionResult:
    validated: bool = False
    attempts: int = 0
    initial_x_mil: float | None = None
    initial_y_mil: float | None = None
    initial_score: float | None = None
    initial_threshold: float | None = None
    applied_x_mil: float = 0.0
    applied_y_mil: float = 0.0
    residual_x_mil: float | None = None
    residual_y_mil: float | None = None
    residual_magnitude_mil: float | None = None
    verify_score: float | None = None
    verify_threshold: float | None = None
    failure_reason: str = ""

    def __bool__(self) -> bool:
        return self.validated


def run_with_output_log() -> None:
    global RUN_LOG_PATH, OUTPUT_FILES

    runtime_options = choose_runtime_options()
    OUTPUT_FILES = OutputFiles(DATA_DIR, session_id)
    OUTPUT_FILES.ensure_data_dir()
    RUN_LOG_PATH = OUTPUT_FILES.run_log_path

    original_stdout = sys.stdout
    original_stderr = sys.stderr

    with open(RUN_LOG_PATH, "w", encoding="utf-8", buffering=1) as log_stream:
        sys.stdout = TeeStream(original_stdout, log_stream)
        sys.stderr = TeeStream(original_stderr, log_stream)
        try:
            print(
                f"Run output log started: {os.path.abspath(RUN_LOG_PATH)}\n"
                f"Session ID: {session_id}"
            )
            main(runtime_options)
        except KeyboardInterrupt:
            print("\n[RUN INTERRUPTED BY USER]")
        finally:
            print(f"Run output log saved: {os.path.abspath(RUN_LOG_PATH)}")
            sys.stdout = original_stdout
            sys.stderr = original_stderr


def build_serpentine_route(
    row_step_mils: float,
    column_vector_mils: tuple[float, float] | None,
    row_vector_mils: tuple[float, float] | None,
    start_row_label: str | None = None,
    end_row_label: str | None = None,
) -> list[DieSite]:
    route = []
    previous_x = None
    previous_y = None
    use_vectors = column_vector_mils is not None and row_vector_mils is not None
    start_row_label = start_row_label or ROW_LABELS[0]
    end_row_label = end_row_label or ROW_LABELS[-1]
    start_row_index = ROW_LABELS.index(start_row_label)
    end_row_index = ROW_LABELS.index(end_row_label)

    for row_index in range(start_row_index, end_row_index + 1):
        row_label = ROW_LABELS[row_index]
        columns = COLUMN_LABELS if row_index % 2 == 0 else list(reversed(COLUMN_LABELS))
        for column in columns:
            if use_vectors:
                column_offset = column - 1
                x = (
                    column_offset * column_vector_mils[0]
                    + row_index * row_vector_mils[0]
                )
                y = (
                    column_offset * column_vector_mils[1]
                    + row_index * row_vector_mils[1]
                )
            else:
                x = (column - 1) * DIE_PITCH_MILS
                y = row_index * row_step_mils

            if previous_x is None:
                dx = 0.0
                dy = 0.0
            else:
                dx = x - previous_x
                dy = y - previous_y

            route.append(
                DieSite(
                    row=row_label,
                    column=column,
                    index=len(route) + 1,
                    dx_mils=dx,
                    dy_mils=dy,
                    starts_row=(column == columns[0]),
                    calibrated_x_from_a1_mils=x,
                    calibrated_y_from_a1_mils=y,
                )
            )
            previous_x = x
            previous_y = y

    return route


def normalize_row_label(value: str) -> str | None:
    row_label = value.strip().upper()
    if row_label in ROW_LABELS:
        return row_label
    return None


def get_first_scan_site(start_row_label: str) -> tuple[str, int]:
    row_index = ROW_LABELS.index(start_row_label)
    columns = COLUMN_LABELS if row_index % 2 == 0 else list(reversed(COLUMN_LABELS))
    return start_row_label, columns[0]


def get_site_offset_from_a1(
    row_label: str,
    column: int,
    column_vector_mils: tuple[float, float] | None,
    row_vector_mils: tuple[float, float] | None,
    row_step_mils: float,
) -> tuple[float, float]:
    row_index = ROW_LABELS.index(row_label)
    column_offset = column - 1
    if column_vector_mils is not None and row_vector_mils is not None:
        return (
            column_offset * column_vector_mils[0] + row_index * row_vector_mils[0],
            column_offset * column_vector_mils[1] + row_index * row_vector_mils[1],
        )
    return column_offset * DIE_PITCH_MILS, row_index * row_step_mils


def choose_scan_row_range() -> tuple[str, str]:
    row_range_label = f"{ROW_LABELS[0]}-{ROW_LABELS[-1]}"
    print("\nSelect Row Range:")
    print(f"  Press ENTER for full chip {row_range_label}.")
    start_input = input(
        f"Start row [{row_range_label}] (Default={ROW_LABELS[0]}): "
    ).strip()
    end_input = input(
        f"End row [{row_range_label}] (Default={ROW_LABELS[-1]}): "
    ).strip()

    start_row = normalize_row_label(start_input) if start_input else ROW_LABELS[0]
    end_row = normalize_row_label(end_input) if end_input else ROW_LABELS[-1]
    if start_row is None or end_row is None:
        print(f"Invalid row range input; using full chip {row_range_label}.")
        return ROW_LABELS[0], ROW_LABELS[-1]

    if ROW_LABELS.index(start_row) > ROW_LABELS.index(end_row):
        print(
            f"Start row {start_row} is after end row {end_row}; "
            "swapping the row range."
        )
        start_row, end_row = end_row, start_row

    return start_row, end_row


def parse_value_with_suffix(text: str, *, quantity: str) -> float:
    return UserInput.parse_value_with_suffix(text, quantity=quantity)


def prompt_float_with_suffix(
    prompt: str,
    *,
    default: float,
    quantity: str,
) -> float:
    return UserInput.prompt_float_with_suffix(
        prompt,
        default=default,
        quantity=quantity,
    )


def prompt_int(
    prompt: str,
    *,
    default: int,
    minimum: int = 1,
    maximum: int | None = None,
) -> int:
    return UserInput.prompt_int(
        prompt,
        default=default,
        minimum=minimum,
        maximum=maximum,
    )


def choose_chip_dimensions() -> tuple[int, int]:
    global ROW_LABELS, COLUMN_LABELS

    print("\nSelect Chip Dimensions:")
    print(
        f"  Press ENTER for default: {DEFAULT_ROW_COUNT} rows x "
        f"{DEFAULT_COLUMN_COUNT} columns."
    )
    row_count = prompt_int(
        f"Number of rows (Default={DEFAULT_ROW_COUNT}, max={MAX_ROW_COUNT}): ",
        default=DEFAULT_ROW_COUNT,
        minimum=2,
        maximum=MAX_ROW_COUNT,
    )
    column_count = prompt_int(
        f"Number of columns (Default={DEFAULT_COLUMN_COUNT}): ",
        default=DEFAULT_COLUMN_COUNT,
        minimum=2,
    )

    ROW_LABELS = make_row_labels(row_count)
    COLUMN_LABELS = make_column_labels(column_count)
    print(
        f" -> Chip dimensions locked: {len(ROW_LABELS)} rows "
        f"({ROW_LABELS[0]}-{ROW_LABELS[-1]}) x {len(COLUMN_LABELS)} columns "
        f"(1-{COLUMN_LABELS[-1]})"
    )
    return row_count, column_count


def choose_smu_channel() -> int:
    raw = input(
        f"Select active/source B1500 SMU channel [1-5] (Default={SMU_A}): "
    ).strip()
    if not raw:
        return SMU_A
    try:
        smu_channel = int(raw)
    except ValueError:
        print(f"Invalid SMU channel {raw!r}; using SMU{SMU_A}.")
        return SMU_A
    if smu_channel not in {1, 2, 3, 4, 5}:
        print(f"SMU channel must be 1-5; using SMU{SMU_A}.")
        return SMU_A
    return smu_channel


def terminal_label(channel: int | str) -> str:
    if isinstance(channel, str):
        return channel.upper()
    return f"SMU{channel}"


def choose_return_channel(active_smu: int) -> int | str:
    raw = input(
        "Select return/ground terminal [GND or SMU1-5] "
        f"(Default={terminal_label(SMU_RETURN)}): "
    ).strip().upper()
    if not raw:
        return SMU_RETURN
    if raw in {"GND", "GNDU", "GROUND"}:
        return "GNDU"
    if raw.startswith("SMU"):
        raw = raw[3:]
    try:
        return_smu = int(raw)
    except ValueError:
        print(
            f"Invalid return terminal {raw!r}; using "
            f"{terminal_label(SMU_RETURN)}."
        )
        return SMU_RETURN
    if return_smu not in {1, 2, 3, 4, 5}:
        print(
            f"Return SMU must be 1-5 or GND; using "
            f"{terminal_label(SMU_RETURN)}."
        )
        return SMU_RETURN
    if return_smu == active_smu:
        print(
            f"Return terminal cannot be the same as active SMU{active_smu}; "
            "using GNDU."
        )
        return "GNDU"
    return return_smu


def choose_pat_match_threshold() -> float:
    raw = input(
        f"Enter PAT image match threshold score "
        f"(0.0-1.0, Default={PAT_MATCH_THRESHOLD:.2f}): "
    ).strip()
    if not raw:
        return PAT_MATCH_THRESHOLD
    try:
        threshold = float(raw)
    except ValueError:
        print(
            f"Invalid PAT threshold {raw!r}; using "
            f"{PAT_MATCH_THRESHOLD:.2f}."
        )
        return PAT_MATCH_THRESHOLD
    if not 0.0 <= threshold <= 1.0:
        print(
            f"PAT threshold must be between 0.0 and 1.0; using "
            f"{PAT_MATCH_THRESHOLD:.2f}."
        )
        return PAT_MATCH_THRESHOLD
    return threshold


def configure_b1500_return_terminal(
    b1500,
    *,
    compliance_a: float,
) -> None:
    """Hold an optional return SMU at 0 V; GNDU needs no command."""
    if isinstance(SMU_RETURN, str):
        return
    b1500.write(f"CMM {SMU_RETURN},0")
    b1500.write(f"CN {SMU_RETURN}")
    b1500.write(f"DV {SMU_RETURN},0,0,{compliance_a}")
    print(
        f"[B1500A]: Holding return terminal SMU{SMU_RETURN} at 0 V "
        f"with compliance={compliance_a:g} A."
    )


def choose_data_directory() -> str:
    return UserInput.choose_data_directory(DEFAULT_DATA_DIR)


def create_custom_sweep_profile() -> None:
    print("\nCreate New DC Sweep Test:")
    raw_label = input("Test name (Default=Custom_IV): ").strip()
    safe_label = re.sub(r"[^A-Za-z0-9_]+", "_", raw_label or "Custom_IV").strip("_")
    if not safe_label:
        safe_label = "Custom_IV"

    direction = input("Direction [single/double] (Default=double): ").strip().lower()
    sweep_mode = 1 if direction in {"s", "single", "1"} else 3
    start_v = prompt_float_with_suffix(
        "Start voltage (Default=0 V): ",
        default=0.0,
        quantity="voltage",
    )
    stop_v = prompt_float_with_suffix(
        "Stop voltage (e.g. 500mV, 3V, -1V; Default=0.5 V): ",
        default=0.5,
        quantity="voltage",
    )
    steps = prompt_int("Number of steps (Default=201): ", default=201, minimum=2)
    compliance_a = prompt_float_with_suffix(
        "Current compliance (e.g. 100uA, 5mA; Default=100uA): ",
        default=100e-6,
        quantity="current",
    )

    RRAM_SWEEP_PROFILES["custom"] = {
        "label": safe_label,
        "mode": sweep_mode,
        "start_v": start_v,
        "stop_v": stop_v,
        "steps": steps,
        "compliance_a": compliance_a,
    }
    MEASUREMENT_MODE_NAMES["10"] = f"Custom: {safe_label}"
    direction_label = "double" if sweep_mode in {3, 4} else "single"
    print(
        f" -> Created custom test {safe_label}: {direction_label}, linear, "
        f"{start_v:g} V -> {stop_v:g} V, steps={steps}, "
        f"compliance={compliance_a:g} A, power compliance=OFF"
    )


def _strip_status_codes(text: str) -> str:
    clean = text
    for code in SPOLL_CODES:
        clean = clean.replace(code, " ")
    return " ".join(clean.split())


def _extract_data_payload(resp_str: str) -> str:
    pos_data = resp_str.find(SPOLL_DATA)
    if pos_data == -1:
        return ""

    start = pos_data + len(SPOLL_DATA)
    end_positions = [
        pos for code in (SPOLL_DONE, SPOLL_ERROR, SPOLL_ABORT)
        for pos in [resp_str.find(code, start)]
        if pos != -1
    ]
    end = min(end_positions) if end_positions else len(resp_str)
    return _strip_status_codes(resp_str[start:end])


def send_netprobe_command(
    cmd_string: str,
    *,
    port: int,
    timeout_s: float = 30.0,
    require_success: bool = True,
) -> ProberResponse:
    """Send one netProbe TCP/IP command and parse #192 data from the response."""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(timeout_s)
        sock.connect((ACTIVE_PROBER_IP, port))
    except OSError as exc:
        raise ConnectionError(
            f"Could not connect to netProbe endpoint {ACTIVE_PROBER_IP}:{port} "
            f"for command {cmd_string!r}. Original socket error: {exc}"
        ) from exc

    with sock:
        sock.sendall((cmd_string + "\r").encode("ascii"))

        chunks = []
        while True:
            chunk = sock.recv(4096)
            if not chunk:
                break
            chunks.append(chunk)
            resp_so_far = b"".join(chunks).decode("ascii", errors="replace")
            if (
                SPOLL_DONE in resp_so_far
                or SPOLL_ERROR in resp_so_far
                or SPOLL_ABORT in resp_so_far
            ):
                break

    raw = b"".join(chunks).decode("ascii", errors="replace")
    response = ProberResponse(
        command=cmd_string,
        raw=raw,
        data=_extract_data_payload(raw),
        done=SPOLL_DONE in raw,
        error=SPOLL_ERROR in raw,
        aborted=SPOLL_ABORT in raw,
    )

    raw_for_log = raw.strip().replace("\r", "\\r").replace("\n", "\\n")
    print(f"[P200L:{port}] {cmd_string:38s} | RAW_RX:{raw_for_log}")
    if require_success and (response.error or response.aborted or not response.done):
        state = "error" if response.error else "abort" if response.aborted else "incomplete"
        raise RuntimeError(
            f"netProbe command {cmd_string!r} failed on port {port} ({state}). "
            f"Raw response: {raw.strip()!r}"
        )
    return response


def send_prober_command(cmd_string: str, **kwargs) -> ProberResponse:
    return send_netprobe_command(cmd_string, port=PROBER_PORT, **kwargs)


def send_pat_command(cmd_string: str, **kwargs) -> ProberResponse:
    return send_netprobe_command(cmd_string, port=PAT_ENDPOINT_PORT, **kwargs)


def query_prober_xyz_mils() -> tuple[float, float, float]:
    """Read the current compensated XYZ position in the P200L user coordinate frame."""
    response = send_prober_command(":PRB:POS:XYZ?")
    values = [
        float(x)
        for x in re.findall(
            r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][-+]?\d+)?",
            response.data,
        )
    ]
    if len(values) < 3:
        raise RuntimeError(
            f"Could not parse XYZ position from :PRB:POS:XYZ? response {response.data!r}"
        )
    return values[0], values[1], values[2]


def query_prober_xy_mils() -> tuple[float, float]:
    """Read the current compensated XY position in the P200L user coordinate frame."""
    x_mil, y_mil, _ = query_prober_xyz_mils()
    return x_mil, y_mil


def verify_probe_is_raised(
    touchdown_z_mil: float,
    *,
    context: str,
) -> tuple[bool, float]:
    """Confirm the probe has lifted enough before allowing lateral motion."""
    _, _, current_z_mil = query_prober_xyz_mils()
    lift_delta_mil = touchdown_z_mil - current_z_mil
    print(
        f"Probe-up verification ({context}): touchdown Z={touchdown_z_mil:.4f} mil, "
        f"current Z={current_z_mil:.4f} mil, lift={lift_delta_mil:.4f} mil"
    )
    return lift_delta_mil >= PROBE_UP_MIN_DELTA_MIL, current_z_mil


def raise_probe_or_abort(touchdown_z_mil: float, *, context: str) -> None:
    """Raise the probe and abort before XY movement if Z did not move safely up."""
    if touchdown_z_mil is None:
        raise ProbeSafetyInterlock(
            "PROBE-UP SAFETY INTERLOCK: touchdown Z is unknown, so the probe "
            f"raise before {context} cannot be verified."
        )
    for attempt in range(1, PROBE_UP_RETRY_COUNT + 1):
        print(f"Raising probe before {context} (attempt {attempt}/{PROBE_UP_RETRY_COUNT})...")
        send_prober_command(":PRB:UP")
        time.sleep(1.0)
        is_safe, _ = verify_probe_is_raised(touchdown_z_mil, context=context)
        if is_safe:
            return

    _, _, current_z_mil = query_prober_xyz_mils()
    raise ProbeSafetyInterlock(
        "PROBE-UP SAFETY INTERLOCK: probe did not lift far enough, so XY motion "
        f"and all further automated motion are blocked before {context}. "
        f"Touchdown Z={touchdown_z_mil:.4f} mil, "
        f"current Z={current_z_mil:.4f} mil, required lift="
        f"{PROBE_UP_MIN_DELTA_MIL:.4f} mil. Stop and inspect the prober manually."
    )


def require_probe_up_for_lateral_motion(context: str) -> None:
    """Block any XY move unless the active touchdown Z proves the probe is raised."""
    if ACTIVE_TOUCHDOWN_Z_MIL is None:
        raise ProbeSafetyInterlock(
            "PROBE-UP SAFETY INTERLOCK: touchdown Z is unknown, so XY motion "
            f"was blocked before {context}."
        )
    is_safe, current_z_mil = verify_probe_is_raised(
        ACTIVE_TOUCHDOWN_Z_MIL,
        context=context,
    )
    if not is_safe:
        raise ProbeSafetyInterlock(
            "PROBE-UP SAFETY INTERLOCK: attempted lateral motion while the probe "
            f"was not verified up before {context}. Touchdown Z="
            f"{ACTIVE_TOUCHDOWN_Z_MIL:.4f} mil, current Z={current_z_mil:.4f} mil, "
            f"required lift={PROBE_UP_MIN_DELTA_MIL:.4f} mil."
        )


def capture_live_calibration_vectors(
    first_scan_row: str,
    first_scan_column: int,
    row_step_mils: float,
) -> tuple[
    tuple[float, float],
    tuple[float, float],
    tuple[float, float],
]:
    """Measure this mounting's row/column vectors without using absolute moves."""
    print("\n[LIVE THREE-POINT VECTOR CALIBRATION]")
    print(
        "This records the current mounting geometry only. The run will still use "
        "relative XYRE moves, not absolute coordinate targets."
    )
    first_cal_label = f"{ROW_LABELS[0]}{COLUMN_LABELS[0]:02d}"
    last_column_label = f"{ROW_LABELS[0]}{COLUMN_LABELS[-1]:02d}"
    last_row_label = f"{ROW_LABELS[-1]}{COLUMN_LABELS[0]:02d}"

    input(
        f"  -> Keep the probe centered on {first_cal_label}. "
        f"Press ENTER to record {first_cal_label} XY..."
    )
    a1_xy = query_prober_xy_mils()
    print(
        f"     {first_cal_label} recorded at X={a1_xy[0]:.4f}, "
        f"Y={a1_xy[1]:.4f} mil"
    )

    send_prober_command(":JOY:DISABLE false")
    print("  -> Joystick is enabled for manual calibration moves.")

    input(
        f"  -> Lift safely, manually center on {last_column_label}, "
        f"then press ENTER to record {last_column_label} XY..."
    )
    a16_xy = query_prober_xy_mils()
    print(
        f"     {last_column_label} recorded at X={a16_xy[0]:.4f}, "
        f"Y={a16_xy[1]:.4f} mil"
    )

    input(
        f"  -> Manually center on {last_row_label}, "
        f"then press ENTER to record {last_row_label} XY..."
    )
    q1_xy = query_prober_xy_mils()
    print(
        f"     {last_row_label} recorded at X={q1_xy[0]:.4f}, "
        f"Y={q1_xy[1]:.4f} mil"
    )

    column_vector = (
        (a16_xy[0] - a1_xy[0]) / (len(COLUMN_LABELS) - 1),
        (a16_xy[1] - a1_xy[1]) / (len(COLUMN_LABELS) - 1),
    )
    row_vector = (
        (q1_xy[0] - a1_xy[0]) / (len(ROW_LABELS) - 1),
        (q1_xy[1] - a1_xy[1]) / (len(ROW_LABELS) - 1),
    )

    print(
        f"     Live column vector {first_cal_label}->{ROW_LABELS[0]}{COLUMN_LABELS[1]:02d}: "
        f"({column_vector[0]:.6f}, {column_vector[1]:.6f}) mil/die"
    )
    print(
        f"     Live row vector {first_cal_label}->{ROW_LABELS[1]}{COLUMN_LABELS[0]:02d}: "
        f"({row_vector[0]:.6f}, {row_vector[1]:.6f}) mil/row"
    )

    first_label = f"{first_scan_row}{first_scan_column:02d}"
    input(
        f"  -> Manually move to the first die for this run ({first_label}) "
        "with needles safely touching, then press ENTER to start the "
        "automated loop..."
    )
    run_first_xy = query_prober_xy_mils()
    first_offset_x, first_offset_y = get_site_offset_from_a1(
        first_scan_row,
        first_scan_column,
        column_vector,
        row_vector,
        row_step_mils,
    )
    run_a1_xy = (
        run_first_xy[0] - first_offset_x,
        run_first_xy[1] - first_offset_y,
    )
    print(
        f"     Current-run first die {first_label}: "
        f"X={run_first_xy[0]:.4f}, Y={run_first_xy[1]:.4f} mil"
    )
    print(
        f"     Inferred current-run {first_cal_label} anchor: X={run_a1_xy[0]:.4f}, "
        f"Y={run_a1_xy[1]:.4f} mil"
    )
    send_prober_command(":JOY:DISABLE true")
    return column_vector, row_vector, run_a1_xy


def detect_pat_endpoint() -> int:
    """Find the TCP/IP endpoint that accepts netProbe Video/PAT commands."""
    global PAT_ENDPOINT_PORT

    candidate_ports = []
    for port in (PAT_ROUTER_PORT, PROBER_PORT):
        if port not in candidate_ports:
            candidate_ports.append(port)

    failures = []
    for port in candidate_ports:
        try:
            response = send_netprobe_command(
                ":PAT:CAMERA?",
                port=port,
                timeout_s=5.0,
                require_success=False,
            )
        except ConnectionError as exc:
            failures.append(f"{port}: connection refused/unavailable ({exc})")
            continue

        if response.done and not response.error and not response.aborted:
            PAT_ENDPOINT_PORT = port
            print(f" -> PAT/Video command endpoint confirmed on port {port}")
            return port

        failures.append(f"{port}: command rejected, raw={response.raw.strip()!r}")

    raise RuntimeError(
        "Could not find a working P200L Video/PAT TCP endpoint.\n"
        "The P200L motion server is reachable, but pattern recognition commands need "
        "netProbe 7 Video plus Router (or the Video TCP server) to be running.\n"
        "Start netProbe 7 Router and Video on the prober PC, then rerun. If Router uses "
        "a different port, set P200L_PAT_PORT before running the script.\n"
        "Tried endpoints:\n  - " + "\n  - ".join(failures)
    )


def parse_pat_correction(data: str) -> tuple[float, float, float, float]:
    values = [float(x) for x in re.findall(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][-+]?\d+)?", data)]
    if len(values) < 4:
        raise ValueError(f"Expected xerr yerr score threshold, got {data!r}")
    return values[0], values[1], values[2], values[3]


def initialize_pattern_matching(template_path: str) -> None:
    print("Select active camera and initialize pattern matching setup...")
    if PAT_CAMERA_INDEX is not None:
        send_pat_command(f":PAT:CAMERA {PAT_CAMERA_INDEX}")
        time.sleep(1.0)

    image_source = send_pat_command(":PAT:CAMERA?").data
    print(f"Active live imaging source: {image_source or '<no data returned>'}")
    time.sleep(0.5)

    send_pat_command(":PAT:CLEARREF")
    time.sleep(0.5)

    send_pat_command(f":PAT:METRICS {PAT_MATCH_THRESHOLD}")
    time.sleep(0.5)
    metrics = send_pat_command(":PAT:METRICS?").data
    print(f"Pattern matching threshold: {metrics or PAT_MATCH_THRESHOLD}")

    print(
        "Teaching pattern template from the current live image "
        "(probe is already indexed UP)..."
    )
    teach_result = send_pat_command(":PAT:TEACH").data
    print(f"TEACH status: {teach_result or '<no data returned>'}")
    if teach_result.strip().lower() != "true":
        raise RuntimeError(
            "P200L reported an invalid taught template. Try improving focus/lighting "
            "or lowering PAT_MATCH_THRESHOLD."
        )

    capture_result = send_pat_command(
        f":PAT:CAPTURE {NETPROBE_TEMPLATE_CAPTURE_PATH}",
        require_success=False,
    )
    if capture_result.aborted or capture_result.error:
        print(
            "Template taught from the live image, but saving the taught live image "
            f"was aborted by netProbe Video: {NETPROBE_TEMPLATE_CAPTURE_PATH}"
        )
    else:
        print(f"Saved first live taught image/template: {NETPROBE_TEMPLATE_CAPTURE_PATH}")

    print(f"Template taught successfully after probe-up transition: {template_path}")


def correct_position_with_pattern(
    max_attempts: int = PAT_CORRECTION_ATTEMPTS,
) -> PatCorrectionResult:
    """Apply PAT correction and verify the residual offset with a second image match."""
    print(
        "--- PERFORMING VERIFIED PATTERN CORRECTION "
        "(live image vs taught template, probe UP) ---"
    )
    cumulative_movement_mil = 0.0
    result = PatCorrectionResult()

    for attempt in range(1, max_attempts + 1):
        result.attempts = attempt
        print(f"PAT correction attempt {attempt}/{max_attempts}")
        measured = send_pat_command(":PAT:CORRECT?").data
        print(f"Measured correction data: {measured or '<empty>'}")

        try:
            xerr_mm, yerr_mm, score, threshold = parse_pat_correction(measured)
        except ValueError as exc:
            result.failure_reason = f"parse_error: {exc}"
            print(f"WARNING: Could not parse PAT correction attempt: {exc}")
            time.sleep(0.5)
            continue
        x_correction_mil = xerr_mm * MM_TO_MIL
        y_correction_mil = yerr_mm * MM_TO_MIL
        result.initial_x_mil = x_correction_mil
        result.initial_y_mil = y_correction_mil
        result.initial_score = score
        result.initial_threshold = threshold
        if score < threshold:
            result.failure_reason = "score_below_threshold"
            print(
                f"WARNING: Pattern score {score:.3f} is below threshold "
                f"{threshold:.3f}."
            )
            time.sleep(0.5)
            continue

        correction_magnitude_mil = float(
            np.hypot(x_correction_mil, y_correction_mil)
        )
        if cumulative_movement_mil + correction_magnitude_mil > PAT_MAX_CORRECTION_MIL:
            result.failure_reason = "movement_safety_limit"
            print(
                f"WARNING: Cumulative PAT movement would reach "
                f"{cumulative_movement_mil + correction_magnitude_mil:.3f} mil, "
                f"exceeding safety limit {PAT_MAX_CORRECTION_MIL:.3f} mil."
            )
            time.sleep(0.5)
            continue

        require_probe_up_for_lateral_motion("PAT correction move")
        send_prober_command(
            f":PRB:MOV:XYRE {x_correction_mil:.4f} {y_correction_mil:.4f}"
        )
        cumulative_movement_mil += correction_magnitude_mil
        result.applied_x_mil += x_correction_mil
        result.applied_y_mil += y_correction_mil
        time.sleep(0.8)

        verified = send_pat_command(":PAT:CORRECT?").data
        print(f"Post-correction verification data: {verified or '<empty>'}")
        try:
            vxerr_mm, vyerr_mm, verify_score, verify_threshold = (
                parse_pat_correction(verified)
            )
        except ValueError as exc:
            result.failure_reason = f"verification_parse_error: {exc}"
            print(f"WARNING: Could not parse PAT verification result: {exc}")
            time.sleep(0.5)
            continue
        verify_x_mil = vxerr_mm * MM_TO_MIL
        verify_y_mil = vyerr_mm * MM_TO_MIL
        residual_magnitude_mil = float(np.hypot(verify_x_mil, verify_y_mil))
        result.residual_x_mil = verify_x_mil
        result.residual_y_mil = verify_y_mil
        result.residual_magnitude_mil = residual_magnitude_mil
        result.verify_score = verify_score
        result.verify_threshold = verify_threshold

        if (
            verify_score >= verify_threshold
            and residual_magnitude_mil <= PAT_VERIFY_MAX_RESIDUAL_MIL
        ):
            result.validated = True
            result.failure_reason = ""
            print(
                "PAT correction verified: "
                f"applied=({x_correction_mil:.4f}, {y_correction_mil:.4f}) mil, "
                f"residual=({verify_x_mil:.4f}, {verify_y_mil:.4f}) mil, "
                f"residual magnitude={residual_magnitude_mil:.4f} mil, "
                f"score={verify_score:.3f}"
            )
            return result

        result.failure_reason = "verification_failed"
        print(
            "WARNING: PAT verification failed: "
            f"residual magnitude={residual_magnitude_mil:.3f} mil "
            f"(limit={PAT_VERIFY_MAX_RESIDUAL_MIL:.3f}), "
            f"score={verify_score:.3f}, threshold={verify_threshold:.3f}."
        )
        time.sleep(0.5)

    print(f"WARNING: PAT correction failed after {max_attempts} attempts.")
    return result


def resolve_failed_row_anchor(row_label: str, die_label: str) -> str:
    """Handle row-anchor PAT failure without pausing for manual recovery."""
    action = ROW_ANCHOR_FAILURE_ACTION
    if action not in {"continue_uncorrected", "skip", "abort"}:
        print(
            f"WARNING: Invalid P200L_ROW_ANCHOR_FAILURE_ACTION={action!r}; "
            "using 'continue_uncorrected'."
        )
        action = "continue_uncorrected"

    if action == "abort":
        raise RuntimeError(
            f"Automatic abort after row {row_label} anchor {die_label} "
            "failed PAT verification."
        )

    if action == "skip":
        print(
            f"WARNING: Row {row_label} anchor {die_label} was not verified. "
            "Automatic action: skip this row. "
            "The probe will remain up while traversing that row."
        )
        return "skip"

    print(
        f"WARNING: Row {row_label} anchor {die_label} was not verified. "
        "Automatic action: continue measuring this row without PAT correction. "
        "Data from this row will be marked as row-anchor uncorrected."
    )
    return "continue_uncorrected"


def build_iv_voltage_axis(
    num_points: int,
    *,
    sweep_mode: int = IV_SWEEP_MODE,
    start_v: float = IV_START_V,
    stop_v: float = IV_STOP_V,
    steps: int = IV_STEPS,
) -> list[float]:
    if sweep_mode in {3, 4} and num_points > steps:
        forward_count = (num_points + 1) // 2
        reverse_count = num_points - forward_count
        forward = np.linspace(start_v, stop_v, forward_count)
        reverse = np.linspace(stop_v, start_v, reverse_count + 1)[1:]
        return list(np.concatenate([forward, reverse]))
    return list(np.linspace(start_v, stop_v, num_points))


def execute_iv_sweep(
    b1500,
    file_prefix: str,
    *,
    sweep_label: str = "IV",
    sweep_mode: int = IV_SWEEP_MODE,
    start_v: float = IV_START_V,
    stop_v: float = IV_STOP_V,
    steps: int = IV_STEPS,
    compliance_a: float = IV_COMPLIANCE_A,
) -> None:
    print(
        f"\n--- [B1500A]: Starting {sweep_label} single-SMU sweep "
        f"sequence for {file_prefix} ---"
    )
    b1500.clear()
    time.sleep(0.1)
    b1500.write("*RST")
    b1500.write("*CLS")
    b1500.write(f"MM 2,{SMU_A}")
    b1500.write(f"CMM {SMU_A},0")
    b1500.write(f"CN {SMU_A}")
    configure_b1500_return_terminal(b1500, compliance_a=compliance_a)
    b1500.write("FMT 21")
    b1500.write(
        f"WV {int(SMU_A)},{sweep_mode},0,{start_v},{stop_v},"
        f"{steps},{compliance_a}"
    )

    sweep_name = "double" if sweep_mode in {3, 4} else "single"
    print(
        f"[B1500A]: Triggering {sweep_label} {sweep_name} analog staircase "
        f"sweep on SMU {SMU_A} vs {terminal_label(SMU_RETURN)}: "
        f"{start_v:g} V -> {stop_v:g} V, "
        f"steps={steps}, compliance={compliance_a:g} A..."
    )
    b1500.write("XE")

    start_wait = time.time()
    while (time.time() - start_wait) < 15.0:
        try:
            if int(b1500.query("*STB?").strip()) & 0x10:
                break
        except Exception:
            pass
        time.sleep(0.1)

    time.sleep(0.5)
    try:
        num_points = int(b1500.query("NUB?").strip())
        print(f"[B1500A]: Hardware reports {num_points} data points loaded in output buffer.")
    except Exception as check_err:
        print(f" -> Buffer status check failed, using fallback. Error: {check_err}")
        num_points = (2 * steps - 1) if sweep_mode in {3, 4} else steps

    if num_points == 0:
        print(" -> [B1500A Warning]: Buffer queue is empty.")
        try:
            print(f"    Mainframe Error Code Register: {b1500.query('ERR?').strip()}")
        except Exception:
            pass
        return

    try:
        raw_stream = b1500.read().strip()
    except Exception as read_err:
        raise RuntimeError(
            "B1500A sweep data read timed out after XE. The measurement did not "
            "finish or the output buffer was not readable, so the run was stopped "
            "before moving to the next die."
        ) from read_err
    records = raw_stream.split(",")
    print(f"[B1500A]: Data stream fetched safely. Records found: {len(records)}")

    voltages, currents = [], []
    for rec in records:
        rec = rec.strip()
        if len(rec) < 6:
            continue
        prefix_chunk = rec[:5]
        val_str = rec[5:].replace("+", "").strip()
        try:
            numeric_val = float(val_str)
        except ValueError:
            continue
        if "V" in prefix_chunk:
            voltages.append(numeric_val)
        elif "I" in prefix_chunk:
            currents.append(numeric_val)

    if currents and not voltages:
        print("[B1500A]: Remapping step voltages dynamically across index keys...")
        voltages = build_iv_voltage_axis(
            len(currents),
            sweep_mode=sweep_mode,
            start_v=start_v,
            stop_v=stop_v,
            steps=steps,
        )

    n_points = min(len(voltages), len(currents))
    if n_points == 0:
        print(" -> [B1500A Error]: Data processing loop found empty measurement registers.")
        return

    df = pd.DataFrame(
        {
            "Voltage_V": voltages[:n_points],
            "Current_A": currents[:n_points],
            "Sweep_Label": sweep_label,
            "Sweep_Mode": sweep_mode,
            "Compliance_A": compliance_a,
            "Active_SMU": SMU_A,
            "Return_Terminal": terminal_label(SMU_RETURN),
        }
    )
    df.to_csv(OUTPUT_FILES.sweep_csv_path(file_prefix), index=False)
    OUTPUT_FILES.save_iv_plot(
        df,
        file_prefix=file_prefix,
        sweep_label=sweep_label,
        sweep_name=sweep_name,
        smu_channel=SMU_A,
        return_terminal=terminal_label(SMU_RETURN),
    )
    print(f" -> [SUCCESS]: Exported data files for location marker: {file_prefix}")


def execute_rram_measurement_sequence(
    b1500,
    *,
    mode: str,
    file_prefix: str,
    repeat_index: int,
) -> None:
    """Run the selected RRAM measurement plan at the current die."""
    profile_keys_by_mode = {
        "1": ["iv_sweep"],
        "2": ["forming"],
        "3": ["positive_iv", "negative_iv"],
        "4": (
            ["forming", "positive_iv", "negative_iv"]
            if repeat_index == 1
            else ["positive_iv", "negative_iv"]
        ),
        "5": ["vread"],
        "6": ["forming_w"],
        "7": ["positive_iv_w", "negative_iv_w"],
        "8": (
            ["forming_w", "positive_iv_w", "negative_iv_w"]
            if repeat_index == 1
            else ["positive_iv_w", "negative_iv_w"]
        ),
        "10": ["custom"],
    }
    profile_keys = profile_keys_by_mode.get(mode)
    if profile_keys is None:
        raise ValueError(f"Unsupported measurement mode {mode!r}")

    for profile_key in profile_keys:
        profile = RRAM_SWEEP_PROFILES[profile_key]
        execute_iv_sweep(
            b1500,
            file_prefix=f"{profile['label']}_{file_prefix}",
            sweep_label=profile["label"],
            sweep_mode=profile["mode"],
            start_v=profile["start_v"],
            stop_v=profile["stop_v"],
            steps=profile["steps"],
            compliance_a=profile["compliance_a"],
        )


def execute_transient_sampling(b1500, file_prefix: str) -> None:
    print(f"\n--- [B1500A]: Starting single-SMU execute_transient_sampling sequence for {file_prefix} ---")
    b1500.clear()
    time.sleep(0.1)
    b1500.write("*RST")
    b1500.write("*CLS")
    b1500.write(f"MM 10,{SMU_A}")
    b1500.write(f"CMM {SMU_A},0")
    b1500.write(f"CN {SMU_A}")
    configure_b1500_return_terminal(b1500, compliance_a=IV_COMPLIANCE_A)
    b1500.write("FMT 21")
    b1500.write(f"MDCV {int(SMU_A)},1,0,1")
    b1500.write("MT 0,0.010,50")

    print("[B1500A]: Forcing 1 V step. Recording transient charging curve...")
    b1500.write("XE")
    time.sleep(1.5)

    start_wait = time.time()
    while (time.time() - start_wait) < 15.0:
        try:
            if int(b1500.query("*STB?").strip()) & 0x10:
                break
        except Exception:
            pass
        time.sleep(0.1)

    time.sleep(0.5)
    try:
        num_points = int(b1500.query("NUB?").strip())
        print(f"[B1500A]: Hardware reports {num_points} data metrics loaded in output buffer.")
    except Exception as check_err:
        print(f" -> Buffer status check failed, using fallback. Error: {check_err}")
        num_points = 100

    if num_points == 0:
        print(" -> [B1500A Warning]: Buffer queue is empty.")
        try:
            print(f"    Mainframe Error Code Register: {b1500.query('ERR?').strip()}")
        except Exception:
            pass
        return

    try:
        raw_stream = b1500.read().strip()
    except Exception as read_err:
        raise RuntimeError(
            "B1500A transient data read timed out after XE. The measurement did "
            "not finish or the output buffer was not readable, so the run was "
            "stopped before moving to the next die."
        ) from read_err
    records = raw_stream.split(",")
    midpoint = len(records) // 2

    def parse_to_float(entry: str) -> float | None:
        match = re.search(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][-+]?\d+)?", entry)
        return float(match.group(0)) if match else None

    timestamps = [v for rec in records[:midpoint] if (v := parse_to_float(rec)) is not None]
    currents = [v for rec in records[midpoint:] if (v := parse_to_float(rec)) is not None]
    print(f"[B1500A]: Sorting complete. Timestamps: {len(timestamps)}, Currents: {len(currents)}")

    n_points = min(len(timestamps), len(currents))
    if n_points < 2:
        print(" -> [B1500A Error]: Data processing failed to split register block.")
        return

    df = pd.DataFrame(
        {
            "Time_S": timestamps[:n_points],
            "Current_A": currents[:n_points],
            "Active_SMU": SMU_A,
            "Return_Terminal": terminal_label(SMU_RETURN),
        }
    )
    time_arr = np.array(timestamps[:n_points])
    curr_arr = np.array(currents[:n_points])
    leakage_offset = np.mean(curr_arr[-5:])
    curr_arr = curr_arr - leakage_offset

    mask = curr_arr > 0
    total_charge_q = np.trapz(curr_arr[mask], time_arr[mask])
    measured_capacitance_f = total_charge_q / 1.0
    print(f" -> [CALCULATED]: C = {abs(measured_capacitance_f * 1e12):.2f} pF")

    df.to_csv(OUTPUT_FILES.transient_csv_path(file_prefix), index=False)
    OUTPUT_FILES.save_transient_plot(
        df,
        file_prefix=file_prefix,
        capacitance_f=measured_capacitance_f,
        smu_channel=SMU_A,
        return_terminal=terminal_label(SMU_RETURN),
    )
    print(f" -> [SUCCESS]: Exported data files for {file_prefix}")


def choose_runtime_options() -> tuple[str, float, str, bool, str, bool, str, str, int]:
    global ACTIVE_PROBER_IP, DATA_DIR, DIE_PITCH_MILS, PAT_ROUTER_PORT, PAT_ENDPOINT_PORT, SMU_A, SMU_RETURN, PAT_MATCH_THRESHOLD

    choose_chip_dimensions()

    print("\nSelect Move Geometry:")
    print("  [1] Live three-point vectors from current chip placement (recommended)")
    print("  [2] Saved three-point vectors from previous placement")
    print("  [3] Nominal pitch only")
    geometry_mode = input("Choice [1, 2, or 3] (Default=1): ").strip()
    if geometry_mode not in {"1", "2", "3"}:
        geometry_mode = "1"

    start_row_label, end_row_label = choose_scan_row_range()

    if geometry_mode in {"1", "2"}:
        row_step_mils = CAL_ROW_VECTOR[1]
    else:
        pitch_input = input(f"Enter Die Pitch in MILS (Default={DIE_PITCH_MILS}): ").strip()
        if pitch_input:
            try:
                DIE_PITCH_MILS = float(pitch_input)
            except ValueError:
                print("Invalid pitch input; using default.")

        default_row_step_mils = -DIE_PITCH_MILS
        row_step_input = input(
            f"Enter signed row step in MILS for moving down one row "
            f"(Default={default_row_step_mils}; enter +{DIE_PITCH_MILS} if needed): "
        ).strip()
        if row_step_input:
            try:
                row_step_mils = float(row_step_input)
            except ValueError:
                print("Invalid row step input; using default.")
                row_step_mils = default_row_step_mils
        else:
            row_step_mils = default_row_step_mils

    row_anchor_input = input(
        "Use a current-run absolute target for the first die of each row? "
        "[Y/n] (remaining dies use relative moves): "
    ).strip().lower()
    use_absolute_row_anchors = row_anchor_input not in {"n", "no", "0", "false"}

    SMU_A = choose_smu_channel()
    SMU_RETURN = choose_return_channel(SMU_A)
    DATA_DIR = choose_data_directory()

    print("\nSelect Measurement Mode:")
    print("  [1] I/V Sweep: 0 V -> 500 mV, double, 201 steps, 100 uA")
    print("  [2] Forming only: 0 V -> 3 V, double, 201 steps, 800 uA")
    print("  [3] PositiveIVdouble + NegativeIVdouble")
    print("  [4] Forming + PositiveIVdouble + NegativeIVdouble")
    print("  [5] Vread: 0 V -> 250 mV, single, 6 steps, 500 uA")
    print("  [6] Forming - W: 0 V -> 2 V, double, 201 steps, 500 uA")
    print("  [7] PositiveIVdouble - W + NegativeIVdouble - W")
    print("  [8] Forming - W + Positive/Negative IV - W")
    print("  [9] DC Transient Capacitance (MM 10)")
    print("  [10] Create a new custom DC sweep test")
    mode = input("Choice [1-10]: ").strip()
    if mode not in MEASUREMENT_MODE_NAMES:
        mode = "1"
    if mode == "10":
        create_custom_sweep_profile()

    repeat_input = input(
        "How many measurement cycles per die? (Default=1): "
    ).strip()
    if repeat_input:
        try:
            measurement_repeats = max(1, int(repeat_input))
        except ValueError:
            print("Invalid repeat count; using 1 sweep per die.")
            measurement_repeats = 1
    else:
        measurement_repeats = 1

    print("\nSelect PAT Correction Scope:")
    print("  [1] Correct only the first die of each row (recommended)")
    print("  [2] Correct every die")
    print("  [3] Disable PAT teach/correct")
    correction_scope_input = input("Choice [1, 2, or 3] (Default=1): ").strip()
    correction_scope = {
        "2": "every_die",
        "3": "disabled",
    }.get(correction_scope_input, "row_start")
    use_pattern_matching = correction_scope != "disabled"

    if use_pattern_matching:
        PAT_MATCH_THRESHOLD = choose_pat_match_threshold()
        reteach_input = input(
            "Reteach PAT template at each new row start? [Y/n] "
            "(choose n if all rows have the same shape): "
        ).strip().lower()
        reteach_each_row = reteach_input not in {"n", "no", "0", "false"}
    else:
        reteach_each_row = False

    print("\nSelect Active Network Routing Path for P200L Server:")
    print(f"  [1] Dedicated Direct Link-Local Interface (Target Address: {IP_DIRECT})")
    print(f"  [2] Lab Subnet Workstation IP Routing Mode (Target Address: {IP_NETWORK})")
    selection = input("Select Destination Profile Indicator [1 or 2] (Default=1): ").strip()
    ACTIVE_PROBER_IP = IP_NETWORK if selection == "2" else IP_DIRECT

    if use_pattern_matching:
        pat_port_input = input(
            f"Enter netProbe Router/Video TCP port for PAT commands (Default={PAT_ROUTER_PORT}; "
            "do not use multicast 6668): "
        ).strip()
        if pat_port_input:
            try:
                PAT_ROUTER_PORT = int(pat_port_input)
                PAT_ENDPOINT_PORT = PAT_ROUTER_PORT
            except ValueError:
                print("Invalid PAT port input; using default.")

    print(f" -> Live Prober Pipeline Endpoint locked on: {ACTIVE_PROBER_IP}\n")
    print(f" -> Motion port: {PROBER_PORT}")
    print(f" -> Active/source B1500 SMU channel: SMU{SMU_A}")
    print(f" -> Return/ground terminal: {terminal_label(SMU_RETURN)}")
    print(f" -> Measurement recipe: [{mode}] {MEASUREMENT_MODE_NAMES[mode]}")
    print(f" -> Measurement repeats per die: {measurement_repeats}")
    if mode != "9":
        preview_profiles = {
            "1": ["iv_sweep"],
            "2": ["forming"],
            "3": ["positive_iv", "negative_iv"],
            "4": ["forming", "positive_iv", "negative_iv"],
            "5": ["vread"],
            "6": ["forming_w"],
            "7": ["positive_iv_w", "negative_iv_w"],
            "8": ["forming_w", "positive_iv_w", "negative_iv_w"],
            "10": ["custom"],
        }[mode]
        for profile_key in preview_profiles:
            profile = RRAM_SWEEP_PROFILES[profile_key]
            direction = "double" if profile["mode"] in {3, 4} else "single"
            print(
                f" -> {profile['label']}: {direction}, linear, "
                f"{profile['start_v']:g} V -> {profile['stop_v']:g} V, "
                f"steps={profile['steps']}, compliance={profile['compliance_a']:g} A, "
                "power compliance=OFF"
            )
    if use_pattern_matching:
        print(f" -> PAT teach/correct enabled; preferred PAT/Video Router port: {PAT_ROUTER_PORT}\n")
        print(f" -> PAT image match threshold: {PAT_MATCH_THRESHOLD:.3f}")
        print(
            " -> PAT compare/correct is only performed after an indexed move "
            "while the probe is verified UP."
        )
        if correction_scope == "row_start":
            print(
                " -> PAT correction scope: first die of each row only "
                "(the first die of this run is aligned manually)"
            )
        else:
            print(" -> PAT correction scope: every die after movement")
        if reteach_each_row:
            print(" -> Row reteach enabled: a new template will be taught at each row start")
        else:
            print(" -> Row reteach disabled: the first taught template will be reused for all rows")
    else:
        print(" -> PAT teach/correct disabled; mechanical-only stepping mode\n")
    print(
        f" -> Serpentine route: rows {start_row_label}-{end_row_label} "
        f"({ROW_LABELS.index(end_row_label) - ROW_LABELS.index(start_row_label) + 1} rows) "
        f"x {len(COLUMN_LABELS)} columns = "
        f"{(ROW_LABELS.index(end_row_label) - ROW_LABELS.index(start_row_label) + 1) * len(COLUMN_LABELS)} dies"
    )
    first_row, first_column = get_first_scan_site(start_row_label)
    print(f" -> First die for this run: {first_row}{first_column:02d}")
    print(f" -> Output data folder: {os.path.abspath(DATA_DIR)}")
    if use_pattern_matching:
        print(
            " -> Automatic row-anchor failure action: "
            f"{ROW_ANCHOR_FAILURE_ACTION}"
        )
    if geometry_mode == "1":
        print(
            " -> Live calibrated relative-vector stepping selected\n"
            f"    You will record {ROW_LABELS[0]}{COLUMN_LABELS[0]:02d}, "
            f"{ROW_LABELS[0]}{COLUMN_LABELS[-1]:02d}, and "
            f"{ROW_LABELS[-1]}{COLUMN_LABELS[0]:02d} after the P200L connection starts.\n"
        )
    elif geometry_mode == "2":
        print(
            " -> Saved three-point relative-vector stepping selected\n"
            f"    Column vector: ({CAL_COLUMN_VECTOR[0]:.6f}, "
            f"{CAL_COLUMN_VECTOR[1]:.6f}) mil/die\n"
            f"    Row vector: ({CAL_ROW_VECTOR[0]:.6f}, "
            f"{CAL_ROW_VECTOR[1]:.6f}) mil/row\n"
            f"    First move A01->A02: ({CAL_COLUMN_VECTOR[0]:.6f}, "
            f"{CAL_COLUMN_VECTOR[1]:.6f}) mil\n"
            f"    Row move row-to-row: ({CAL_ROW_VECTOR[0]:.6f}, "
            f"{CAL_ROW_VECTOR[1]:.6f}) mil\n"
        )
    else:
        print(f" -> Column pitch: {DIE_PITCH_MILS:.4f} mil; row step: {row_step_mils:.4f} mil\n")
    if use_absolute_row_anchors:
        print(
            " -> Hybrid movement enabled: current-run absolute row-start anchors, "
            "relative moves inside each row\n"
        )
    else:
        print(" -> Relative movement enabled for both row transitions and die steps\n")
    return (
        mode,
        row_step_mils,
        correction_scope,
        reteach_each_row,
        geometry_mode,
        use_absolute_row_anchors,
        start_row_label,
        end_row_label,
        measurement_repeats,
    )


def main(runtime_options) -> None:
    global ACTIVE_TOUCHDOWN_Z_MIL

    print("=" * 60)
    print("Automated Multi-Die Indexing & Parametric Test Loop")
    print("=" * 60)

    (
        mode,
        row_step_mils,
        correction_scope,
        reteach_each_row,
        geometry_mode,
        use_absolute_row_anchors,
        start_row_label,
        end_row_label,
        measurement_repeats,
    ) = runtime_options
    use_pattern_matching = correction_scope != "disabled"
    first_scan_row, first_scan_column = get_first_scan_site(start_row_label)
    first_scan_label = f"{first_scan_row}{first_scan_column:02d}"

    rm = pyvisa.ResourceManager()
    try:
        b1500 = rm.open_resource(B1500A_VISA)
        b1500.timeout = 30000
        b1500.write_termination = "\r\n"
        b1500.read_termination = "\n"
        print(f"Connected to Parameter Analyzer: {b1500.query('*IDN?').strip()}")
    except Exception as exc:
        print(f"CRITICAL: Parameter analyzer handshake failed: {exc}")
        return

    probe_is_up = False
    try:
        print("\n[STEP 1: INITIAL BENCH ALIGNMENT & MECHANICAL TOUCHDOWN]")
        initial_touch_label = (
            f"{ROW_LABELS[0]}{COLUMN_LABELS[0]:02d}"
            if geometry_mode == "1"
            else first_scan_label
        )
        input(
            f"  -> Press ENTER once needles are safely contacting "
            f"{initial_touch_label} manually "
            "to launch sequence..."
        )

        send_prober_command("*IDN?")
        send_prober_command(":JOY:DISABLE true")

        if geometry_mode == "1":
            (
                column_vector_mils,
                row_vector_mils,
                run_a1_xy,
            ) = capture_live_calibration_vectors(
                first_scan_row,
                first_scan_column,
                row_step_mils,
            )
            positioning_mode = "live_vectors"
        elif geometry_mode == "2":
            column_vector_mils, row_vector_mils = CAL_COLUMN_VECTOR, CAL_ROW_VECTOR
            run_first_xy = query_prober_xy_mils()
            first_offset_x, first_offset_y = get_site_offset_from_a1(
                first_scan_row,
                first_scan_column,
                column_vector_mils,
                row_vector_mils,
                row_step_mils,
            )
            run_a1_xy = (
                run_first_xy[0] - first_offset_x,
                run_first_xy[1] - first_offset_y,
            )
            positioning_mode = "saved_vectors"
        else:
            column_vector_mils, row_vector_mils = None, None
            run_first_xy = query_prober_xy_mils()
            first_offset_x, first_offset_y = get_site_offset_from_a1(
                first_scan_row,
                first_scan_column,
                column_vector_mils,
                row_vector_mils,
                row_step_mils,
            )
            run_a1_xy = (
                run_first_xy[0] - first_offset_x,
                run_first_xy[1] - first_offset_y,
            )
            positioning_mode = "nominal_pitch"

        if use_absolute_row_anchors:
            positioning_mode += "_absolute_row_anchors"
            print(
                f"Current-run {ROW_LABELS[0]}{COLUMN_LABELS[0]:02d} absolute anchor: "
                f"X={run_a1_xy[0]:.4f}, "
                f"Y={run_a1_xy[1]:.4f} mil"
            )
        else:
            positioning_mode += "_relative_only"

        _, _, ACTIVE_TOUCHDOWN_Z_MIL = query_prober_xyz_mils()
        print(
            f"Touchdown Z safety reference recorded: "
            f"{ACTIVE_TOUCHDOWN_Z_MIL:.4f} mil"
        )
        print(
            f" -> XY motion will be blocked unless probe Z verifies at least "
            f"{PROBE_UP_MIN_DELTA_MIL:.2f} mil above this touchdown reference."
        )

        if use_pattern_matching:
            detect_pat_endpoint()

        template_path = OUTPUT_FILES.template_path
        route = build_serpentine_route(
            row_step_mils,
            column_vector_mils,
            row_vector_mils,
            start_row_label,
            end_row_label,
        )
        run_start = time.time()
        timing_records = []
        skipped_rows = set()
        uncorrected_rows = set()
        timing_path = OUTPUT_FILES.timing_path
        print(
            f"Run timer started at "
            f"{datetime.datetime.fromtimestamp(run_start).strftime('%Y-%m-%d %H:%M:%S')}"
        )

        for site in route:
            site_start = time.time()
            die_label = f"{site.label}_{session_id}"
            correction_attempted = False
            correction_ok = None
            correction_initial_ok = None
            correction_result = None
            recovery_action = ""
            correction_failed_initially = False
            row_anchor_uncorrected = site.row in uncorrected_rows
            measurement_skipped = site.row in skipped_rows
            repeat_elapsed_s = []
            repeats_completed = 0
            print("\n" + "-" * 60)
            print(
                f"EXECUTING RUN SEQUENCE: DIE {site.label} "
                f"[{site.index} / {len(route)}]"
            )
            print("-" * 60)

            if site.index > 1:
                if not probe_is_up:
                    raise_probe_or_abort(
                        ACTIVE_TOUCHDOWN_Z_MIL,
                        context=f"moving to {site.label}",
                    )
                    probe_is_up = True
                    time.sleep(2.0)

                previous_site = route[site.index - 2]
                if (
                    use_pattern_matching
                    and previous_site.index == 1
                ):
                    print(
                        f"Teaching first row template after {previous_site.label} "
                        "measurement and probe-up..."
                    )
                    initialize_pattern_matching(template_path)

                if use_absolute_row_anchors and site.starts_row:
                    require_probe_up_for_lateral_motion(
                        f"absolute row-anchor move to {site.label}"
                    )
                    target_x = run_a1_xy[0] + float(site.calibrated_x_from_a1_mils)
                    target_y = run_a1_xy[1] + float(site.calibrated_y_from_a1_mils)
                    print(
                        f"Anchoring row {site.row} at {site.label} with current-run "
                        f"absolute target: X={target_x:.4f} mil, Y={target_y:.4f} mil"
                    )
                    send_prober_command(
                        f":PRB:MOV:XYA {target_x:.4f} {target_y:.4f}"
                    )
                elif column_vector_mils is not None and row_vector_mils is not None:
                    print(
                        f"Moving to {site.label} with calibrated vector: "
                        f"dx={site.dx_mils:.4f} mil, "
                        f"dy={site.dy_mils:.4f} mil"
                    )
                    require_probe_up_for_lateral_motion(
                        f"relative vector move to {site.label}"
                    )
                    send_prober_command(
                        f":PRB:MOV:XYRE {site.dx_mils:.4f} {site.dy_mils:.4f}"
                    )
                else:
                    print(
                        f"Moving from previous die to {site.label}: "
                        f"dx={site.dx_mils:.4f} mil, dy={site.dy_mils:.4f} mil"
                    )
                    require_probe_up_for_lateral_motion(
                        f"nominal relative move to {site.label}"
                    )
                    send_prober_command(
                        f":PRB:MOV:XYRE {site.dx_mils:.4f} {site.dy_mils:.4f}"
                    )
                time.sleep(1.2)

                should_correct = not measurement_skipped and use_pattern_matching and (
                    correction_scope == "every_die" or site.starts_row
                )
                if should_correct:
                    correction_attempted = True
                    correction_result = correct_position_with_pattern()
                    correction_initial_ok = correction_result.validated
                    correction_ok = correction_result.validated
                    if site.starts_row and not correction_ok:
                        correction_failed_initially = True
                        recovery_action = resolve_failed_row_anchor(
                            site.row,
                            site.label,
                        )
                        if recovery_action == "corrected":
                            correction_ok = True
                        elif recovery_action == "continue_uncorrected":
                            uncorrected_rows.add(site.row)
                            row_anchor_uncorrected = True
                            correction_ok = False
                        elif recovery_action == "skip":
                            skipped_rows.add(site.row)
                            uncorrected_rows.add(site.row)
                            row_anchor_uncorrected = True
                            measurement_skipped = True
                elif use_pattern_matching:
                    if measurement_skipped:
                        print(
                            f"Row {site.row} is marked skipped; moving with the probe up "
                            "to preserve the route."
                        )
                    else:
                        print(
                            "PAT correction skipped inside this row; "
                            "using the selected relative die-step geometry."
                        )
                else:
                    print("PAT correction disabled; using mechanical index position only.")

                if (
                    use_pattern_matching
                    and reteach_each_row
                    and correction_ok is True
                    and not correction_failed_initially
                    and site.starts_row
                    and site.row != start_row_label
                ):
                    print(f"Teaching new row template at row {site.row} start die {site.label}...")
                    initialize_pattern_matching(template_path)
                elif (
                    use_pattern_matching
                    and reteach_each_row
                    and correction_failed_initially
                    and site.starts_row
                    and site.row != start_row_label
                ):
                    print(
                        f"WARNING: Row {site.row} reteach suppressed because its initial "
                        f"anchor match at {site.label} failed."
                    )

                if not measurement_skipped:
                    send_prober_command(":PRB:DN")
                    # send_prober_command(":PRB:MOV:ZRE 19.685")
                    probe_is_up = False
                    time.sleep(1.5)

            if measurement_skipped:
                print(
                    f"Measurement skipped for {site.label} because row {site.row} "
                    "was rejected at its PAT anchor."
                )
            else:
                print(
                    f"4. Triggering test mode {mode} "
                    f"({measurement_repeats} sweep(s) on this die)..."
                )
                for repeat_index in range(1, measurement_repeats + 1):
                    repeat_start = time.time()
                    repeat_suffix = (
                        f"_r{repeat_index:02d}"
                        if measurement_repeats > 1
                        else ""
                    )
                    print(
                        f"   -> Measurement repeat "
                        f"{repeat_index}/{measurement_repeats}"
                    )
                    if mode == "9":
                        execute_transient_sampling(
                            b1500,
                            file_prefix=f"Cap_{die_label}{repeat_suffix}",
                        )
                    else:
                        execute_rram_measurement_sequence(
                            b1500,
                            mode=mode,
                            file_prefix=f"{die_label}{repeat_suffix}",
                            repeat_index=repeat_index,
                        )
                    repeats_completed += 1
                    repeat_elapsed_s.append(round(time.time() - repeat_start, 3))
                    time.sleep(0.5)

            site_end = time.time()
            site_elapsed_s = site_end - site_start
            cumulative_elapsed_s = site_end - run_start
            timing_records.append(
                {
                    "Die": site.label,
                    "Index": site.index,
                    "Row": site.row,
                    "Column": site.column,
                    "Chip_Row_Count": len(ROW_LABELS),
                    "Chip_Column_Count": len(COLUMN_LABELS),
                    "Scan_Start_Row": start_row_label,
                    "Scan_End_Row": end_row_label,
                    "Measurement_Mode": mode,
                    "Active_SMU": SMU_A,
                    "Return_Terminal": terminal_label(SMU_RETURN),
                    "Positioning_Mode": positioning_mode,
                    "PAT_Correction_Scope": correction_scope,
                    "PAT_Match_Threshold_Setting": (
                        PAT_MATCH_THRESHOLD if use_pattern_matching else None
                    ),
                    "PAT_Correction_Attempted": correction_attempted,
                    "PAT_Correction_Validated": correction_ok,
                    "PAT_Initial_Correction_Validated": correction_initial_ok,
                    "PAT_Recovery_Action": recovery_action,
                    "PAT_Attempts": (
                        correction_result.attempts if correction_result else None
                    ),
                    "PAT_Initial_X_mil": (
                        correction_result.initial_x_mil if correction_result else None
                    ),
                    "PAT_Initial_Y_mil": (
                        correction_result.initial_y_mil if correction_result else None
                    ),
                    "PAT_Initial_Score": (
                        correction_result.initial_score if correction_result else None
                    ),
                    "PAT_Initial_Threshold": (
                        correction_result.initial_threshold
                        if correction_result
                        else None
                    ),
                    "PAT_Applied_X_mil": (
                        correction_result.applied_x_mil if correction_result else None
                    ),
                    "PAT_Applied_Y_mil": (
                        correction_result.applied_y_mil if correction_result else None
                    ),
                    "PAT_Residual_X_mil": (
                        correction_result.residual_x_mil if correction_result else None
                    ),
                    "PAT_Residual_Y_mil": (
                        correction_result.residual_y_mil if correction_result else None
                    ),
                    "PAT_Residual_Magnitude_mil": (
                        correction_result.residual_magnitude_mil
                        if correction_result
                        else None
                    ),
                    "PAT_Verify_Score": (
                        correction_result.verify_score if correction_result else None
                    ),
                    "PAT_Verify_Threshold": (
                        correction_result.verify_threshold if correction_result else None
                    ),
                    "PAT_Failure_Reason": (
                        correction_result.failure_reason if correction_result else ""
                    ),
                    "Row_Anchor_Uncorrected": row_anchor_uncorrected,
                    "Measurement_Skipped": measurement_skipped,
                    "Measurement_Repeats_Requested": measurement_repeats,
                    "Measurement_Repeats_Completed": repeats_completed,
                    "Measurement_Repeat_Elapsed_s": ";".join(
                        str(value) for value in repeat_elapsed_s
                    ),
                    "Calibrated_X_From_A1_mil": site.calibrated_x_from_a1_mils,
                    "Calibrated_Y_From_A1_mil": site.calibrated_y_from_a1_mils,
                    "Start_Time": datetime.datetime.fromtimestamp(site_start).strftime("%Y-%m-%d %H:%M:%S"),
                    "End_Time": datetime.datetime.fromtimestamp(site_end).strftime("%Y-%m-%d %H:%M:%S"),
                    "Elapsed_s": round(site_elapsed_s, 3),
                    "Cumulative_Elapsed_s": round(cumulative_elapsed_s, 3),
                }
            )
            OUTPUT_FILES.save_timing_records(timing_records)
            remaining_sites = len(route) - site.index
            avg_site_s = cumulative_elapsed_s / site.index
            eta_s = avg_site_s * remaining_sites
            print(
                f"Timing: die {site.label} took {format_elapsed(site_elapsed_s)}; "
                f"total elapsed {format_elapsed(cumulative_elapsed_s)}; "
                f"estimated remaining {format_elapsed(eta_s)}"
            )

        if skipped_rows:
            print(
                "\nSerpentine run completed with skipped rows: "
                + ", ".join(sorted(skipped_rows))
            )
        else:
            print("\nAll serpentine chip locations tested successfully!")
        if uncorrected_rows:
            print(
                "Rows measured without verified PAT row anchor: "
                + ", ".join(sorted(uncorrected_rows))
            )
        total_elapsed_s = time.time() - run_start
        print(f"Timing report saved: {timing_path}")
        print(f"Total run time: {format_elapsed(total_elapsed_s)} ({total_elapsed_s:.1f} s)")
        if not probe_is_up:
            raise_probe_or_abort(
                ACTIVE_TOUCHDOWN_Z_MIL,
                context="final cleanup raise",
            )
            probe_is_up = True

    except Exception as runtime_fault:
        print(f"\n[EXECUTION ABORTED]: {runtime_fault}")
        if isinstance(runtime_fault, ProbeSafetyInterlock):
            print(
                "SAFETY STOP: probe-up was not verified. No further automated "
                "prober motion will be attempted. Inspect and recover manually."
            )
        elif not probe_is_up:
            try:
                raise_probe_or_abort(
                    ACTIVE_TOUCHDOWN_Z_MIL,
                    context="runtime fault cleanup",
                )
                probe_is_up = True
                print("Probe raised after runtime fault.")
            except Exception as probe_fault:
                print(f"WARNING: Could not raise probe after runtime fault: {probe_fault}")
    finally:
        try:
            try:
                b1500.write("CL")
            except Exception as exc:
                print(f"WARNING: Could not clear B1500A during cleanup: {exc}")
            try:
                b1500.close()
            except Exception as exc:
                print(f"WARNING: Could not close B1500A session cleanly: {exc}")
        finally:
            try:
                send_prober_command(":JOY:DISABLE false", require_success=False)
            except Exception as exc:
                print(f"WARNING: Could not re-enable joystick cleanly: {exc}")
        print("System isolated cleanly.")


if __name__ == "__main__":
    ProbeAutomationMain(run_with_output_log).run()
