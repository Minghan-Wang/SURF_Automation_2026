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
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import pyvisa


IP_DIRECT = "169.254.22.73"
IP_NETWORK = "10.186.130.63"

# The P200L server port used successfully by the existing motion commands.
PROBER_PORT = int(os.environ.get("P200L_PROBER_PORT", "4444"))

# Per netProbe 7 P200L Rev. E, Router exposes the Video/PAT command set.
PAT_ROUTER_PORT = int(os.environ.get("P200L_PAT_PORT", "7777"))
PAT_ENDPOINT_PORT = PAT_ROUTER_PORT

B1500A_VISA = "GPIB0::10::INSTR"
SMU_A = 2
MM_TO_MIL = 39.3701
IV_SWEEP_MODE = 3  # 1 = single linear, 3 = double linear: start -> stop -> start
IV_START_V = 0.0
IV_STOP_V = 0.5
IV_STEPS = 30
IV_COMPLIANCE_A = 10E-6

DIE_PITCH_MILS = 15.748
ROW_LABELS = [chr(code) for code in range(ord("A"), ord("Q") + 1)]
COLUMN_LABELS = list(range(1, 17))

# Saved example die-center coordinates from one earlier mounting.
# These are useful as a fallback, but live calibration is better because each
# chip placement changes the effective row/column vectors.
CAL_A1_XY = (-3813.454, 3999.546)
CAL_A16_XY = (-3577.103, 3997.034)
CAL_Q1_XY = (-3816.668, 3745.053)
CAL_COLUMN_VECTOR = (
    (CAL_A16_XY[0] - CAL_A1_XY[0]) / 15.0,
    (CAL_A16_XY[1] - CAL_A1_XY[1]) / 15.0,
)
CAL_ROW_VECTOR = (
    (CAL_Q1_XY[0] - CAL_A1_XY[0]) / 16.0,
    (CAL_Q1_XY[1] - CAL_A1_XY[1]) / 16.0,
)

PAT_CAMERA_INDEX = 0
PAT_MATCH_THRESHOLD = 0.80
PAT_MAX_CORRECTION_MIL = 3.0
NETPROBE_TEMPLATE_CAPTURE_PATH = os.environ.get(
    "P200L_TEMPLATE_CAPTURE_PATH",
    "C:/netProbe7/RRAM_first_live_taught_template.png",
)

DATA_DIR = "data"
os.makedirs(DATA_DIR, exist_ok=True)
session_id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
ACTIVE_PROBER_IP = IP_DIRECT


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


def build_serpentine_route(
    row_step_mils: float,
    column_vector_mils: tuple[float, float] | None,
    row_vector_mils: tuple[float, float] | None,
) -> list[DieSite]:
    route = []
    previous_x = None
    previous_y = None
    use_vectors = column_vector_mils is not None and row_vector_mils is not None

    for row_index, row_label in enumerate(ROW_LABELS):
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


def format_elapsed(seconds: float) -> str:
    total_seconds = int(round(seconds))
    hours, remainder = divmod(total_seconds, 3600)
    minutes, secs = divmod(remainder, 60)
    if hours:
        return f"{hours:d}h {minutes:02d}m {secs:02d}s"
    return f"{minutes:d}m {secs:02d}s"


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


def query_prober_xy_mils() -> tuple[float, float]:
    """Read the current compensated XY position in the P200L user coordinate frame."""
    response = send_prober_command(":PRB:POS:XYZ?")
    values = [
        float(x)
        for x in re.findall(
            r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][-+]?\d+)?",
            response.data,
        )
    ]
    if len(values) < 2:
        raise RuntimeError(
            f"Could not parse XY position from :PRB:POS:XYZ? response {response.data!r}"
        )
    return values[0], values[1]


def capture_live_calibration_vectors() -> tuple[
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

    input("  -> Keep the probe centered on A01. Press ENTER to record A01 XY...")
    a1_xy = query_prober_xy_mils()
    print(f"     A01 recorded at X={a1_xy[0]:.4f}, Y={a1_xy[1]:.4f} mil")

    send_prober_command(":JOY:DISABLE false")
    print("  -> Joystick is enabled for manual calibration moves.")

    input("  -> Lift safely, manually center on A16, then press ENTER to record A16 XY...")
    a16_xy = query_prober_xy_mils()
    print(f"     A16 recorded at X={a16_xy[0]:.4f}, Y={a16_xy[1]:.4f} mil")

    input("  -> Manually center on Q01, then press ENTER to record Q01 XY...")
    q1_xy = query_prober_xy_mils()
    print(f"     Q01 recorded at X={q1_xy[0]:.4f}, Y={q1_xy[1]:.4f} mil")

    column_vector = (
        (a16_xy[0] - a1_xy[0]) / (len(COLUMN_LABELS) - 1),
        (a16_xy[1] - a1_xy[1]) / (len(COLUMN_LABELS) - 1),
    )
    row_vector = (
        (q1_xy[0] - a1_xy[0]) / (len(ROW_LABELS) - 1),
        (q1_xy[1] - a1_xy[1]) / (len(ROW_LABELS) - 1),
    )

    print(
        "     Live column vector A01->A02: "
        f"({column_vector[0]:.6f}, {column_vector[1]:.6f}) mil/die"
    )
    print(
        "     Live row vector A01->B01: "
        f"({row_vector[0]:.6f}, {row_vector[1]:.6f}) mil/row"
    )

    input(
        "  -> Manually return to A01 center with needles safely touching, "
        "then press ENTER to start the automated loop..."
    )
    run_a1_xy = query_prober_xy_mils()
    print(
        f"     Current-run A01 anchor: X={run_a1_xy[0]:.4f}, "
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

    print("Teaching pattern template on Die 1 from active camera...")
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


def correct_position_with_pattern() -> bool:
    print("--- PERFORMING PATTERN CORRECTION ---")
    measured = send_pat_command(":PAT:CORRECT?").data
    print(f"Measured correction data: {measured or '<empty>'}")

    xerr_mm, yerr_mm, score, threshold = parse_pat_correction(measured)
    if score < threshold:
        print(
            f"WARNING: Pattern score {score:.3f} is below threshold {threshold:.3f}; "
            "skipping correction movement."
        )
        return False

    x_correction_mil = xerr_mm * MM_TO_MIL
    y_correction_mil = yerr_mm * MM_TO_MIL
    correction_magnitude_mil = float(np.hypot(x_correction_mil, y_correction_mil))
    if correction_magnitude_mil > PAT_MAX_CORRECTION_MIL:
        print(
            f"WARNING: PAT correction magnitude {correction_magnitude_mil:.3f} mil "
            f"exceeds safety limit {PAT_MAX_CORRECTION_MIL:.3f} mil; skipping movement."
        )
        return False

    # Apply the exact offset returned by CORRECT? so there is no second image match.
    send_prober_command(
        f":PRB:MOV:XYRE {x_correction_mil:.4f} {y_correction_mil:.4f}"
    )

    print(
        "Validated PAT correction applied: "
        f"X={xerr_mm:.6f} mm ({x_correction_mil:.4f} mil), "
        f"Y={yerr_mm:.6f} mm ({y_correction_mil:.4f} mil), "
        f"score={score:.3f}, threshold={threshold:.3f}"
    )
    return True


def build_iv_voltage_axis(num_points: int) -> list[float]:
    if IV_SWEEP_MODE in {3, 4} and num_points > IV_STEPS:
        forward_count = (num_points + 1) // 2
        reverse_count = num_points - forward_count
        forward = np.linspace(IV_START_V, IV_STOP_V, forward_count)
        reverse = np.linspace(IV_STOP_V, IV_START_V, reverse_count + 1)[1:]
        return list(np.concatenate([forward, reverse]))
    return list(np.linspace(IV_START_V, IV_STOP_V, num_points))


def execute_iv_sweep(b1500, file_prefix: str) -> None:
    print(f"\n--- [B1500A]: Starting single-SMU execute_iv_sweep sequence for {file_prefix} ---")
    b1500.clear()
    time.sleep(0.1)
    b1500.write("*RST")
    b1500.write("*CLS")
    b1500.write(f"MM 2,{SMU_A}")
    b1500.write(f"CMM {SMU_A},0")
    b1500.write(f"CN {SMU_A}")
    b1500.write("FMT 21")
    b1500.write(
        f"WV {int(SMU_A)},{IV_SWEEP_MODE},0,{IV_START_V},{IV_STOP_V},"
        f"{IV_STEPS},{IV_COMPLIANCE_A}"
    )

    sweep_name = "double" if IV_SWEEP_MODE in {3, 4} else "single"
    print(f"[B1500A]: Triggering {sweep_name} analog staircase sweep on SMU {SMU_A}...")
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
        num_points = (2 * IV_STEPS - 1) if IV_SWEEP_MODE in {3, 4} else IV_STEPS

    if num_points == 0:
        print(" -> [B1500A Warning]: Buffer queue is empty.")
        try:
            print(f"    Mainframe Error Code Register: {b1500.query('ERR?').strip()}")
        except Exception:
            pass
        return

    raw_stream = b1500.read().strip()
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
        voltages = build_iv_voltage_axis(len(currents))

    n_points = min(len(voltages), len(currents))
    if n_points == 0:
        print(" -> [B1500A Error]: Data processing loop found empty measurement registers.")
        return

    df = pd.DataFrame({"Voltage_V": voltages[:n_points], "Current_A": currents[:n_points]})
    df.to_csv(os.path.join(DATA_DIR, f"sweep_{file_prefix}.csv"), index=False)

    fig, ax = plt.subplots(figsize=(6, 4))
    ax.plot(df["Voltage_V"], df["Current_A"] * 1e6, marker="o", color="crimson")
    ax.set_title(f"I-V Characteristic ({sweep_name} sweep, SMU{SMU_A}-GNDU) - {file_prefix}")
    ax.set_xlabel("Measured Voltage (V)")
    ax.set_ylabel("Measured Current (uA)")
    ax.grid(True, linestyle="--")
    fig.savefig(os.path.join(DATA_DIR, f"plot_{file_prefix}.png"), dpi=100, bbox_inches="tight")
    plt.close(fig)
    print(f" -> [SUCCESS]: Exported data files for location marker: {file_prefix}")


def execute_transient_sampling(b1500, file_prefix: str) -> None:
    print(f"\n--- [B1500A]: Starting single-SMU execute_transient_sampling sequence for {file_prefix} ---")
    b1500.clear()
    time.sleep(0.1)
    b1500.write("*RST")
    b1500.write("*CLS")
    b1500.write(f"MM 10,{SMU_A}")
    b1500.write(f"CMM {SMU_A},0")
    b1500.write(f"CN {SMU_A}")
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

    raw_stream = b1500.read().strip()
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

    df = pd.DataFrame({"Time_S": timestamps[:n_points], "Current_A": currents[:n_points]})
    time_arr = np.array(timestamps[:n_points])
    curr_arr = np.array(currents[:n_points])
    leakage_offset = np.mean(curr_arr[-5:])
    curr_arr = curr_arr - leakage_offset

    mask = curr_arr > 0
    total_charge_q = np.trapz(curr_arr[mask], time_arr[mask])
    measured_capacitance_f = total_charge_q / 1.0
    print(f" -> [CALCULATED]: C = {abs(measured_capacitance_f * 1e12):.2f} pF")

    df.to_csv(os.path.join(DATA_DIR, f"transient_{file_prefix}.csv"), index=False)
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.plot(df["Time_S"], df["Current_A"] * 1e6, marker="o", color="darkblue")
    ax.set_title(f"Capacitor Transient (MM10) - {file_prefix}\nC = {measured_capacitance_f * 1e12:.2f} pF")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Charging Current (uA)")
    ax.grid(True)
    fig.savefig(os.path.join(DATA_DIR, f"plot_{file_prefix}.png"), dpi=100)
    plt.close(fig)
    print(f" -> [SUCCESS]: Exported data files for {file_prefix}")


def choose_runtime_options() -> tuple[str, float, str, bool, str, bool]:
    global ACTIVE_PROBER_IP, DIE_PITCH_MILS, PAT_ROUTER_PORT, PAT_ENDPOINT_PORT

    print("\nSelect Move Geometry:")
    print("  [1] Live three-point vectors from current chip placement (recommended)")
    print("  [2] Saved three-point vectors from previous placement")
    print("  [3] Nominal pitch only")
    geometry_mode = input("Choice [1, 2, or 3] (Default=1): ").strip()
    if geometry_mode not in {"1", "2", "3"}:
        geometry_mode = "1"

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

    print("\nSelect Measurement Mode:")
    print("  [1] DC I-V Sweep (MM 2)")
    print("  [2] DC Transient Capacitance (MM 10)")
    mode = input("Choice [1 or 2]: ").strip()
    if mode not in {"1", "2"}:
        mode = "1"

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
    if use_pattern_matching:
        print(f" -> PAT teach/correct enabled; preferred PAT/Video Router port: {PAT_ROUTER_PORT}\n")
        if correction_scope == "row_start":
            print(
                " -> PAT correction scope: first die of each row only "
                "(A01 is aligned manually)"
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
        f" -> Serpentine route: {len(ROW_LABELS)} rows x {len(COLUMN_LABELS)} columns "
        f"= {len(ROW_LABELS) * len(COLUMN_LABELS)} dies"
    )
    if geometry_mode == "1":
        print(
            " -> Live calibrated relative-vector stepping selected\n"
            "    You will record A01, A16, and Q01 after the P200L connection starts.\n"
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
            f"    Row move A16->B16: ({CAL_ROW_VECTOR[0]:.6f}, "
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
    )


def main() -> None:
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
    ) = choose_runtime_options()
    use_pattern_matching = correction_scope != "disabled"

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
        input("  -> Press ENTER once needles are safely contacting Die #1 manually to launch sequence...")

        send_prober_command("*IDN?")
        send_prober_command(":JOY:DISABLE true")

        if geometry_mode == "1":
            (
                column_vector_mils,
                row_vector_mils,
                run_a1_xy,
            ) = capture_live_calibration_vectors()
            positioning_mode = "live_vectors"
        elif geometry_mode == "2":
            column_vector_mils, row_vector_mils = CAL_COLUMN_VECTOR, CAL_ROW_VECTOR
            run_a1_xy = query_prober_xy_mils()
            positioning_mode = "saved_vectors"
        else:
            column_vector_mils, row_vector_mils = None, None
            run_a1_xy = query_prober_xy_mils()
            positioning_mode = "nominal_pitch"

        if use_absolute_row_anchors:
            positioning_mode += "_absolute_row_anchors"
            print(
                f"Current-run A01 absolute anchor: X={run_a1_xy[0]:.4f}, "
                f"Y={run_a1_xy[1]:.4f} mil"
            )
        else:
            positioning_mode += "_relative_only"

        if use_pattern_matching:
            detect_pat_endpoint()

        current_dir = os.getcwd()
        template_path = os.path.join(current_dir, DATA_DIR, "RRAM_correct_template.png").replace("\\", "/")
        route = build_serpentine_route(row_step_mils, column_vector_mils, row_vector_mils)
        run_start = time.time()
        timing_records = []
        timing_path = os.path.join(DATA_DIR, f"run_timing_{session_id}.csv")
        print(
            f"Run timer started at "
            f"{datetime.datetime.fromtimestamp(run_start).strftime('%Y-%m-%d %H:%M:%S')}"
        )

        for site in route:
            site_start = time.time()
            die_label = f"{site.label}_{session_id}"
            print("\n" + "-" * 60)
            print(
                f"EXECUTING RUN SEQUENCE: DIE {site.label} "
                f"[{site.index} / {len(route)}]"
            )
            print("-" * 60)

            if site.index > 1:
                send_prober_command(":PRB:UP")
                # send_prober_command(":PRB:MOV:ZRE -19.685")
                probe_is_up = True
                time.sleep(2.0)

                previous_site = route[site.index - 2]
                if (
                    use_pattern_matching
                    and previous_site.row == ROW_LABELS[0]
                    and previous_site.column == COLUMN_LABELS[0]
                ):
                    print("Teaching first row template after A01 measurement and probe-up...")
                    initialize_pattern_matching(template_path)

                if use_absolute_row_anchors and site.starts_row:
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
                    send_prober_command(
                        f":PRB:MOV:XYRE {site.dx_mils:.4f} {site.dy_mils:.4f}"
                    )
                else:
                    print(
                        f"Moving from previous die to {site.label}: "
                        f"dx={site.dx_mils:.4f} mil, dy={site.dy_mils:.4f} mil"
                    )
                    send_prober_command(
                        f":PRB:MOV:XYRE {site.dx_mils:.4f} {site.dy_mils:.4f}"
                    )
                time.sleep(1.2)

                should_correct = use_pattern_matching and (
                    correction_scope == "every_die" or site.starts_row
                )
                correction_attempted = False
                correction_ok = True
                if should_correct:
                    correction_attempted = True
                    correction_ok = correct_position_with_pattern()
                elif use_pattern_matching:
                    print(
                        "PAT correction skipped inside this row; "
                        "using the selected relative die-step geometry."
                    )
                else:
                    print("PAT correction disabled; using mechanical index position only.")

                if (
                    use_pattern_matching
                    and reteach_each_row
                    and correction_ok
                    and site.starts_row
                    and site.row != ROW_LABELS[0]
                ):
                    print(f"Teaching new row template at row {site.row} start die {site.label}...")
                    initialize_pattern_matching(template_path)
                elif (
                    use_pattern_matching
                    and reteach_each_row
                    and not correction_ok
                    and site.starts_row
                    and site.row != ROW_LABELS[0]
                ):
                    print(
                        f"WARNING: Row {site.row} reteach skipped because correction "
                        f"at {site.label} was not validated."
                    )

                send_prober_command(":PRB:DN")
                # send_prober_command(":PRB:MOV:ZRE 19.685")
                probe_is_up = False
                time.sleep(1.5)

            print(f"4. Triggering test mode {mode}...")
            if mode == "1":
                execute_iv_sweep(b1500, file_prefix=f"IV_{die_label}")
            else:
                execute_transient_sampling(b1500, file_prefix=f"Cap_{die_label}")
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
                    "Positioning_Mode": positioning_mode,
                    "PAT_Correction_Scope": correction_scope,
                    "PAT_Correction_Attempted": correction_attempted if site.index > 1 else False,
                    "PAT_Correction_Validated": correction_ok if site.index > 1 and correction_attempted else None,
                    "Calibrated_X_From_A1_mil": site.calibrated_x_from_a1_mils,
                    "Calibrated_Y_From_A1_mil": site.calibrated_y_from_a1_mils,
                    "Start_Time": datetime.datetime.fromtimestamp(site_start).strftime("%Y-%m-%d %H:%M:%S"),
                    "End_Time": datetime.datetime.fromtimestamp(site_end).strftime("%Y-%m-%d %H:%M:%S"),
                    "Elapsed_s": round(site_elapsed_s, 3),
                    "Cumulative_Elapsed_s": round(cumulative_elapsed_s, 3),
                }
            )
            pd.DataFrame(timing_records).to_csv(timing_path, index=False)
            remaining_sites = len(route) - site.index
            avg_site_s = cumulative_elapsed_s / site.index
            eta_s = avg_site_s * remaining_sites
            print(
                f"Timing: die {site.label} took {format_elapsed(site_elapsed_s)}; "
                f"total elapsed {format_elapsed(cumulative_elapsed_s)}; "
                f"estimated remaining {format_elapsed(eta_s)}"
            )

        print("\nAll serpentine chip locations tested successfully!")
        total_elapsed_s = time.time() - run_start
        print(f"Timing report saved: {timing_path}")
        print(f"Total run time: {format_elapsed(total_elapsed_s)} ({total_elapsed_s:.1f} s)")
        send_prober_command(":PRB:UP")
        # send_prober_command(":PRB:MOV:ZRE -19.685")
        probe_is_up = True

    except Exception as runtime_fault:
        print(f"\n[EXECUTION ABORTED]: {runtime_fault}")
        if not probe_is_up:
            try:
                send_prober_command(":PRB:MOV:ZRE -19.685", require_success=False)
                probe_is_up = True
                print("Probe raised after runtime fault.")
            except Exception as probe_fault:
                print(f"WARNING: Could not raise probe after runtime fault: {probe_fault}")
    finally:
        try:
            b1500.write("CL")
            b1500.close()
        finally:
            try:
                send_prober_command(":JOY:DISABLE false", require_success=False)
            except Exception as exc:
                print(f"WARNING: Could not re-enable joystick cleanly: {exc}")
        print("System isolated cleanly.")


if __name__ == "__main__":
    main()
