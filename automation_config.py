#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""User-editable configuration objects for the P200L/B1500A automation."""

from __future__ import annotations

from dataclasses import dataclass, field
import os


@dataclass
class HardwareConfig:
    ip_direct: str = "169.254.22.73"
    ip_network: str = "10.186.130.63"
    prober_port: int = field(
        default_factory=lambda: int(os.environ.get("P200L_PROBER_PORT", "4444"))
    )
    pat_router_port: int = field(
        default_factory=lambda: int(os.environ.get("P200L_PAT_PORT", "7777"))
    )
    b1500a_visa: str = "GPIB0::10::INSTR"
    default_smu: int = 3
    default_return_channel: str = "GNDU"


@dataclass
class ChipConfig:
    default_row_count: int = 17
    default_column_count: int = 16
    max_row_count: int = 26
    die_pitch_mils: float = 15.748
    cal_a1_xy: tuple[float, float] = (-3813.454, 3999.546)
    cal_a16_xy: tuple[float, float] = (-3577.103, 3997.034)
    cal_q1_xy: tuple[float, float] = (-3816.668, 3745.053)

    @property
    def saved_column_vector(self) -> tuple[float, float]:
        return (
            (self.cal_a16_xy[0] - self.cal_a1_xy[0]) / 15.0,
            (self.cal_a16_xy[1] - self.cal_a1_xy[1]) / 15.0,
        )

    @property
    def saved_row_vector(self) -> tuple[float, float]:
        return (
            (self.cal_q1_xy[0] - self.cal_a1_xy[0]) / 16.0,
            (self.cal_q1_xy[1] - self.cal_a1_xy[1]) / 16.0,
        )


@dataclass
class PatConfig:
    camera_index: int = 0
    match_threshold: float = 0.70
    max_correction_mil: float = 3.0
    correction_attempts: int = 5
    verify_max_residual_mil: float = 0.75
    probe_up_min_delta_mil: float = 5.0
    probe_up_retry_count: int = 2
    row_anchor_failure_action: str = field(
        default_factory=lambda: os.environ.get(
            "P200L_ROW_ANCHOR_FAILURE_ACTION",
            "continue_uncorrected",
        ).strip().lower()
    )
    template_capture_path: str = field(
        default_factory=lambda: os.environ.get(
            "P200L_TEMPLATE_CAPTURE_PATH",
            "C:/netProbe7/RRAM_first_live_taught_template.png",
        )
    )


@dataclass
class SweepProfile:
    label: str
    mode: int
    start_v: float
    stop_v: float
    steps: int
    compliance_a: float

    def as_dict(self) -> dict[str, float | int | str]:
        return {
            "label": self.label,
            "mode": self.mode,
            "start_v": self.start_v,
            "stop_v": self.stop_v,
            "steps": self.steps,
            "compliance_a": self.compliance_a,
        }


@dataclass
class MeasurementConfig:
    iv_sweep_mode: int = 3
    iv_start_v: float = 0.0
    iv_stop_v: float = 0.5
    iv_steps: int = 201
    iv_compliance_a: float = 100e-6
    mode_names: dict[str, str] = field(default_factory=lambda: {
        "1": "I/V Sweep",
        "2": "Forming only",
        "3": "Positive/Negative IV cycle",
        "4": "Forming + Positive/Negative IV cycle",
        "5": "Vread",
        "6": "Forming - W",
        "7": "Positive/Negative IV cycle - W",
        "8": "Forming + Positive/Negative IV cycle - W",
        "9": "DC Transient Capacitance",
        "10": "Create a new custom DC sweep",
    })
    sweep_profiles: dict[str, dict[str, float | int | str]] = field(
        default_factory=lambda: {
            "iv_sweep": SweepProfile("IV_Sweep", 3, 0.0, 0.5, 201, 100e-6).as_dict(),
            "positive_iv": SweepProfile("PositiveIVdouble", 3, 0.0, 3.0, 201, 500e-6).as_dict(),
            "negative_iv": SweepProfile("NegativeIVdouble", 3, 0.0, -1.0, 201, 5e-3).as_dict(),
            "forming": SweepProfile("Forming", 3, 0.0, 3.0, 201, 800e-6).as_dict(),
            "vread": SweepProfile("Vread", 1, 0.0, 0.25, 6, 500e-6).as_dict(),
            "forming_w": SweepProfile("Forming_W", 3, 0.0, 2.0, 201, 500e-6).as_dict(),
            "positive_iv_w": SweepProfile("PositiveIVdouble_W", 3, 0.0, 4.0, 201, 1e-3).as_dict(),
            "negative_iv_w": SweepProfile("NegativeIVdouble_W", 3, 0.0, -4.0, 201, 5e-3).as_dict(),
        }
    )


@dataclass
class OutputConfig:
    default_data_dir: str = r"C:\Users\User\Desktop\Python_Codes_eTest\automation\data"

    @property
    def data_dir(self) -> str:
        return os.environ.get("P200L_DATA_DIR", self.default_data_dir)


@dataclass
class AutomationConfig:
    hardware: HardwareConfig = field(default_factory=HardwareConfig)
    chip: ChipConfig = field(default_factory=ChipConfig)
    pat: PatConfig = field(default_factory=PatConfig)
    measurement: MeasurementConfig = field(default_factory=MeasurementConfig)
    output: OutputConfig = field(default_factory=OutputConfig)


DEFAULT_CONFIG = AutomationConfig()
