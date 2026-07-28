#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Output helpers for logs, timing tables, and measurement plots."""

from __future__ import annotations

from dataclasses import dataclass
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


class TeeStream:
    """Write console output to both Spyder and a persistent run log."""

    def __init__(self, console_stream, log_stream):
        self.console_stream = console_stream
        self.log_stream = log_stream

    def write(self, text):
        self.console_stream.write(text)
        self.log_stream.write(text)
        self.log_stream.flush()
        return len(text)

    def flush(self):
        self.console_stream.flush()
        self.log_stream.flush()

    def isatty(self):
        return getattr(self.console_stream, "isatty", lambda: False)()

    @property
    def encoding(self):
        return getattr(self.console_stream, "encoding", "utf-8")


def format_elapsed(seconds: float) -> str:
    total_seconds = int(round(seconds))
    hours, remainder = divmod(total_seconds, 3600)
    minutes, secs = divmod(remainder, 60)
    if hours:
        return f"{hours:d}h {minutes:02d}m {secs:02d}s"
    return f"{minutes:d}m {secs:02d}s"


def choose_current_plot_scale(currents_a: pd.Series | np.ndarray) -> tuple[float, str]:
    current_values = np.asarray(currents_a, dtype=float)
    finite_values = current_values[np.isfinite(current_values)]
    if finite_values.size == 0:
        return 1.0, "A"

    max_abs_current = float(np.max(np.abs(finite_values)))
    if max_abs_current >= 1e-3:
        return 1e3, "mA"
    if max_abs_current >= 1e-6:
        return 1e6, "uA"
    if max_abs_current >= 1e-9:
        return 1e9, "nA"
    return 1.0, "A"


def format_measurement_plot(
    ax,
    *,
    title: str,
    xlabel: str,
    ylabel: str,
    show_zero_axes: bool = False,
) -> None:
    ax.set_title(title, fontsize=11, fontweight="bold", pad=10)
    ax.set_xlabel(xlabel, fontsize=10)
    ax.set_ylabel(ylabel, fontsize=10)
    ax.grid(True, which="major", linestyle="--", linewidth=0.6, alpha=0.65)
    ax.grid(True, which="minor", linestyle=":", linewidth=0.4, alpha=0.35)
    ax.minorticks_on()
    ax.tick_params(axis="both", labelsize=9)
    if show_zero_axes:
        ax.axhline(0, color="0.25", linewidth=0.7, alpha=0.7)
        ax.axvline(0, color="0.25", linewidth=0.7, alpha=0.7)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)


@dataclass
class OutputFiles:
    data_dir: str
    session_id: str

    def ensure_data_dir(self) -> None:
        os.makedirs(self.data_dir, exist_ok=True)

    @property
    def run_log_path(self) -> str:
        return os.path.join(self.data_dir, f"run_log_{self.session_id}.txt")

    @property
    def timing_path(self) -> str:
        return os.path.join(self.data_dir, f"run_timing_{self.session_id}.csv")

    @property
    def template_path(self) -> str:
        return os.path.join(self.data_dir, "RRAM_correct_template.png").replace("\\", "/")

    def sweep_csv_path(self, file_prefix: str) -> str:
        return os.path.join(self.data_dir, f"sweep_{file_prefix}.csv")

    def transient_csv_path(self, file_prefix: str) -> str:
        return os.path.join(self.data_dir, f"transient_{file_prefix}.csv")

    def plot_path(self, file_prefix: str) -> str:
        return os.path.join(self.data_dir, f"plot_{file_prefix}.png")

    def save_timing_records(self, records: list[dict]) -> None:
        pd.DataFrame(records).to_csv(self.timing_path, index=False)

    def save_iv_plot(
        self,
        df: pd.DataFrame,
        *,
        file_prefix: str,
        sweep_label: str,
        sweep_name: str,
        smu_channel: int,
        return_terminal: str = "GNDU",
    ) -> None:
        current_scale, current_unit = choose_current_plot_scale(df["Current_A"])
        fig, ax = plt.subplots(figsize=(7.2, 4.6))
        ax.plot(
            df["Voltage_V"],
            df["Current_A"] * current_scale,
            marker="o",
            markersize=3.2,
            linewidth=1.4,
            color="#b42318",
        )
        format_measurement_plot(
            ax,
            title=(
                f"{sweep_label} I-V | {sweep_name} sweep | "
                f"SMU{smu_channel}-{return_terminal}\n"
                f"{file_prefix}"
            ),
            xlabel=f"Voltage on SMU{smu_channel} (V)",
            ylabel=f"Current ({current_unit})",
            show_zero_axes=True,
        )
        fig.tight_layout()
        fig.savefig(self.plot_path(file_prefix), dpi=160, bbox_inches="tight")
        plt.close(fig)

    def save_transient_plot(
        self,
        df: pd.DataFrame,
        *,
        file_prefix: str,
        capacitance_f: float,
        smu_channel: int,
        return_terminal: str = "GNDU",
    ) -> None:
        current_scale, current_unit = choose_current_plot_scale(df["Current_A"])
        fig, ax = plt.subplots(figsize=(7.2, 4.6))
        ax.plot(
            df["Time_S"],
            df["Current_A"] * current_scale,
            marker="o",
            markersize=3.2,
            linewidth=1.4,
            color="#1d4ed8",
        )
        format_measurement_plot(
            ax,
            title=(
                f"Transient Capacitance | MM10 | SMU{smu_channel}-{return_terminal}\n"
                f"{file_prefix} | C = {capacitance_f * 1e12:.2f} pF"
            ),
            xlabel="Time (s)",
            ylabel=f"Charging current ({current_unit})",
        )
        fig.tight_layout()
        fig.savefig(self.plot_path(file_prefix), dpi=160, bbox_inches="tight")
        plt.close(fig)
