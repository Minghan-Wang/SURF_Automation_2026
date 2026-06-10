# ui/dashboard.py
"""
Live Dashboard – Tkinter + Matplotlib
=======================================
Displays:
  Left panel  : live wafer map (coloured by pass/fail)
  Right panel : most recent IV curve
  Bottom bar  : progress, current die, status log
"""

import tkinter as tk
from tkinter import ttk, scrolledtext
import threading
import queue
import logging
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot   as plt
import matplotlib.patches  as mpatches
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

from core.diemap import DieMap

logger = logging.getLogger(__name__)


class Dashboard:
    """
    Tkinter dashboard for the automated wafer tester.

    Usage
    -----
    dashboard = Dashboard(die_map)
    dashboard.start()          # opens window (blocks until closed)

    # From background thread:
    dashboard.post_result(result_dict, iv_dataframe)
    """

    def __init__(self, die_map: DieMap):
        self.die_map = die_map
        self._queue: queue.Queue = queue.Queue()
        self._root:  tk.Tk      = None

    # ── Build UI ─────────────────────────────────────────────────────────

    def _build(self) -> None:
        self._root = tk.Tk()
        self._root.title("Automated Wafer Test System")
        self._root.geometry("1400x800")
        self._root.configure(bg="#1e1e2e")

        # ── Top title bar ──────────────────────────────────────────────
        title = tk.Label(
            self._root,
            text="🔬  Automated Chip Testing System  |  P200L + B1500A",
            font=("Helvetica", 16, "bold"),
            bg="#1e1e2e", fg="#cdd6f4",
            pady=8,
        )
        title.pack(side=tk.TOP, fill=tk.X)

        # ── Main content frame ─────────────────────────────────────────
        main_frame = tk.Frame(self._root, bg="#1e1e2e")
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=4)

        # ── Left: wafer map ────────────────────────────────────────────
        map_frame = tk.LabelFrame(
            main_frame, text="Wafer Map", font=("Helvetica", 11, "bold"),
            bg="#1e1e2e", fg="#89b4fa", labelanchor="n", bd=2,
        )
        map_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))

        self._fig_map, self._ax_map = plt.subplots(figsize=(5.5, 5.5))
        self._fig_map.patch.set_facecolor("#1e1e2e")
        self._ax_map.set_facecolor("#181825")
        self._canvas_map = FigureCanvasTkAgg(self._fig_map, master=map_frame)
        self._canvas_map.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # ── Right column: IV curve + stats ─────────────────────────────
        right_col = tk.Frame(main_frame, bg="#1e1e2e")
        right_col.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # IV curve
        iv_frame = tk.LabelFrame(
            right_col, text="Latest IV Curve", font=("Helvetica", 11, "bold"),
            bg="#1e1e2e", fg="#89b4fa", labelanchor="n", bd=2,
        )
        iv_frame.pack(fill=tk.BOTH, expand=True, pady=(0, 6))

        self._fig_iv, self._ax_iv = plt.subplots(figsize=(5, 3.5))
        self._fig_iv.patch.set_facecolor("#1e1e2e")
        self._ax_iv.set_facecolor("#181825")
        self._ax_iv.tick_params(colors="#cdd6f4")
        for spine in self._ax_iv.spines.values():
            spine.set_edgecolor("#45475a")
        self._canvas_iv = FigureCanvasTkAgg(self._fig_iv, master=iv_frame)
        self._canvas_iv.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Stats panel
        stats_frame = tk.LabelFrame(
            right_col, text="Statistics", font=("Helvetica", 11, "bold"),
            bg="#1e1e2e", fg="#89b4fa", labelanchor="n", bd=2,
        )
        stats_frame.pack(fill=tk.X, pady=(0, 6))

        self._lbl_progress = self._make_stat(stats_frame, "Progress", "0 / 0")
        self._lbl_pass     = self._make_stat(stats_frame, "Passed",   "0")
        self._lbl_fail     = self._make_stat(stats_frame, "Failed",   "0")
        self._lbl_yield    = self._make_stat(stats_frame, "Yield",    "—")
        self._lbl_cur_die  = self._make_stat(stats_frame, "Current Die", "—")
        self._lbl_status   = self._make_stat(stats_frame, "Status",   "Idle")

        # ── Bottom: log ────────────────────────────────────────────────
        log_frame = tk.LabelFrame(
            self._root, text="Event Log",
            font=("Helvetica", 10, "bold"),
            bg="#1e1e2e", fg="#89b4fa", labelanchor="n", bd=2,
        )
        log_frame.pack(fill=tk.X, padx=10, pady=(0, 8))

        self._log_box = scrolledtext.ScrolledText(
            log_frame, height=5,
            bg="#181825", fg="#a6e3a1",
            font=("Courier", 9), bd=0,
        )
        self._log_box.pack(fill=tk.X, padx=4, pady=4)

        # Internal counters
        self._pass_count  = 0
        self._fail_count  = 0
        self._total_count = self.die_map.testable_count()

        # Draw initial wafer map
        self._redraw_map()
        self._root.after(200, self._poll_queue)

    def _make_stat(self, parent, label: str, value: str) -> tk.Label:
        row = tk.Frame(parent, bg="#1e1e2e")
        row.pack(fill=tk.X, padx=8, pady=1)
        tk.Label(row, text=f"{label}:", width=14, anchor="w",
                 bg="#1e1e2e", fg="#6c7086",
                 font=("Helvetica", 9)).pack(side=tk.LEFT)
        lbl = tk.Label(row, text=value, anchor="w",
                       bg="#1e1e2e", fg="#cdd6f4",
                       font=("Helvetica", 9, "bold"))
        lbl.pack(side=tk.LEFT)
        return lbl

    # ── Queue polling (thread-safe UI updates) ────────────────────────

    def _poll_queue(self) -> None:
        """Called every 200 ms to drain the results queue."""
        try:
            while True:
                item = self._queue.get_nowait()
                self._process_item(item)
        except queue.Empty:
            pass
        self._root.after(200, self._poll_queue)

    def _process_item(self, item: dict) -> None:
        result = item["result"]
        iv_df  = item.get("iv_df")

        if "die_col" in result and "die_row" in result:
            col, row = result["die_col"], result["die_row"]
        else:
            return
        status   = result["status"]

        # Update counters
        if status == "pass":
            self._pass_count += 1
        elif status in ("fail", "error"):
            self._fail_count += 1

        tested = self._pass_count + self._fail_count
        yield_pct = (self._pass_count / tested * 100) if tested > 0 else 0

        # Update labels
        self._lbl_progress.config(text=f"{tested} / {self._total_count}")
        self._lbl_pass.config(text=str(self._pass_count))
        self._lbl_fail.config(text=str(self._fail_count))
        self._lbl_yield.config(
            text=f"{yield_pct:.1f}%",
            fg="#a6e3a1" if yield_pct >= 80 else "#f38ba8",
        )
        self._lbl_cur_die.config(text=f"({col}, {row})")
        self._lbl_status.config(
            text=status.upper(),
            fg={"pass": "#a6e3a1", "fail": "#f38ba8",
                "error": "#fab387"}.get(status, "#cdd6f4"),
        )

        # Log entry
        self._log(
            f"Die ({col:3d},{row:3d}) | {status.upper():6s} | "
            f"x={result['x_mils']:.1f} y={result['y_mils']:.1f} | "
            f"I={result.get('i_at_1V','?')} A"
        )

        # Refresh wafer map
        self._redraw_map()

        # Plot IV curve
        if iv_df is not None:
            self._plot_iv(iv_df, col, row, status)

    # ── Wafer map rendering ───────────────────────────────────────────

    def _redraw_map(self) -> None:
        self._ax_map.cla()
        self.die_map.plot(ax=self._ax_map, show=False)
        self._ax_map.set_facecolor("#181825")
        self._ax_map.tick_params(colors="#cdd6f4")
        for sp in self._ax_map.spines.values():
            sp.set_edgecolor("#45475a")
        self._ax_map.title.set_color("#cdd6f4")
        self._ax_map.xaxis.label.set_color("#6c7086")
        self._ax_map.yaxis.label.set_color("#6c7086")
        self._canvas_map.draw_idle()

    # ── IV curve rendering ────────────────────────────────────────────

    def _plot_iv(self, df: pd.DataFrame, col: int, row: int,
                 status: str) -> None:
        self._ax_iv.cla()
        color = "#a6e3a1" if status == "pass" else "#f38ba8"
        self._ax_iv.plot(
            df["voltage_V"], df["current_A"] * 1e6,   # display in µA
            color=color, linewidth=1.8, marker="o", markersize=2,
        )
        self._ax_iv.set_xlabel("Voltage (V)",   color="#6c7086", fontsize=9)
        self._ax_iv.set_ylabel("Current (µA)",  color="#6c7086", fontsize=9)
        self._ax_iv.set_title(
            f"IV Curve – Die ({col},{row})  [{status.upper()}]",
            color="#cdd6f4", fontsize=10,
        )
        self._ax_iv.tick_params(colors="#cdd6f4", labelsize=8)
        for sp in self._ax_iv.spines.values():
            sp.set_edgecolor("#45475a")
        self._ax_iv.grid(True, color="#313244", linestyle="--", linewidth=0.5)
        self._fig_iv.tight_layout()
        self._canvas_iv.draw_idle()

    # ── Logging ──────────────────────────────────────────────────────

    def _log(self, msg: str) -> None:
        self._log_box.insert(tk.END, msg + "\n")
        self._log_box.see(tk.END)

    # ── Public API ───────────────────────────────────────────────────

    def post_result(self, result: dict,
                    iv_df: pd.DataFrame = None) -> None:
        """Thread-safe: post a result dict from the sequencer thread."""
        self._queue.put({"result": result, "iv_df": iv_df})

    def start(self) -> None:
        """Build and start the Tkinter main loop (blocks)."""
        self._build()
        self._root.mainloop()

    def start_nonblocking(self) -> threading.Thread:
        """Start dashboard in a background thread, returns the thread."""
        t = threading.Thread(target=self.start, daemon=True)
        t.start()
        return t
