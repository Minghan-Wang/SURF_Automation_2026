"""
Sub-Site List Matrix Test Sequencer
===================================
Automated 10-step die indexing and testing flow
Compatible with netProbe 7 protocol and P200L prober station
Works with Micromanipulator P200L + Keysight B1500A
"""

import os
import time
import logging
import pandas as pd
from typing import Optional, Dict
from core.prober import P200LProber, ProberError
from config.settings import (
    DIE_INDEX_MILS,
    PROBER_SETTLE_MS,
    DISABLE_JOYSTICK_DURING_AUTO,
    AUTOZMODE
)

logger = logging.getLogger(__name__)

# Convert ms to seconds for time.sleep
SETTLE_TIME = PROBER_SETTLE_MS / 1000.0

class TestSequencer:
    def __init__(self, prober: P200LProber, b1500a=None, die_map=None, config=None, data_dir="data"):
        self.prober = prober
        self.b1500a = b1500a
        self.die_map = die_map
        self.cfg = config or {}
        self.data_dir = data_dir
        self.step_pitch = DIE_INDEX_MILS  # Use global die pitch from config
        os.makedirs(data_dir, exist_ok=True)

    def setup_prober(self) -> None:
        """Initialize prober connection, homing and auto-Z configuration"""
        logger.info("=== Prober Initialization ===")
        try:
            device_id = self.prober.identify()
            logger.info(f"Connected Prober Device: {device_id}")

            # Home axes if required
            self.prober.home_all(force=False)
            self.prober.wait_idle()

            # Apply Auto-Z mode from settings
            self.prober.set_auto_z(*AUTOZMODE)
            self.prober.set_alignment(False, 0.0)
            logger.info("Prober basic configuration applied")
        except ProberError as e:
            logger.error(f"Prober setup failed: {e}")
            raise

    def setup_b1500a(self) -> None:
        """Initialize Keysight B1500A parameter analyzer"""
        if self.b1500a:
            logger.info("=== B1500A Initialization ===")
            self.b1500a.reset()
            self.b1500a.check_errors()
            logger.info("B1500A ready for measurement")

    def generate_subsite_file(self, filename: str = "data/loop_10steps.csv") -> None:
        """Generate 10-step rightward indexing coordinate list (netProbe format)"""
        logger.info(f"Generating subsite position file: {filename}")
        content_lines = [
            "type=subsite",
            "units=mils"
        ]

        for idx in range(1, 11):
            offset_x = (idx - 1) * self.step_pitch
            offset_y = 0.0
            content_lines.append(f"{idx},{offset_x:.4f},{offset_y:.4f},True")

        with open(filename, "w", encoding="ascii") as f:
            f.write("\n".join(content_lines) + "\n")
        logger.info("Subsite position table created successfully")

    def run(self, callback=None) -> pd.DataFrame:
        """
        Main test sequence:
        Manual Align → Index Down → Teach Origin → 10 Cycles
        Cycle: Index Up → Move Right → Vision Correct → Index Down → IV Measurement
        """
        subsite_file = os.path.abspath(os.path.join(self.data_dir, "loop_10steps.csv"))
        self.generate_subsite_file(subsite_file)

        # Step 1: Retract platen & enable manual control for wafer alignment
        logger.info("Prepare for manual wafer alignment")
        self.prober.platen_up()
        self.prober.wait_idle()
        self.prober.set_joystick_enabled(True)
        self.prober.set_navlock(False)

        # Manual alignment prompt
        input(
            "\n[MANUAL ALIGNMENT]\n"
            "Adjust stage to place wafer under probe tips.\n"
            "Press ENTER to execute Index DN (lower platen)."
        )
        # Index DN: lower platen to contact probe
        self.prober.platen_down()
        self.prober.wait_idle()

        # Teach & set current position as user origin (0,0)
        input(
            "\n[TEACH & ORIGIN SETUP]\n"
            "Confirm probe is centered on target die.\n"
            "Press ENTER to set home position and start test loop."
        )
        self.prober.set_user_origin(0.0, 0.0)
        logger.info("Current position set as system user origin (0, 0)")

        # Lock manual control if configured
        if DISABLE_JOYSTICK_DURING_AUTO:
            self.prober.set_joystick_enabled(False)
            self.prober.set_navlock(True)
            logger.info("Joystick & Navigation locked for automation")

        total_cycles = 10
        test_summary = []

        # Start 10 test cycles
        for cycle in range(1, total_cycles + 1):
            logger.info(f"{'='*60}")
            logger.info(f"Running Cycle {cycle}/{total_cycles}")
            logger.info(f"{'='*60}")

            cycle_status: Dict[str, any] = {
                "cycle": cycle,
                "status": "running",
                "position_x": None,
                "position_y": None
            }
            iv_data: Optional[pd.DataFrame] = None

            try:
                # 1. Index UP: retract platen before movement
                logger.info("1. Index UP (Retract platen)")
                self.prober.platen_up()
                self.prober.wait_idle()
                time.sleep(0.2)

                # 2. Relative X move (only for cycles after first)
                if cycle > 1:
                    logger.info(f"2. Move right by {self.step_pitch} mils (Y fixed)")
                    self.prober.move_xy_rel(self.step_pitch, 0.0, settle_s=SETTLE_TIME)
                    self.prober.wait_idle()

                # Record current position
                curr_x, curr_y, _ = self.prober.get_position()
                cycle_status["position_x"] = round(curr_x, 3)
                cycle_status["position_y"] = round(curr_y, 3)

                # 3. Vision correction (:VID:CORR) for die centering -- deleted

                # 4. Index DN: lower platen to contact die
                logger.info("4. Index DN (Lower platen for probing)")
                self.prober.platen_down()
                self.prober.wait_idle()
                time.sleep(0.4)

                # 5. Perform IV sweep measurement with B1500A
                if self.b1500a and self.cfg:
                    logger.info("5. Run IV sweep measurement")
                    iv_sweep_param = self.cfg.get("iv_sweep", {})
                    drain_ch = self.cfg.get("smu_drain")
                    gate_ch = self.cfg.get("smu_gate")
                    source_ch = self.cfg.get("smu_source")

                    iv_data = self.b1500a.measure_iv(
                        drain_ch=drain_ch,
                        gate_ch=gate_ch,
                        source_ch=source_ch,
                        **iv_sweep_param
                    )
                    logger.info(f"Cycle {cycle} IV test completed, data points: {len(iv_data)}")
                    cycle_status["status"] = "completed"

            except Exception as e:
                logger.error(f"Error occurred at Cycle {cycle}: {str(e)}", exc_info=True)
                cycle_status["status"] = "failed"
                # self.emergency_stop()
                break

            # Callback for GUI update
            if callable(callback):
                callback(cycle_status, iv_data)

            test_summary.append(cycle_status)
            # Stabilization delay before next cycle
            time.sleep(2.0)

        # Final retract after all cycles
        logger.info("All 10 test cycles finished. Retract platen.")
        self.prober.platen_up()
        self.prober.wait_idle()

        # Save cycle summary
        summary_df = pd.DataFrame(test_summary)
        summary_df.to_csv(os.path.join(self.data_dir, "cycle_summary.csv"), index=False)
        logger.info("Cycle summary saved to data/cycle_summary.csv")

        return summary_df

    def save_summary(self) -> str:
        """Return path of test summary file"""
        save_path = os.path.join(self.data_dir, "test_summary.csv")
        return save_path

    def teardown(self) -> None:
        """Safe system teardown after normal completion"""
        logger.info("Executing normal teardown sequence")
        try:
            self.prober.platen_up()
            self.prober.stop()
            # Re-enable manual control
            self.prober.set_joystick_enabled(True)
            self.prober.set_navlock(False)
        except Exception as e:
            logger.warning(f"Teardown warning: {e}")
        logger.info("Test sequence terminated safely")

    def emergency_stop(self) -> None:
        """Emergency stop for runtime errors: halt all motion + retract probe"""
        logger.warning("==== EMERGENCY STOP TRIGGERED ====")
        try:
            self.prober.kill()
            time.sleep(0.5)
            self.prober.platen_up()
            self.prober.wait_idle()
            self.prober.set_joystick_enabled(True)
            self.prober.set_navlock(False)
        except Exception as e:
            logger.error(f"Emergency stop error: {e}")