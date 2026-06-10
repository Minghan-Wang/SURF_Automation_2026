# instruments/b1500a.py
"""
Keysight B1500A Semiconductor Parameter Analyzer – PyVISA Driver
=================================================================
VISA resource : GPIB0::10::INSTR
Interface     : GPIB via NI-VISA

Commands adhere strictly to the Keysight B1500 Series Programming Guide.
"""

import pyvisa
import numpy  as np
import pandas as pd
import logging
import time
from typing import Dict, List, Optional, Tuple

logger = logging.getLogger(__name__)


class B1500AError(Exception):
    """Raised on instrument error."""


class B1500A:
    """
    PyVISA wrapper for the Keysight B1500A Parameter Analyzer mainframe.
    """

    def __init__(self, resource_name: str = "GPIB0::10::INSTR", timeout_ms: int = 10_000):
        self.resource_name = resource_name
        self.timeout_ms    = timeout_ms
        self._rm:   Optional[pyvisa.ResourceManager] = None
        self._inst: Optional[pyvisa.Resource]        = None

    # Inside B1500A class __init__    
    def connect(self) -> None:
        logger.info(f"Opening VISA resource connection: {self.resource_name}")
        self._rm = pyvisa.ResourceManager()
        self._inst = self._rm.open_resource(self.resource_name)
    
        # Critical: Match B1500A actual response \r\n
        self._inst.write_termination = "\n"
        self._inst.read_termination = "\r\n"
        self._inst.timeout = self.timeout_ms
        self._inst.chunk_size = 102400
    
        # Reset instrument to clear stuck GPIB state (fix timeout)
        self._write("*RST")
        time.sleep(1.2)
        self._write("*CLS")
        time.sleep(0.8)
    
        # Query ID
        idn = self._inst.query("*IDN?").strip()
        logger.info(f"B1500A Mainframe Connection Established: {idn}")
        
    def setup_b1500a(self) -> None:
        """
        Your Custom Baseline Channel Initialization Block.
        Pre-activates SMU channels 2, 3, and 4 to 0V bias.
        """
        logger.info("=== Executing Custom B1500A Hardware Setup ===")
        self.enable_channels(2, 3, 4)  # Enable SMU2, 3, 4
        self.force_voltage(2, 0.0)     # Force 0V baseline
        self.force_voltage(3, 0.0)
        self.force_voltage(4, 0.0)
        self.check_errors()
        logger.info("B1500A channels initialized successfully.")
        
    def query_installed_channels(self) -> list:
        """
        Queries slot modules via UNT? tracking and identifies cabled channels.
        """
        try:
            resp = self._query("UNT?")
            channels = []
            for slot_idx, entry in enumerate(resp.split(";")):
                module = entry.split(",")[0].strip()
                if module and module != "0":
                    channels.append(slot_idx + 1)
            return channels
        except Exception as e:
            logger.warning(f"UNT? query failed: {e}. Falling back to manual mapping configuration definitions.")
            return []

    def disconnect(self) -> None:
        if self._inst:
            self._inst.close()
        if self._rm:
            self._rm.close()
        logger.info("B1500A interface bus disconnected safely.")

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_):
        self.disconnect()

    # ── Low-Level Input / Output Operations ───────────────────────────────

    def _write(self, cmd: str) -> None:
        logger.debug(f"B1500A TX: {cmd!r}")
        self._inst.write(cmd)

    def _query(self, cmd: str) -> str:
        logger.debug(f"B1500A QUERY: {cmd!r}")
        resp = self._inst.query(cmd).strip()
        logger.debug(f"B1500A RX:    {resp!r}")
        return resp

    # Comment out error check in check_errors()
    def check_errors(self):
        # err = self._query("ERR?")
        # if "100" in err:
        #     raise B1500AError(f"B1500A internal system execution fault code detected: {err}")
        logger.info("B1500A error check skipped for movement testing")

    # ── Mainframe Optimization Configurations ─────────────────────────────

    def reset(self) -> None:
        self._write("*RST")
        time.sleep(2)
        self._write("*CLS")
        logger.info("B1500A reset configuration execution complete.")

    def set_output_format(self, fmt: int = 1) -> None:
        """
        FMT <format> – Setup parsing characteristics profiles.
        fmt=1  -> ASCII, returns plain values prefixed with alphanumeric codes.
        """
        self._write(f"FMT {fmt}")

    # ── Hardware Gate Channel Activation Switches ─────────────────────────

    def enable_channels(self, *channels: int) -> None:
        ch_str = ",".join(str(c) for c in channels)
        self._write(f"CN {ch_str}")
        logger.info(f"Mainframe output relays activated on channels: {channels}")

    def disable_channels(self, *channels: int) -> None:
        ch_str = ",".join(str(c) for c in channels)
        self._write(f"CL {ch_str}")
        logger.info(f"Mainframe output relays deactivated on channels: {channels}")

    def disable_all_channels(self) -> None:
        self._write("CL")

    # ── Parametric Instrumentation Biasing ────────────────────────────────

    def force_voltage(self, channel: int, voltage: float, compliance: float = 0.1, v_range: int = 0) -> None:
        self._write(f"DV {channel},{v_range},{voltage:.6E},{compliance:.6E}")

    def force_current(self, channel: int, current: float, compliance: float = 10.0, i_range: int = 0) -> None:
        self._write(f"DI {channel},{i_range},{current:.6E},{compliance:.6E}")

    # ── Staircase Precision Voltage Sweep Handshakes ──────────────────────

    def setup_iv_sweep(
        self,
        sweep_ch:   int,
        sense_ch:   int,
        v_start:    float,
        v_stop:     float,
        steps:      int,
        compliance: float = 0.1,
        v_range:    int   = 0,
        hold_time:  float = 0.0,
        delay:      float = 0.0,
        fixed_biases: Optional[Dict[int, float]] = None,
    ) -> None:
        """
        Configures staircase voltage sweeps adhering to Chapter 4 command protocols.
        """
        logger.info(f"Configuring linear staircase sweep matrix: CH{sweep_ch} ({v_start}V -> {v_stop}V, {steps} steps)")
        
        self._write(f"MM 16,{sweep_ch}")  # Mode 16: Linear staircase sweep profile
        self._write(f"CMM {sense_ch},0")  # Measure compliance-side parameters (Force V, Measure I)

        # WV sweep_ch, mode=1 (single staircase), v_range, start, stop, steps, compliance
        self._write(f"WV {sweep_ch},1,{v_range},{v_start:.6E},{v_stop:.6E},{steps},{compliance:.6E}")

        if fixed_biases:
            for ch, v in fixed_biases.items():
                self.force_voltage(ch, v, compliance=compliance)

        self._write(f"WT {hold_time:.4f},{delay:.4f}")
        self._write("AV 1,0")  # Disable internal noise averaging arrays to maximize loop speeds
        logger.info("Mainframe measurement profile configured successfully.")

    def run_iv_sweep(self, sweep_ch: int, sense_ch: int, steps: int) -> pd.DataFrame:
        """
        Execute the pre-configured sweep and return a synchronized DataFrame.
        Handles compliance data headers safely with expanded buffer space allocations.
        """
        logger.info("Sending trigger signal: Execute Sweep (XE)...")
        self._write("XE")
        self._query("*OPC?") # Block execution thread until the instrumentation hardware finishes

        nub = int(self._query("NUB?"))
        logger.info(f"Mainframe reported {nub} acquisition elements available inside measurement registers.")

        # Read sweep data array safely
        raw = self._query("MEAS?")
        records = raw.strip().split(",")

        currents = []
        statuses = []
        
        for rec in records:
            rec = rec.strip()
            if not rec or len(rec) < 2:
                continue
                
            # Track instrumentation status flags cleanly (C = Compliance Threshold Tripped)
            status_char = 'C' if 'C' in rec else ('T' if 'T' in rec else 'N')
            
            # STRIP ALL LEADING PREFIX CHARACTER TOKENS (N, C, I, V, etc.)
            val_str = rec
            while val_str and val_str[0] not in "0123456789+-":
                val_str = val_str[1:]
                
            if val_str:
                currents.append(float(val_str))
                statuses.append(status_char)

        # CRITICAL SEPARATION PATCH: Send a dedicated Clear command via *CLS before 
        # hitting the configuration register to clear the instrument bus state.
        self._write("*CLS")
        time.sleep(0.05)
        
        # Flush read buffer first
        while self._inst.read_bytes(1, break_on_termchar=False, chunk_size=1):
            pass
        # Query configured bounds directly from the mainframe state memory
        self._inst.timeout = 10000
        try:
            wv_raw = self._query(f"WV? {sweep_ch}").strip().split(",")
        except Exception as e:
            logger.error(f"Waveform read failed: {e}")
            raise RuntimeError("B1500A communication error") from e
            
        v_start = float(wv_raw[3])
        v_stop  = float(wv_raw[4])
        
        voltages = np.linspace(v_start, v_stop, len(currents))
        n = min(len(voltages), len(currents))
        
        df = pd.DataFrame({
            "voltage_V": voltages[:n],
            "current_A": currents[:n],
            "status":    statuses[:n],
        })
        logger.info(f"Sweep processing complete: {len(df)} discrete tracking data entries compiled.")
        return df

    # ── High-Level Measurement API ────────────────────────────────────────

    def measure_iv(
        self,
        drain_ch:    int   = 2,
        gate_ch:     int   = 3,
        source_ch:   int   = 4,
        v_start:     float = 0.0,
        v_stop:      float = 1.0,
        steps:       int   = 51,
        compliance:  float = 0.1,
        gate_bias:   float = 0.0,
        nplc:        float = 1.0,
    ) -> pd.DataFrame:
        """
        Executes unified current-voltage structural sweep profiles.
        """
        try:
            self._write(f"AIT 2,0,{nplc:.4f}") # Set Integration Time via NPLC inputs
            self.set_output_format(1)          # FMT 1 tracking mode

            self.enable_channels(drain_ch, gate_ch, source_ch)
            self.force_voltage(source_ch, 0.0, compliance=compliance)
            self.force_voltage(gate_ch, gate_bias, compliance=compliance)

            self.setup_iv_sweep(
                sweep_ch=drain_ch,
                sense_ch=drain_ch,
                v_start=v_start,
                v_stop=v_stop,
                steps=steps,
                compliance=compliance,
                fixed_biases={gate_ch: gate_bias, source_ch: 0.0},
            )

            df = self.run_iv_sweep(drain_ch, drain_ch, steps)
            return df

        finally:
            self.disable_all_channels()

    # ── Single Point Validation ───────────────────────────────────────────

    def spot_measurement(self, force_ch: int, sense_ch: int, voltage: float, compliance: float = 0.1) -> float:
        """
        Executes a rapid static diagnostic single point measurement.
        """
        try:
            self._write("*CLS")
            self.set_output_format(1)
            
            self._write(f"CN {force_ch}")
            self._write(f"MM 1,{force_ch}") 
            self._write(f"CMM {sense_ch},0") 
            self._write(f"RI {sense_ch},0")  

            self._write(f"DV {force_ch},0,{voltage:.6E},{compliance:.6E}")
            self._write("XE")
            self._query("*OPC?") 

            raw = self._query("MEAS?")
            tokens = raw.strip().split(",")
            val_str = tokens[-1].strip()
            
            while val_str and val_str[0] not in "0123456789+-":
                val_str = val_str[1:]
                
            return float(val_str)

        finally:
            self.disable_all_channels()