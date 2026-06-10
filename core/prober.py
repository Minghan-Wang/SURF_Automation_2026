# core/prober.py
"""
P200L Prober TCP/IP Driver
===========================
Implements the command set described in P200L User Manual §11.5.
All positions are in MILS (1/1000 inch) as required by the P200L protocol.

Key manual references:
  §11.2  – TCP/IP config: IP=169.254.22.73, Port=4444, CR-terminated
  §11.3  – Response codes: #080 busy, #192 data, #064 done, #066 error
  §11.5  – Full command reference
  §7.1   – Startup: wait ~90 s for joystick LED blink ×3
  §7.3   – Shutdown: press NAVLOCK+HI/LO, wait 30 s, then front switch OFF
  §4.6   – EMO: re-home required after EMO activation
"""
# core/prober.py
"""
P200L Prober TCP/IP Driver
===========================
Implements the command set from P200L User Manual §11.5.
All positions are in MILS (1 mil = 1/1000 inch).

Protocol (§11.2):
  IP   : 10.186.130.63  (netProbe 7 server address)
  Port : 4444
  Commands terminated with CR (\\r)
  Response sequence per transaction:
    #080  → busy (command accepted)
    #192  → data available  (followed by one data line)
    #064  → complete
    #066  → error
    #079  → aborted
"""

import socket
import time
import logging
from typing import Optional, Tuple

logger = logging.getLogger(__name__)


class ProberError(Exception):
    """Raised when the P200L returns an error or unexpected response."""


class P200LProber:
    """TCP/IP client for the Micromanipulator P200L probe station."""

    RSP_BUSY    = "#080"
    RSP_DATA    = "#192"
    RSP_OK      = "#064"
    RSP_ERROR   = "#066"
    RSP_ABORTED = "#079"

    def __init__(self, ip: str = "169.254.22.73", port: int = 4444,
#    def __init__(self, ip: str = "10.186.130.63", port: int = 4444,
                 timeout: float = 60.0):
        self.ip      = ip
        self.port    = port
        self.timeout = timeout
        self._sock: Optional[socket.socket] = None

    # ── Connection ────────────────────────────────────────────────────────

    def connect(self) -> None:
        logger.info(f"Connecting to P200L at {self.ip}:{self.port}")
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.settimeout(self.timeout)
        self._sock.connect((self.ip, self.port))
        logger.info("P200L connected.")

    def disconnect(self) -> None:
        if self._sock:
            self._sock.close()
            self._sock = None
        logger.info("P200L disconnected.")

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_):
        self.disconnect()

    # ── Low-level I/O ─────────────────────────────────────────────────────

    def _send(self, cmd: str) -> None:
        raw = (cmd.strip() + "\r").encode("ascii")
        logger.debug(f"TX: {cmd!r}")
        self._sock.sendall(raw)

    def _recv_line(self) -> str:
        buf = b""
        while True:
            ch = self._sock.recv(1)
            if ch in (b"\r", b"\n"):
                break
            buf += ch
        line = buf.decode("ascii").strip()
        logger.debug(f"RX: {line!r}")
        return line

    def _transaction(self, cmd: str) -> Optional[str]:
        """
        Send command and collect the full response sequence.
        Returns the data line (after #192) if present, else None.
        Raises ProberError on #066 or #079.
        """
        self._send(cmd)
        data_line = None
        while True:
            line = self._recv_line()
            if line == self.RSP_BUSY:
                continue
            elif line == self.RSP_DATA:
                data_line = self._recv_line()
            elif line == self.RSP_OK:
                break
            elif line == self.RSP_ERROR:
                raise ProberError(f"P200L error on command: {cmd!r}")
            elif line == self.RSP_ABORTED:
                raise ProberError(f"P200L aborted command: {cmd!r}")
        return data_line

    # ── Response parsers ──────────────────────────────────────────────────

    @staticmethod
    def _parse_xyz(resp: str) -> Tuple[float, float, float]:
        """
        Extract first three floats from a response string.
        netProbe 7 v1.3.x may return extra fields; we ignore them.
        e.g. "100.0000 200.0000 35.1000 0 0" -> (100.0, 200.0, 35.1)
        """
        floats = []
        for token in resp.split():
            try:
                floats.append(float(token))
            except ValueError:
                pass
            if len(floats) == 3:
                break
        if len(floats) < 3:
            raise ProberError(
                f"Expected at least 3 numbers in response, got: {resp!r}"
            )
        return floats[0], floats[1], floats[2]

    @staticmethod
    def _parse_float(resp: str) -> float:
        """Extract first float from a response string."""
        for token in resp.split():
            try:
                return float(token)
            except ValueError:
                pass
        raise ProberError(f"No float found in response: {resp!r}")

    # ── Identification ────────────────────────────────────────────────────

    def identify(self) -> str:
        """*IDN? – Return instrument ID string."""
        return self._transaction("*IDN?")

    # ── Status / Error ────────────────────────────────────────────────────

    def get_status(self) -> str:
        """STA? – Get current motion status."""
        return self._transaction("STA?")

    def get_error(self) -> str:
        """ERR? – Get most recent error string."""
        return self._transaction("ERR?")

    # ── Homing ────────────────────────────────────────────────────────────

    def is_homed(self) -> Tuple[bool, bool, bool]:
        """Return (x_homed, y_homed, z_homed)."""
        resp  = self._transaction(":PRB:HO:ALL?")
        parts = resp.lower().split()
        return (parts[0] == "true", parts[1] == "true", parts[2] == "true")

    def home_all(self, force: bool = False) -> None:
        """
        Home XYZ axes. Skips if already homed (unless force=True).
        Uses a 60 s socket timeout internally since homing takes ~20 s.
        """
        if not force:
            try:
                if all(self.is_homed()):
                    logger.info("Already homed – skipping.")
                    return
            except Exception:
                pass

        logger.info("Homing all axes (may take ~20 s) …")
        old = self._sock.gettimeout()
        self._sock.settimeout(60.0)
        try:
            self._transaction(":PRB:HO:ALL")
        finally:
            self._sock.settimeout(old)
        logger.info("Homing complete.")

    # ── Position queries ──────────────────────────────────────────────────

    def get_position(self) -> Tuple[float, float, float]:
        """:PRB:POS:XYZ? – XYZ position referenced to user (0,0)."""
        self.wait_idle()
        return self._parse_xyz(self._transaction(":PRB:POS:XYZ?"))

    def get_raw_position(self) -> Tuple[float, float, float]:
        """:PRB:POS:XYZR? – Uncompensated raw XYZ position."""
        return self._parse_xyz(self._transaction(":PRB:POS:XYZR?"))

    # ── XY Movement ───────────────────────────────────────────────────────

    def move_xy_abs(self, x_mils: float, y_mils: float,
                    settle_s: float = 0.5) -> Tuple[float, float, float]:
        """:PRB:MOV:XYA – Move to absolute XY (user origin). Returns (x,y,z)."""
        logger.info(f"Move XY → ({x_mils:.3f}, {y_mils:.3f}) mils")
        resp = self._transaction(f":PRB:MOV:XYA {x_mils:.4f} {y_mils:.4f}")
        time.sleep(settle_s)
        pos = self._parse_xyz(resp)
        logger.info(f"Arrived at {pos}")
        return pos
    def move_xy_rel(self, dx_mils: float, dy_mils: float, settle_s: float = 0.4) -> tuple:
        """
        :PRB:MOV:XYR <dx> <dy> - Moves the stage relative to its CURRENT position.
        Units are in mils. This executes precise index increments.
        """
        time.sleep(0.05)  # Communication buffer delay
        resp = self._transaction(f":PRB:MOV:XYR {dx_mils:.4f} {dy_mils:.4f}")
        if settle_s > 0:
            time.sleep(settle_s)
        return self._parse_xyz(resp)

    def move_xy_relative(self, dx: float, dy: float,
                         settle_s: float = 0.5) -> Tuple[float, float, float]:
        """:PRB:MOV:XYRE – Move XY by a relative distance."""
        logger.info(f"Move XY Δ({dx:.3f}, {dy:.3f}) mils")
        resp = self._transaction(f":PRB:MOV:XYRE {dx:.4f} {dy:.4f}")
        time.sleep(settle_s)
        return self._parse_xyz(resp)

    # ── Z / Platen ────────────────────────────────────────────────────────

    def set_z_setpoints(self, up: float, down: float,
                        standby: float = 50.0, overdrive: float = 1.0) -> None:
        """:PRB:UDO – Configure platen up/down/standby/overdrive (mils)."""
        self._transaction(
            f":PRB:UDO {up:.4f} {down:.4f} {standby:.4f} {overdrive:.4f}"
        )
        logger.info(f"Z setpoints: up={up} down={down}")

    def set_auto_z(self, autoraise: bool, autolower: bool,
                   standby: bool, overdrive: bool) -> None:
        """:PRB:DNM – Set auto-Z flags."""
        flags = " ".join(
            str(f).lower() for f in (autoraise, autolower, standby, overdrive)
        )
        self._transaction(f":PRB:DNM {flags}")
        logger.info(f"Auto-Z: {flags}")

    # core/prober.py
    # Replace the platen_up and platen_down methods with these native macro actions:
    def platen_down(self) -> str:
        """Executes the standard netProbe 'Index DN' pneumatic contact toggle."""
        return self._transaction(":PRB:DN")

    def platen_up(self) -> str:
        """Executes the standard netProbe 'Index UP' pneumatic separation toggle."""
        return self._transaction(":PRB:UP")

    def move_z_abs(self, z_mils: float) -> float:
        """:PRB:MOV:ZA – Move Z to absolute position."""
        return self._parse_float(
            self._transaction(f":PRB:MOV:ZA {z_mils:.4f}")
        )

    # ── User origin ───────────────────────────────────────────────────────

    def set_user_origin(self, x: float = 0.0, y: float = 0.0) -> None:
        """:PRB:REFXY – Define current position as (x, y) in user coords."""
        self._transaction(f":PRB:REFXY {x:.4f} {y:.4f}")
        logger.info(f"User origin set to ({x}, {y}).")

    # ── Joystick / NavLock ────────────────────────────────────────────────

    def set_joystick_enabled(self, enabled: bool) -> None:
        """:JOY:DISABLE – Enable (True) or disable (False) the joystick."""
        flag = "false" if enabled else "true"
        self._transaction(f":JOY:DISABLE {flag}")
        logger.info(f"Joystick {'enabled' if enabled else 'disabled'}.")

    def set_navlock(self, locked: bool) -> None:
        """:JOY:NAVLOCK – Lock (True) or unlock (False) navigation."""
        self._transaction(f":JOY:NAVLOCK {str(locked).lower()}")
        logger.info(f"NavLock {'ON' if locked else 'OFF'}.")

    # ── Alignment ─────────────────────────────────────────────────────────

    def set_alignment(self, enable: bool, angle_rad: float) -> None:
        """:PRB:AL – Set die-grid alignment angle (radians)."""
        self._transaction(
            f":PRB:AL {str(enable).lower()} {angle_rad:.8f}"
        )
        logger.info(f"Alignment: {enable}, {angle_rad:.6f} rad")

    # ── Stop / Kill ───────────────────────────────────────────────────────

    def stop(self) -> None:
        """:PRB:STO – Stop any active move."""
        self._transaction(":PRB:STO")

    def kill(self) -> None:
        """:PRB:KI – Immediately abort current command."""
        self._transaction(":PRB:KI")

    # ── Unload ────────────────────────────────────────────────────────────

    def move_to_unload(self) -> Tuple[float, float, float]:
        """:PRB:UN – Move all axes to unload position."""
        return self._parse_xyz(self._transaction(":PRB:UN"))

    # ── Convenience ───────────────────────────────────────────────────────

    def safe_move(self, x_mils: float, y_mils: float,
                  settle_s: float = 0.5) -> Tuple[float, float, float]:
        """Raise platen, move XY, return position."""
        self.platen_up()
        return self.move_xy_abs(x_mils, y_mils, settle_s=settle_s)

    def wait_idle(self, poll_s: float = 0.2, timeout_s: float = 30.0) -> None:
        """Poll STA? until 0:Idle."""
        t0 = time.time()
        while True:
            if self.get_status().startswith("0"):
                return
            if time.time() - t0 > timeout_s:
                raise TimeoutError("Prober did not become idle in time.")
            time.sleep(poll_s)