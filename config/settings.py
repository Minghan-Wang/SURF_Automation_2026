# config/settings.py
"""
System-wide configuration for the Automated Wafer Testing System.
Edit this file to match your hardware setup.
"""

# ─────────────────────────────────────────────
#  P200L Prober  (TCP/IP – §11.2 of P200L manual)
# ─────────────────────────────────────────────
# PROBER_IP   = "10.186.130.63"
PROBER_IP   = "169.254.22.73"   # Actual IP of your netProbe P200L server
PROBER_PORT = 4444               # Actual port of your netProbe P200L server
PROBER_TIMEOUT   = 60.0          # seconds – long enough for homing (~10-20 s)
PROBER_SETTLE_MS = 500           # ms to wait after each XY move

# Response codes (P200L manual §11.3)
RSP_BUSY      = "#080"   # Command accepted and active
RSP_DATA_AVAIL= "#192"   # Data is available to read
RSP_OK        = "#064"   # Command successfully completed
RSP_ERROR     = "#066"   # Command error
RSP_ABORTED   = "#079"   # Command aborted

# Platen Z positions (mils). Tune these on first run.
# §11.5.55 :PRB:UDO  <up> <down> <standby> <overdrive>
PLATEN_Z_UP       = 100   # mils – safe travel height
PLATEN_Z_DOWN     = 150   # mils – probe contact height  ← tune!
PLATEN_Z_STANDBY  = 50    # mils above down when standby mode on
PLATEN_Z_OVERDRIVE= 1     # mils past down for overdrive

# Auto-Z mode flags (§11.5.61 :PRB:DNM)
# autoraise=True  → platen raises before every XY move (SAFE default)
# autolower=False → we manually lower after positioning
AUTOZMODE = (True, False, False, False)

# Joystick / navigation lock (disable joystick during automation)
DISABLE_JOYSTICK_DURING_AUTO = True

# ─────────────────────────────────────────────
#  Keysight B1500A  (GPIB via PyVISA)
# ─────────────────────────────────────────────
B1500A_VISA_RESOURCE = "GPIB0::10::INSTR"
B1500A_TIMEOUT_MS    = 30_000   # ms – long because sweeps take time

# SMU channel assignments – change to match your cabling
# B1500A channels: 1–10 (SMU101–SMU110 or MFCMU, etc.)
SMU_DRAIN  = 3  # Channel 3 SMU
SMU_GATE   = 2  # Channel 2 SMU
SMU_SOURCE = 4  # Channel 4 SMU (or use ground/substrate)

# Default IV Sweep parameters
IV_SWEEP = {
    "v_start"  : 0.0,
    "v_stop"   : 1.0,
    "steps"    : 51,
    "compliance": 0.1,
    "nplc"     : 1.0,
}

# ─────────────────────────────────────────────
#  Wafer / Die Map
# ─────────────────────────────────────────────
# Corners given in P200L mils (measured on your test wafer)
WAFER_CORNERS = {
    "bottom_left" : (736.587,  1566.624),
    "bottom_right": (1628.892, 1593.652),
    "top_right"   : (1720.438, 1924.302),
    "top_left"    : (734.495,  2227.122),
}

# Die pitch / index size (0.5 inch = 500 mils)
DIE_INDEX_MILS = 10.0   # mils per die step

# Wafer diameter for circular exclusion mask
WAFER_DIAMETER_INCH = 4.0
WAFER_DIAMETER_MILS = WAFER_DIAMETER_INCH * 1000.0

# Edge exclusion margin (mils) – skip dies this close to wafer edge
EDGE_EXCLUSION_MILS = 200.0

# ─────────────────────────────────────────────
#  Data / Logging
# ─────────────────────────────────────────────
DATA_DIR = "data"
LOG_DIR  = "logs"