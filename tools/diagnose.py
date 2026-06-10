#!/usr/bin/env python3
# tools/diagnose.py
"""
Connection & Sanity Diagnostic Tool
=====================================
Run this FIRST to verify:
  1. P200L TCP/IP connection (ping + IDN)
  2. B1500A GPIB connection (IDN)
  3. P200L homing and basic XY move
  4. B1500A spot measurement at 0 V

Usage:
    cd wafer_tester
    python tools/diagnose.py
output:
    UNT? query output: UNT? raw: 'B1530A,0;B1511B/E5288A,1;B1511B/E5288A,1;B1511B,1;B1511B,1;B1520A,0;B1514A,0;B1514A,0;0,0;0,0'
    Slot 1 is a B1530A, which is a WGFMU (Waveform Generator/Fast Measurement Unit), not a standard DC-SMU!
    The Fix: Change your configuration assignments in config/settings.py to point to the actual DC-SMU cards. 
        Looking at your UNT? layout, Slot 2 and Slot 3 contain standard high-resolution/medium-power SMUs 
        (B1511B with E5288A ASU). This perfectly matches your earlier physical verification noting that 
        Manipulators are wired to Slots 2 and 3!
    Change SMU_DRAIN to 3 and SMU_GATE to 2 in config/settings.py
"""

import sys, os, time, socket

# ── Resolve project root robustly (works with Spyder runfile and CLI) ────
# Spyder sometimes passes __file__ as a relative path from a different cwd.
# We anchor to this file's real location on disk with os.path.realpath.
_THIS_FILE    = os.path.realpath(__file__)          # absolute path of diagnose.py
_TOOLS_DIR    = os.path.dirname(_THIS_FILE)         # …/automation/tools
_PROJECT_ROOT = os.path.dirname(_TOOLS_DIR)         # …/automation
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)
# ────────────────────────────────────────────────────────────────────────

from instruments.b1500a import B1500A, B1500AError
from config.settings    import *
from core.prober        import P200LProber
from instruments.b1500a import B1500A
from core.diemap        import DieMap

SEP = "─" * 60


def test_prober() -> None:
    print(SEP)
    print("P200L PROBER DIAGNOSTICS")
    print(SEP)

    prober = P200LProber(PROBER_IP, PROBER_PORT, PROBER_TIMEOUT)
    try:
        print(f"  Connecting to {PROBER_IP}:{PROBER_PORT} …")
        prober.connect()
        print("  ✓ Connected")

        idn = prober.identify()
        print(f"  ✓ IDN: {idn}")

        homed = prober.is_homed()
        print(f"  Homed: X={homed[0]}  Y={homed[1]}  Z={homed[2]}")
        if not all(homed):
            print("  Homing all axes …")
            prober.home_all()
            print("  ✓ Homed")

        pos = prober.get_position()
        print(f"  Position (user): X={pos[0]:.3f}  Y={pos[1]:.3f}  Z={pos[2]:.3f} mils")

        status = prober.get_status()
        print(f"  Status: {status}")

        err = prober.get_error()
        print(f"  Last error: {err}")

        # Small test move
        print("  Moving to (100, 100) mils …")
        prober.platen_up()
        pos = prober.move_xy_abs(100.0, 100.0, settle_s=0.5)
        print(f"  ✓ Arrived at {pos}")

        print("  Returning to origin …")
        prober.move_xy_abs(0.0, 0.0, settle_s=0.5)
        print("  ✓ Back at origin")

        print("  Setting Z setpoints …")
        prober.set_z_setpoints(
            up=PLATEN_Z_UP, down=PLATEN_Z_DOWN,
            standby=PLATEN_Z_STANDBY, overdrive=PLATEN_Z_OVERDRIVE,
        )
        print("  ✓ Z setpoints configured")

    except Exception as e:
        print(f"  ✗ Prober error: {e}")
    finally:
        prober.disconnect()
        print("  Disconnected.")


def test_b1500a() -> None:
    print(SEP)
    print("B1500A DIAGNOSTICS")
    print(SEP)

    b = B1500A(B1500A_VISA_RESOURCE, B1500A_TIMEOUT_MS)
    try:
        print(f"  Opening VISA resource: {B1500A_VISA_RESOURCE} …")
        b.connect()
        print("  ✓ Connected")

        idn = b._query("*IDN?")
        print(f"  ✓ IDN: {idn}")

        print("  Resetting instrument …")
        b.reset()
        print("  ✓ Reset complete")

        # ── Detect installed modules ───────────────────────────────────
        print("  Querying installed modules (UNT?) …")
        unt_raw = b._query("UNT?")
        print(f"  UNT? raw: {unt_raw!r}")
        channels = b.query_installed_channels()
        if channels:
            print(f"  ✓ Installed SMU channels: {channels}")
            print(f"  ➜ Update config/settings.py:")
            print(f"      SMU_DRAIN  = {channels[0]}")
            if len(channels) >= 2:
                print(f"      SMU_GATE   = {channels[1]}")
            if len(channels) >= 3:
                print(f"      SMU_SOURCE = {channels[2]}")
        else:
            print("  ⚠ Could not auto-detect channels from UNT?")

        # ── Error check ────────────────────────────────────────────────
        err = b._query("ERR?")
        print(f"  Error status: {err}")
        b._write("*CLS")   # clear any leftover errors from reset/detection

        # ── Spot measurement using first detected channel ──────────────
        if not channels:
            print("  ✗ Skipping spot measurement – no channels detected.")
            return

        test_ch = 2 if 2 in channels else channels[0] # Skip Channel 1 (B1530A WGFMU)
        print(f"\n  Spot measurement at 0 V on CH{test_ch} …")
        i = b.spot_measurement(test_ch, test_ch, voltage=0.0, compliance=0.01)
        print(f"  ✓ I @ 0V = {i:.4e} A  (CH{test_ch})")
        print(f"\n  ✅ B1500A fully operational.")
        print(f"     Set SMU_DRAIN = {test_ch} in config/settings.py.")

    except B1500AError as e:
        print(f"  ✗ B1500A measurement error: {e}")
    except Exception as e:
        print(f"  ✗ Error: {e}")
        import traceback; traceback.print_exc()
    finally:
        try:
            b._write("CL")
        except Exception:
            pass
        b.disconnect()
        print("  Disconnected.")


def test_diemap() -> None:
    print(SEP)
    print("DIE MAP DIAGNOSTICS")
    print(SEP)

    dm = DieMap(
        corners             = WAFER_CORNERS,
        die_pitch_mils      = DIE_INDEX_MILS,
        wafer_diameter_mils = WAFER_DIAMETER_MILS,
        edge_exclusion_mils = EDGE_EXCLUSION_MILS,
    )

    print(f"  Grid size   : {dm.n_cols} cols × {dm.n_rows} rows")
    print(f"  Total dies  : {dm.total_dies()}")
    print(f"  Testable    : {dm.testable_count()}")
    print(f"  Wafer centre: ({dm.center[0]:.1f}, {dm.center[1]:.1f}) mils")
    import math
    print(f"  Align angle : {math.degrees(dm.alignment_angle):.4f}°")
    print("\n  First 5 testable dies (snake order):")
    for col, row in dm.snake_order()[:5]:
        d = dm.get_die(col, row)
        print(f"    ({col:2d},{row:2d})  x={d['x_mils']:.1f}  y={d['y_mils']:.1f}")

    print("\n  Saving die map CSV …")
    os.makedirs("data", exist_ok=True)
    dm.save("data/diemap_diagnostic.csv")
    print("  Saving die map plot …")
    fig = dm.plot(show=False)
    fig.savefig("data/diemap_diagnostic.png", dpi=120, bbox_inches="tight")
    import matplotlib.pyplot as plt
    plt.close(fig)
    print("  ✓ data/diemap_diagnostic.png saved")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Hardware diagnostics")
    parser.add_argument("--prober",  action="store_true", help="Test P200L prober")
    parser.add_argument("--b1500a",  action="store_true", help="Test B1500A")
    parser.add_argument("--diemap",  action="store_true", help="Test die map")
    parser.add_argument("--all",     action="store_true", help="Run all tests")
    args = parser.parse_args()

    if args.all or not any(vars(args).values()):
        test_diemap()
        test_prober()
        test_b1500a()
    else:
        if args.diemap:  test_diemap()
        if args.prober:  test_prober()
        if args.b1500a:  test_b1500a()

    print(SEP)
    print("Diagnostic complete.")
    print(SEP)