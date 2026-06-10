#!/usr/bin/env python3
# main.py
"""
Automated Wafer Chip Testing System
=====================================
Entry point.  Reads config, builds die map, connects instruments,
launches the GUI dashboard, and runs the test sequencer.

Run:
    python main.py

Pre-requisites:
    1. P200L_Server must be running on the controller PC.
    2. Ethernet port on HOST must be configured:
         IP  : 169.254.22.73  (x ≠ 66, same subnet as 169.254.66.99)
         Mask: 255.255.0.0
    3. NI-VISA (NI MAX) installed with GPIB adapter enumerated.
    4. B1500A powered, GPIB cable connected, address = 10.
    5. gate smu1, drain smu3/4, drain smy4 or GNDU:GND

# Raw index codes accepted by the netProbe server:
":PRB:DN"   # Index DOWN (Drops the platen structure into contact)
":PRB:UP"   # Index UP (Lifts the platen up into an air travel gap)
(core/prober.py), these values map directly to your abstraction functions:
    self.prober.platen_up()
    self.prober.platen_down()

Problems:
    1. prober didn't index downso it didn't touch the plateau; -- not solved
    2. the prober moved  away from the wafer. Wafer is placed in the center of the plateau and diaagnose.py seems
    to be able to locaate it. -- not solved
    3. Not lower the plateau but put the index down. It is a function in  p200L  navigator called index DN -- not solved
    4. Joystick should at least move to the wafer based on the corner values provided and then index dn
    and teach, then perform sweep and index up, then move to the right if we start from the top left,
    and then correct and then repeat the cycle. -- not achieved
    What are the code to index up and index down?
    in "[TEACH] Inspect probe contact through microscope.
      - Adjust probe tips manually if needed.
      - Confirm probes are centred on the die.
      Press ENTER when ready to lower platen …"
    i try to manually move probe tips to the center of  the die but failed because the  micrommanipulator
    is locked; -- resolved;
    However, after I move probbe to  the center of  die, the code moves  the probe away from the die;
    5. at TEACH STATUS, I manually move  the prober to the let corner of the die, the prober is not indexed
    dn and it moved to other place which is away from the die. Make sure it  only moves to the righ by index!!!
    a small distance after Teach to be able to scan next die.  
    6. the probe still moves away from the die after the second "Enter". Only need to move to the right
    sllighty by index. 
    7. Now the plateau still moved away from the prober (actully prober don't move). 
    
questions:
    1. There are 3 probes, which one  we are using? or use  all of it?
Process:
    0. clear previous  operations. 
    1. Align the  wafer: we manually move the plateau with the wafer under the probe.
    2. code need to set this point as (0,0).
    2.1 Teach!
    2.2 set the index size as  10,10 .
    4. put index dn, perform thee action users want to perform. We  could just perform IV sweep right now.
    Scan in the X direction (do not deflect in Y) across the wafer and observe the position of the 
street as it changes relative to the aligned probe tip. 
    5. index up, moves to right by one index using x-y nvigatiion. 
        X-Y Indexing with Navigation Jog  
        Enter the desired X-Y index size in the X-Y index box.  
        Click on the LO/HI/IDX button until IDX is selected as shown at 
        right.  
        Click and the left mouse on the jog button pointing in the 
        required direction on the wafer or DUT.  The index move is 
        performed when the jog button is released.  
    6. It keeps moving  to the  right  until  to reachs the right corner. IT should move down,
    correct, move  to  the left;
    7. when the pattern scores suddenly drops, we need to learn again. 
when we want to move to the next wafer using "New DUT". 
New DUT
The prober stage is moved to the front of travel to load a new wafer. The stage is then moved back to center to 
resume probing. The Stop button is enabled during the move. The Teach Unload Location allows the operator to
 define a new XYZ unload position.


what if we start from a simple task:
    assume user will move plateau to the right place so that wafer is right under the  probe.
    The code  need to  put index down, teach, index up, move to right  by index, correct, index down,index up
    move to the right, correct, index  down, index up, move  to the right;
    Let this process loop  for ten times.
    Index size  is 10,10 (x,y) mils.
    
"""


#!/usr/bin/env python3
# main.py
"""
Automated Wafer Chip Testing System
Simplified 10-Cycle Workflow:
1. User manually moves platen → wafer under probes
2. User confirms → Code runs INDEX DN (:PRB:DN)
3. Teach current position as (0,0) origin
4. Loop 10 times:
   INDEX UP → Move Right (X+10 mils, Y=0) → Vision Correct → INDEX DN → IV Sweep
5. Final INDEX UP after all cycles

Strict rule: Only X-axis movement, no Y drift
"""

import sys
import logging
import os
import datetime
import threading

# Fix logging encoding for Windows Spyder
os.environ["PYTHONIOENCODING"] = "utf-8"


# Logging setup
os.makedirs("logs", exist_ok=True)
os.makedirs("data", exist_ok=True)

log_file = f"logs/run_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.log"
logging.basicConfig(
    level   = logging.INFO,
    format  = "%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    handlers=[
        logging.StreamHandler(sys.stdout),
        logging.FileHandler(log_file, encoding="utf-8"),
    ],
)
logger = logging.getLogger("main")

# Add project root to path
sys.path.insert(0, os.path.dirname(__file__))

# Import global config
from config.settings  import (
    PROBER_IP, PROBER_PORT, PROBER_TIMEOUT,
    B1500A_VISA_RESOURCE, B1500A_TIMEOUT_MS,
    WAFER_CORNERS, DIE_INDEX_MILS,
    WAFER_DIAMETER_MILS, EDGE_EXCLUSION_MILS,
    PLATEN_Z_UP, PLATEN_Z_DOWN, PLATEN_Z_STANDBY, PLATEN_Z_OVERDRIVE,
    AUTOZMODE, DISABLE_JOYSTICK_DURING_AUTO,
    SMU_DRAIN, SMU_GATE, SMU_SOURCE,
    IV_SWEEP, DATA_DIR,
)

# Import core modules
from core.prober       import P200LProber
from instruments.b1500a import B1500A
from core.diemap        import DieMap
from core.sequencer     import TestSequencer
from ui.dashboard       import Dashboard

# Global test config dictionary
TEST_CONFIG = {
    "platen_z_up"       : PLATEN_Z_UP,
    "platen_z_down"     : PLATEN_Z_DOWN,
    "platen_z_standby"  : PLATEN_Z_STANDBY,
    "platen_z_overdrive": PLATEN_Z_OVERDRIVE,
    "auto_z_mode"       : AUTOZMODE,
    "disable_joystick"  : DISABLE_JOYSTICK_DURING_AUTO,
    "smu_drain"         : SMU_DRAIN,
    "smu_gate"          : SMU_GATE,
    "smu_source"        : SMU_SOURCE,
    "iv_sweep"          : IV_SWEEP,
}

def _run_sequencer(seq: TestSequencer, dashboard: Dashboard) -> None:
    """Background thread for test sequence + GUI callback"""
    _last_iv = {}

    # Patch IV measurement to pass data to GUI
    original_measure_iv = seq.b1500a.measure_iv
    def measure_iv_patched(**kwargs):
        df = original_measure_iv(**kwargs)
        _last_iv["df"] = df
        return df
    seq.b1500a.measure_iv = measure_iv_patched

    def on_die_complete(result: dict, iv_df):
        """Callback for per-cycle GUI update"""
        dashboard.post_result(result, iv_df)

    try:
        logger.info("=== Starting Instrument Initialization ===")
        seq.setup_prober()
        # Skip B1500 error check temporarily for testing movement first
        seq.setup_b1500a()

        # Run main 10-cycle sequence (interactive manual alignment + auto loop)
        summary = seq.run(callback=on_die_complete)

        # Save final report
        summary_path = seq.save_summary()
        logger.info(f"Test completed. Summary saved: {summary_path}")

        # Calculate yield
        if not summary.empty and "status" in summary.columns:
            total = len(summary)
            complete = (summary["status"] == "completed").sum()
            logger.info(f"Total Cycles: {total} | Completed: {complete}")

    except KeyboardInterrupt:
        logger.warning("Test stopped manually by user")
        seq.emergency_stop()
    except Exception as e:
        logger.critical(f"Runtime Error: {str(e)}", exc_info=True)
        seq.emergency_stop()
    finally:
        # Safe teardown: retract platen, restore manual control
        seq.teardown()
        logger.info("Sequencer thread exited")

def main() -> None:
    logger.info("=" * 60)
    logger.info("Automated Wafer Chip Testing System - Simplified 10-Cycle Mode")
    logger.info("Workflow: Manual Align, Index DN, Teach, 10 Cycles Right Move + IV Test")
    logger.info("=" * 60)

    # 1. Initialize Die Map (for position reference only)
    logger.info("Loading wafer geometry & die map...")
    die_map = DieMap(
        corners             = WAFER_CORNERS,
        die_pitch_mils      = DIE_INDEX_MILS,
        wafer_diameter_mils = WAFER_DIAMETER_MILS,
        edge_exclusion_mils = EDGE_EXCLUSION_MILS,
    )
    logger.info(
        f"Die Grid: {die_map.n_cols} cols × {die_map.n_rows} rows | "
        f"Testable Dies: {die_map.testable_count()}"
    )

    # 2. Connect P200L Prober & B1500A
    logger.info("Connecting to P200L Prober...")
    prober = P200LProber(
        ip      = PROBER_IP,
        port    = PROBER_PORT,
        timeout = PROBER_TIMEOUT,
    )

    logger.info("Connecting to B1500A Parameter Analyzer...")
    b1500a = B1500A(
        resource_name = B1500A_VISA_RESOURCE,
        timeout_ms    = B1500A_TIMEOUT_MS,
    )

    # Establish physical connections
    prober.connect()
    b1500a.connect()
    logger.info("All instruments connected successfully")

    # 3. Create Sequencer Instance
    seq = TestSequencer(
        prober   = prober,
        b1500a   = b1500a,
        die_map  = die_map,
        config   = TEST_CONFIG,
        data_dir = DATA_DIR,
    )

    # 4. Start GUI Dashboard
    dashboard = Dashboard(die_map)

    # 5. Run sequencer in background thread (non-blocking for GUI)
    seq_thread = threading.Thread(
        target = _run_sequencer,
        args   = (seq, dashboard),
        daemon = True,
        name   = "TestSequencerThread"
    )
    seq_thread.start()

    # Start GUI (blocks until window closed)
    logger.info("Launching GUI Dashboard...")
    dashboard.start()

    # 6. Post-test cleanup
    logger.info("GUI closed. Waiting for background thread...")
    seq_thread.join(timeout=5)

    # Disconnect all hardware
    prober.disconnect()
    b1500a.disconnect()
    logger.info("All instrument connections closed. System exit.")

if __name__ == "__main__":
    main()