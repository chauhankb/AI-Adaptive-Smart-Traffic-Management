AI Adaptive Traffic Management - visual/emergency patch

Replace these files in your project:
  member3_signal_optimization/run_comparison.py
  member3_signal_optimization/build_network.py

The updated run_comparison.py draws four roadside signal housings in the SUMO GUI using TraCI polygons. Each housing has red/yellow/green circular lamps and the lamp colors follow the controller's current approach/phase. It also attempts to center and zoom the SUMO GUI view on the junction at startup.

The updated build_network.py keeps ordinary traffic randomized by seed but schedules four demo emergency vehicles at 30, 300, 600, and 900 seconds (N/E/S/W) so the emergency-vehicle behavior is visible in a 1200-second run. The dashboard alert checks loaded emergency vehicles as well as active ones.

Run from the Major project root:
  python .\member3_signal_optimization\run_comparison.py --source sumo --seed 42 --duration-cap 1200 --gui

Notes:
- Use the supplied build_network.py and run_comparison.py together.
- Emergency vehicle departures are intentionally deterministic for a repeatable demonstration; regular traffic remains randomized.
- Python syntax compilation passed in the packaging environment. SUMO GUI rendering and Windows TraCI runtime still need to be verified on the user's machine.
