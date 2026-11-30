SUMO VISUAL IMPROVEMENTS - V2

Updated in this package:
- run_comparison.py: asks SUMO GUI to set a centered boundary around the intersection at startup, in addition to the view settings. It is guarded so GUI API differences do not break simulation.
- sumo_viewsettings.xml: sets the viewport center to (300, 300), uses a closer initial view, and enables generation of 3D traffic-light models where supported.
- dashboard.py: preserved from the supplied project, including existing emergency alert changes.

Install:
1. Back up your current member3_signal_optimization/run_comparison.py and sumo_viewsettings.xml.
2. Extract this ZIP and replace those two files in the same folder. dashboard.py is included unchanged from the uploaded project.
3. Run from the project root:
   python .\\member3_signal_optimization\\run_comparison.py --source sumo --seed 42 --duration-cap 1200 --gui

Important:
- The intersection is centered based on the current network coordinates (0..600, center around 300,300). If you regenerate the network with different coordinates, the boundary needs to be adjusted.
- SUMO's built-in 3D traffic-light model support depends on SUMO GUI/OpenGL settings and the network's TLS geometry. This change attempts to enable it but cannot guarantee full roadside 3-circle housings in every SUMO build. If those are still absent, a separate custom signal overlay must be added and tested against the actual junction geometry.
