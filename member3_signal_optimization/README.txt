Randomized SUMO traffic update

Files:
- build_network.py: generates randomized, seed-reproducible vehicle departure times, route movements, directional demand and emergency vehicles.
- run_comparison.py: regenerates traffic once for each seed and runs fixed, adaptive and RL on the exact same generated route file for that seed.

Install:
1. Back up the current member3_signal_optimization/build_network.py and run_comparison.py.
2. Copy these two files into member3_signal_optimization, replacing the old versions.
3. Keep all other project files unchanged.
4. Run one-seed test:
   python .\member3_signal_optimization\run_comparison.py --source sumo --seed 42
5. Then run multi-seed:
   python .\member3_signal_optimization\run_comparison.py --source sumo --seeds 42 99 123 2026 --duration-cap 2500

Fairness:
For each seed, the route file is generated once, then all three controllers use that same file. Different seeds produce different randomized traffic. The route file is overwritten at the start of each seed, so comparison_results.csv and multi_seed_summary.csv are the outputs to retain.

Notes:
- Demand is randomized within 300-second windows; each direction gets a random target rate between 220 and 760 vehicles/hour.
- Through/left/right movement proportions are 60%/20%/20%.
- Between 2 and 5 emergency vehicles are scheduled randomly, with a minimum 90-second gap when possible.
- Randomization is reproducible by seed. This is simulation traffic, not a calibrated real-city traffic distribution.
