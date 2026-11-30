# Three-controller SUMO comparison

## Files
- `run_comparison.py`: updated runner comparing FIXED, ADAPTIVE, and RL.
- `rl_agent.py`: Q-learning agent module used by the runner.

## Install
Copy `run_comparison.py` into `member3_signal_optimization/`, replacing the old runner.
Ensure your existing `rl_agent.py` and trained `q_table.json` are in that same folder.
Keep all other project files and folders unchanged.

## Run
From the project root:
```powershell
python .\member3_signal_optimization\run_comparison.py --seed 42
```

For GUI:
```powershell
python .\member3_signal_optimization\run_comparison.py --seed 42 --gui
```

If the Q-table is in a different location:
```powershell
python .\member3_signal_optimization\run_comparison.py --q-table "C:\path\to\q_table.json"
```

The script runs the fixed, rule-based adaptive, and greedy Q-learning controllers sequentially on the same network, route demand, seed, and duration cap. Outputs are written beside the runner:
- `comparison_results.csv`
- `green_decisions.csv`

This is an experimental comparison. Do not claim RL is better unless the measured results support that conclusion. The runner was syntax-checked, but must be executed on the user's machine to verify local SUMO/network integration.
