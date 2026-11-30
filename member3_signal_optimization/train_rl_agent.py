"""Train/evaluate a tabular Q-learning traffic-signal agent in SUMO."""
from __future__ import annotations

import argparse
import csv
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJECT_ROOT = HERE.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

def configure_sumo_python():
    home = os.environ.get("SUMO_HOME")
    if home:
        tools = str(Path(home) / "tools")
        if tools not in sys.path:
            sys.path.insert(0, tools)

configure_sumo_python()
try:
    import traci
except ImportError as exc:
    raise SystemExit("Cannot import TraCI. Set SUMO_HOME and ensure SUMO_HOME/tools is available.") from exc

from build_network import build_network, find_sumo_binary
from signal_controller import APPROACH_EDGES, APPROACH_ORDER, discover_signal_groups, make_state
from rl_agent import ACTIONS, QLearningAgent, encode_state

def get_queues(conn):
    queues = {}
    for direction, edge in APPROACH_EDGES.items():
        count = 0
        try:
            for lane_index in range(conn.edge.getLaneNumber(edge)):
                lane_id = f"{edge}_{lane_index}"
                count += int(conn.lane.getLastStepHaltingNumber(lane_id))
        except Exception:
            # Fall back to the lane IDs SUMO reports for this edge.
            for lane_id in conn.lane.getIDList():
                if lane_id.rsplit("_", 1)[0] == edge:
                    count += int(conn.lane.getLastStepHaltingNumber(lane_id))
        queues[direction] = count
    return queues

def find_emergency_approaches(conn):
    found = set()
    for vehicle_id in conn.vehicle.getIDList():
        try:
            if conn.vehicle.getTypeID(vehicle_id) != "emergency":
                continue
            edge = conn.vehicle.getRoadID(vehicle_id)
            for direction, inbound in APPROACH_EDGES.items():
                if edge == inbound:
                    found.add(direction)
        except Exception:
            pass
    return found

def run_episode(net_file, route_file, episode, agent, explore=True, gui=False, duration_cap=1500):
    sumo = find_sumo_binary("sumo-gui" if gui else "sumo")
    cmd = [
        sumo, "-n", str(net_file), "-r", str(route_file),
        "--no-step-log", "true", "--duration-log.disable", "true",
        "--time-to-teleport", "-1", "--waiting-time-memory", "1000",
        "--seed", str(episode + 42),
    ]
    if gui:
        view = HERE / "sumo_viewsetting.xml"
        if view.is_file():
            cmd.extend(["--gui-settings-file", str(view)])
        cmd.extend(["--start", "--delay", "20"])

    label = f"qlearning_episode_{episode}"
    traci.start(cmd, label=label)
    conn = traci.getConnection(label)
    try:
        groups = discover_signal_groups(conn)
        total_reward = 0.0
        total_queue_steps = 0
        arrived = 0
        decisions = 0
        now = conn.simulation.getTime()
        current_direction = "N"
        # Start in a valid green phase.
        conn.trafficlight.setRedYellowGreenState(groups.tls_id, make_state(groups, current_direction, "G"))
        step_count = 0
        decision_rows = []

        # Give the initial green a short real simulation interval before learning decisions.
        for _ in range(10):
            if conn.simulation.getMinExpectedNumber() <= 0 or step_count >= duration_cap:
                break
            conn.simulationStep()
            step_count += 1
            q = get_queues(conn)
            total_queue_steps += sum(q.values())
            total_reward -= sum(q.values())
            arrived += len(conn.simulation.getArrivedIDList())

        while conn.simulation.getMinExpectedNumber() > 0 and step_count < duration_cap:
            queues = get_queues(conn)
            state = encode_state(queues)

            # Emergency override is a safety rule; the learned policy handles normal traffic.
            emergency = find_emergency_approaches(conn)
            if emergency:
                direction = max(emergency, key=lambda d: queues[d])
                action_index = None
                green_seconds = 15
                reason = "Emergency override"
            else:
                action_index = agent.choose_action(state, explore=explore)
                direction, green_seconds = ACTIONS[action_index]
                reason = "Q-learning selected action"

            # Transition safely: green -> yellow -> all-red -> next green.
            conn.trafficlight.setRedYellowGreenState(groups.tls_id, make_state(groups, current_direction, "y"))
            for _ in range(3):
                if conn.simulation.getMinExpectedNumber() <= 0 or step_count >= duration_cap:
                    break
                conn.simulationStep(); step_count += 1
                q = get_queues(conn)
                total_queue_steps += sum(q.values())
                arrived += len(conn.simulation.getArrivedIDList())
                total_reward -= sum(q.values())

            conn.trafficlight.setRedYellowGreenState(groups.tls_id, "r" * groups.signal_count)
            for _ in range(1):
                if conn.simulation.getMinExpectedNumber() <= 0 or step_count >= duration_cap:
                    break
                conn.simulationStep(); step_count += 1
                q = get_queues(conn)
                total_queue_steps += sum(q.values())
                arrived += len(conn.simulation.getArrivedIDList())
                total_reward -= sum(q.values())

            conn.trafficlight.setRedYellowGreenState(groups.tls_id, make_state(groups, direction, "G"))
            current_direction = direction
            reward = 0.0
            elapsed_green = 0
            for _ in range(green_seconds):
                if conn.simulation.getMinExpectedNumber() <= 0 or step_count >= duration_cap:
                    break
                conn.simulationStep(); step_count += 1
                q = get_queues(conn)
                queue_sum = sum(q.values())
                total_queue_steps += queue_sum
                reward -= queue_sum
                # reward -= 0.25 * q[direction]  # extra penalty for queue on the served approach
                elapsed_green += 1
                arrived += len(conn.simulation.getArrivedIDList())

            # Use average queue cost as reward so green durations remain comparable.
            reward = reward / max(elapsed_green, 1)
            total_reward += reward
            next_state = encode_state(get_queues(conn))
            if action_index is not None:
                agent.learn(state, action_index, reward, next_state, done=(conn.simulation.getMinExpectedNumber() <= 0))
            decisions += 1
            decision_rows.append({
                "episode": episode, "time_s": round(conn.simulation.getTime(), 1),
                "state": state, "direction": direction, "green_s": green_seconds,
                "reward": round(reward, 3), "next_state": next_state,
                "emergency_override": int(action_index is None), "reason": reason,
            })

        return {
            "episode": episode,
            "simulation_seconds": round(conn.simulation.getTime(), 1),
            "steps": step_count,
            "vehicles_arrived": arrived,
            "decisions": decisions,
            "total_reward": round(total_reward, 2),
            "avg_queue_per_step": round(total_queue_steps / max(step_count, 1), 3),
            "decision_rows": decision_rows,
        }
    finally:
        conn.close()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--episodes", type=int, default=30, help="Training episodes (default: 30)")
    parser.add_argument("--duration-cap", type=int, default=1500)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--gui", action="store_true", help="Show SUMO GUI (slower; usually train without it)")
    parser.add_argument("--evaluate", action="store_true", help="Run one greedy evaluation episode after training")
    args = parser.parse_args()

    if args.episodes < 1:
        parser.error("--episodes must be at least 1")

    net_file, route_file = build_network()
    agent = QLearningAgent(seed=args.seed)
    q_path = HERE / "q_table.json"
    agent.load(q_path)
    summaries = []
    all_decisions = []

    for ep in range(args.episodes):
        result = run_episode(net_file, route_file, ep + 1, agent, explore=True, gui=args.gui, duration_cap=args.duration_cap)
        agent.end_episode()
        summaries.append({k: v for k, v in result.items() if k != "decision_rows"})
        all_decisions.extend(result["decision_rows"])
        print(
            f"Episode {ep+1}/{args.episodes}: "
            f"reward={result['total_reward']:.1f}, "
            f"avg_queue={result['avg_queue_per_step']}, "
            f"arrived={result['vehicles_arrived']}, "
            f"epsilon={agent.epsilon:.3f}"
        )
        agent.save(q_path)

    metrics_path = HERE / "rl_training_metrics.csv"
    with metrics_path.open("w", newline="", encoding="utf-8") as f:
        fields = ["episode", "simulation_seconds", "steps", "vehicles_arrived", "decisions", "total_reward", "avg_queue_per_step"]
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(summaries)

    decision_path = HERE / "rl_decisions.csv"
    with decision_path.open("w", newline="", encoding="utf-8") as f:
        fields = ["episode", "time_s", "state", "direction", "green_s", "reward", "next_state", "emergency_override", "reason"]
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(all_decisions)

    print(f"\nSaved Q-table: {q_path}")
    print(f"Saved training metrics: {metrics_path}")
    print(f"Saved decisions: {decision_path}")

    if args.evaluate:
        # Turn exploration off for evaluation.
        agent.epsilon = 0.0
        result = run_episode(net_file, route_file, args.episodes + 100, agent, explore=False, gui=args.gui, duration_cap=args.duration_cap)
        print("\nGREEDY EVALUATION")
        for key, value in result.items():
            if key != "decision_rows":
                print(f"{key}: {value}")

if __name__ == "__main__":
    main()
