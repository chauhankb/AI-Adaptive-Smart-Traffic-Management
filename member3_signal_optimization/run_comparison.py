
"""Compare fixed-time, rule-based adaptive, and Q-learning SUMO controllers."""
from __future__ import annotations

import argparse
import csv
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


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
    raise SystemExit(
        "Cannot import TraCI. Set SUMO_HOME and ensure "
        "SUMO_HOME/tools is available."
    ) from exc

from build_network import build_network, find_sumo_binary
from rl_agent import QLearningAgent, encode_state, ACTIONS
from signal_controller import (
    APPROACH_EDGES,
    APPROACH_ORDER,
    approach_demand,
    adaptive_green_seconds,
    choose_next_approach,
    discover_signal_groups,
    make_state,
)
from member2_density_estimation.density_module import get_lane_density_report
from member4_traffic_prediction.traffic_predictor import TrafficPredictor
from dashboard import start_dashboard, update_dashboard


DIRECTIONS = ("N", "S", "E", "W")
INBOUND_EDGES = set(APPROACH_EDGES.values())


# Four small custom signal housings are drawn as TraCI polygons so they are
# visible in SUMO GUI even when the network's native signal icons are hidden.
# Signal positions are derived from generated network geometry at runtime.
_SIGNAL_POSITIONS = {}
_SIGNAL_COLORS = {
    "RED": (255, 25, 25, 255),
    "YELLOW": (255, 210, 0, 255),
    "GREEN": (20, 230, 70, 255),
    "OFF": (45, 45, 45, 255),
}


def _circle_points(cx, cy, radius=1.15, count=16):
    import math
    return tuple((cx + radius * math.cos(2 * math.pi * i / count),
                  cy + radius * math.sin(2 * math.pi * i / count))
                 for i in range(count))


def _derive_signal_positions(conn):
    """Find roadside signal positions from each incoming lane's actual geometry."""
    import math
    positions = {}
    junction_points = []
    side_sign = {"N": 1.0, "S": -1.0, "E": -1.0, "W": 1.0}
    for direction, edge_id in APPROACH_EDGES.items():
        try:
            shape = conn.lane.getShape(f"{edge_id}_0")
            if len(shape) < 2:
                continue
            x0, y0 = shape[-2]
            x1, y1 = shape[-1]
            dx, dy = x1 - x0, y1 - y0
            length = math.hypot(dx, dy)
            if length < 1e-6:
                continue
            ux, uy = dx / length, dy / length
            cx = x1 - ux * 7.0 + (-uy) * 5.0 * side_sign[direction]
            cy = y1 - uy * 7.0 + ux * 5.0 * side_sign[direction]
            positions[direction] = (cx, cy)
            junction_points.append((x1, y1))
        except Exception as exc:
            print(f"Warning: could not derive {direction} signal position: {exc}")
    fallback = {"N": (290.0, 315.0), "S": (310.0, 285.0),
                "E": (315.0, 310.0), "W": (285.0, 290.0)}
    for direction in APPROACH_ORDER:
        positions.setdefault(direction, fallback[direction])
    if junction_points:
        center = (
            sum(point[0] for point in junction_points) / len(junction_points),
            sum(point[1] for point in junction_points) / len(junction_points),
        )
    else:
        center = (300.0, 300.0)
    return positions, center


def add_signal_visuals(conn, gui):
    """Draw roadside, three-circular-lamp signal housings in SUMO GUI."""
    if not gui:
        return {}
    positions, center = _derive_signal_positions(conn)
    handles = {}
    for direction, (cx, cy) in positions.items():
        lamp_centers = [(cx, cy + 2.8), (cx, cy), (cx, cy - 2.8)]
        housing = [(cx - 2.1, cy + 4.8), (cx + 2.1, cy + 4.8),
                   (cx + 2.1, cy - 4.8), (cx - 2.1, cy - 4.8)]
        try:
            conn.polygon.add(f"signal_housing_{direction}", housing,
                             (20, 22, 28, 255), True, "", 90)
            handles[direction] = []
            for index, (lx, ly) in enumerate(lamp_centers):
                pid = f"signal_{direction}_{index}"
                conn.polygon.add(pid, _circle_points(lx, ly, radius=1.35, count=24),
                                 _SIGNAL_COLORS["OFF"], True, "", 91)
                handles[direction].append(pid)
        except Exception as exc:
            print(f"Warning: custom signal drawing failed for {direction}: {exc}")
            return {}
    try:
        views = conn.gui.getIDList()
        if views:
            view = views[0]
            conn.gui.setOffset(view, center[0], center[1])
            conn.gui.setZoom(view, 230.0)
    except Exception as exc:
        print(f"Warning: could not auto-center SUMO view: {exc}")
    return handles



def update_signal_visuals(conn, handles, current_approach, phase):
    if not handles:
        return
    for direction, polygon_ids in handles.items():
        active = direction == current_approach
        state = "GREEN" if active and phase == "green" else (
            "YELLOW" if active and phase == "yellow" else "RED"
        )
        # Each housing has three lamps: red, yellow, green.
        # Exactly one lamp is illuminated for each state.
        colors = [
            _SIGNAL_COLORS["RED"] if state == "RED" else _SIGNAL_COLORS["OFF"],
            _SIGNAL_COLORS["YELLOW"] if state == "YELLOW" else _SIGNAL_COLORS["OFF"],
            _SIGNAL_COLORS["GREEN"] if state == "GREEN" else _SIGNAL_COLORS["OFF"],
        ]
        for pid, color in zip(polygon_ids, colors):
            try:
                conn.polygon.setColor(pid, color)
            except Exception:
                pass


def get_active_emergency_state(conn):
    """Return active emergency IDs, alert approaches and approaches needing priority."""
    active_ids = []
    alert_approaches = set()
    priority_approaches = set()
    inbound_to_direction = {edge: direction for direction, edge in APPROACH_EDGES.items()}

    for vehicle_id in conn.vehicle.getIDList():
        try:
            if conn.vehicle.getTypeID(vehicle_id) != "emergency":
                continue
            active_ids.append(vehicle_id)
            edge_id = conn.vehicle.getRoadID(vehicle_id)
            route = conn.vehicle.getRoute(vehicle_id)
            route_approach = next(
                (inbound_to_direction[edge] for edge in route if edge in inbound_to_direction),
                None,
            )
            actual_approach = inbound_to_direction.get(edge_id)
            if actual_approach:
                alert_approaches.add(actual_approach)
                priority_approaches.add(actual_approach)
            elif edge_id.startswith(":") and route_approach:
                # Keep priority while the emergency vehicle clears the junction.
                alert_approaches.add(route_approach)
                priority_approaches.add(route_approach)
            elif route_approach:
                # Keep alert visible on outgoing roads, but don't request another green.
                alert_approaches.add(route_approach)
        except Exception:
            continue
    return active_ids, alert_approaches, priority_approaches



def find_emergency_approaches(conn):
    """Compatibility helper: approaches currently eligible for emergency priority."""
    return get_active_emergency_state(conn)[2]


def load_camera_data(csv_path):
    """Load the prepared camera traffic-state CSV."""
    if not csv_path or not Path(csv_path).is_file():
        raise FileNotFoundError(
            f"Camera CSV not found: {csv_path}\n"
            "Run the camera pipeline and traffic-state preparation first."
        )

    snapshots = {}

    with Path(csv_path).open(
        "r", newline="", encoding="utf-8-sig"
    ) as file:
        reader = csv.DictReader(file)

        required = {"timestamp_s"}
        for direction in DIRECTIONS:
            required.add(f"normal_count_{direction}")
            required.add(f"emergency_count_{direction}")

        missing = required - set(reader.fieldnames or [])
        if missing:
            raise ValueError(
                f"Camera CSV missing columns: {sorted(missing)}"
            )

        for row in reader:
            timestamp = float(row["timestamp_s"])
            snapshot = {}

            for direction in DIRECTIONS:
                normal = int(float(row[f"normal_count_{direction}"]))
                emergency = int(float(row[f"emergency_count_{direction}"]))

                if normal < 0 or emergency < 0:
                    raise ValueError("Vehicle counts cannot be negative.")

                snapshot[direction] = {
                    "normal": normal,
                    "emergency": emergency,
                    "total": normal + emergency,
                }

            if timestamp in snapshots:
                raise ValueError(
                    f"Duplicate timestamp {timestamp} in camera CSV."
                )

            snapshots[timestamp] = snapshot

    if not snapshots:
        raise ValueError("Camera CSV contains no snapshots.")

    return sorted(snapshots.items())


def get_camera_snapshot(snapshots, simulation_time):
    """Return the latest camera snapshot at or before simulation time."""
    eligible = [
        snapshot
        for timestamp, snapshot in snapshots
        if timestamp <= simulation_time
    ]

    return eligible[-1] if eligible else None


def camera_demand(snapshot, approach):
    """Use detected vehicle count as a basic demand score."""
    return float(snapshot[approach]["total"])


def run_one(
    mode,
    net_file,
    route_file,
    duration_cap=1500,
    gui=False,
    source="sumo",
    camera_csv=None,
    seed=42,
    q_table_path=None,
):
    """Run one controller using SUMO measurements or camera replay."""

    snapshots = load_camera_data(camera_csv) if source == "camera" else []

    rl_agent = None
    if mode == "rl":
        q_path = Path(q_table_path) if q_table_path else HERE / "q_table.json"
        if not q_path.is_file():
            raise FileNotFoundError(
                f"RL Q-table not found: {q_path}\n"
                "Train the agent first: python train_rl_agent.py --episodes 30"
            )
        rl_agent = QLearningAgent(seed=seed)
        if not rl_agent.load(q_path):
            raise RuntimeError(f"Could not load RL Q-table: {q_path}")
        rl_agent.epsilon = 0.0  # comparison uses greedy evaluation, not exploration

    sumo = find_sumo_binary("sumo-gui" if gui else "sumo")

    cmd = [
        sumo,
        "-n", str(net_file),
        "-r", str(route_file),
        "--no-step-log", "true",
        "--duration-log.disable", "true",
        "--time-to-teleport", "-1",
        "--waiting-time-memory", "1000",
        "--seed", str(seed),
    ]

    if gui:
        view_settings = HERE / "sumo_viewsettings.xml"

        if view_settings.is_file():
            cmd.extend([
                "--gui-settings-file",
                str(view_settings)
            ])
        else:
            print(f"Warning: View settings not found: {view_settings}")

        cmd.extend(["--start", "--delay", "50"])

    label = f"member3_{mode}_{source}"
    traci.start(cmd, label=label)
    conn = traci.getConnection(label)

    try:
        groups = discover_signal_groups(conn)

        current_approach = "N"
        green_seconds = 30 if mode == "fixed" else 20
        yellow_seconds = 3
        all_red_seconds = 1

        phase = "green"
        phase_remaining = green_seconds

        conn.trafficlight.setRedYellowGreenState(
            groups.tls_id,
            make_state(groups, current_approach, "G"),
        )
        signal_visuals = add_signal_visuals(conn, gui)
        update_signal_visuals(conn, signal_visuals, current_approach, phase)

        now = conn.simulation.getTime()
        last_served = {a: now for a in APPROACH_ORDER}
        last_served[current_approach] = now

        step_count = 0
        total_halting_per_step = 0
        stopped_vehicle_steps = 0
        arrived_count = 0
        departed_count = 0

        adaptive_decisions = 0
        rl_decisions = 0
        emergency_priority_decisions = 0
        starvation_preventions = 0

        previous_was_emergency = False
        green_log = []
        dashboard_events = []
        dashboard_history = []
        emergency_events = []
        seen_emergency_ids = set()
        priority_granted_ids = set()
        pending_emergency_approaches = set()
        pending_emergency_ids = {}
        # The banner is hidden until an active emergency is actually detected.
        emergency_alert = ""
        emergency_approaches = set()

        predictor = TrafficPredictor(history_size=5)
        next_prediction_sample = 0.0
        prediction_interval = 300.0

        predicted_count = 0
        predicted_level = "LOW"

        while (
            conn.simulation.getMinExpectedNumber() > 0
            and step_count < duration_cap
        ):
            conn.simulationStep()
            step_count += 1
            now = conn.simulation.getTime()
            update_signal_visuals(conn, signal_visuals, current_approach, phase)

            # SUMO metrics remain available in both modes for evaluation.
            report = get_lane_density_report(conn)

            inbound = [
                lane for lane in report
                if lane.rsplit("_", 1)[0] in INBOUND_EDGES
            ]

            total_halting_per_step += sum(
                int(report[lane]["halting"]) for lane in inbound
            )

            vehicle_ids = conn.vehicle.getIDList()
            # Only vehicles currently active in the network trigger the alert.
            emergency_ids, emergency_alert_approaches, emergency_approaches = get_active_emergency_state(conn)
            labels = {"N": "NORTH", "S": "SOUTH", "E": "EAST", "W": "WEST"}

            # Latch an emergency approach until its priority green is granted.
            # This prevents a vehicle that clears during yellow/all-red from
            # disappearing before the controller can record/serve its request.
            pending_emergency_approaches.update(emergency_approaches)
            for vehicle_id in emergency_ids:
                if vehicle_id in seen_emergency_ids:
                    continue
                seen_emergency_ids.add(vehicle_id)
                matching_approaches = sorted(emergency_approaches or emergency_alert_approaches)
                approach = matching_approaches[0] if matching_approaches else ""
                emergency_events.append({
                    "time_s": round(now, 1),
                    "vehicle_id": vehicle_id,
                    "approach": approach,
                    "event": "DETECTED — priority request latched",
                })
                if approach and approach in emergency_approaches:
                    pending_emergency_ids.setdefault(approach, set()).add(vehicle_id)

            # If the emergency is already on the currently-green approach,
            # that green is immediately considered priority service.
            if mode in ("adaptive", "rl") and phase == "green" and current_approach in emergency_approaches:
                newly_granted = [vid for vid in emergency_ids if vid not in priority_granted_ids]
                if newly_granted:
                    priority_granted_ids.update(newly_granted)
                    emergency_priority_decisions += 1
                    green_log.append({
                        "time_s": round(now, 1),
                        "approach": current_approach,
                        "green_s": phase_remaining,
                        "approach_demand": 0,
                        "predicted_count": predicted_count if mode == "adaptive" else "",
                        "predicted_level": predicted_level if mode == "adaptive" else "",
                        "prediction_adjustment_s": 0 if mode == "adaptive" else "",
                        "event_type": "PRIORITY_GRANTED_EXISTING_GREEN",
                        "emergency_vehicle_ids": ", ".join(newly_granted),
                        "emergency_present": 1,
                        "emergency_priority_used": 1,
                        "starvation_prevention_used": 0,
                        "source": source,
                    })
                    emergency_events.append({
                        "time_s": round(now, 1),
                        "vehicle_id": ", ".join(newly_granted),
                        "approach": current_approach,
                        "event": "PRIORITY GRANTED — existing green serves emergency",
                    })
                    pending_emergency_approaches.discard(current_approach)
                    pending_emergency_ids.pop(current_approach, None)

            # Pre-empt an ordinary green as soon as an emergency is detected.
            # The normal yellow and all-red clearance still run before switching.
            if (
                mode in ("adaptive", "rl")
                and emergency_approaches
                and phase == "green"
                and current_approach not in emergency_approaches
            ):
                phase_remaining = min(phase_remaining, 1)

            if emergency_ids:
                approach_names = ", ".join(
                    labels.get(a, a) for a in sorted(emergency_alert_approaches)
                )
                emergency_alert = (
                    f"🚨 EMERGENCY VEHICLE DETECTED — {approach_names or 'NETWORK'}"
                    f" · IDs: {', '.join(emergency_ids[:4])}"
                )
            else:
                emergency_alert = ""

            # Make emergency vehicles visually distinct in the SUMO GUI.
            emergency_vehicle_ids = []
            for vehicle_id in vehicle_ids:
                try:
                    if conn.vehicle.getTypeID(vehicle_id) == "emergency":
                        emergency_vehicle_ids.append(vehicle_id)
                        if gui:
                            conn.vehicle.setColor(vehicle_id, (255, 35, 35, 255))
                            conn.vehicle.setShapeClass(vehicle_id, "emergency")
                except Exception:
                    pass
            stopped_vehicle_steps += sum(
                1 for vehicle_id in vehicle_ids
                if conn.vehicle.getSpeed(vehicle_id) < 0.1
            )

            arrived_count += len(conn.simulation.getArrivedIDList())
            departed_count += len(conn.simulation.getDepartedIDList())

            # Camera mode replays recorded observations against SUMO time.
            snapshot = (
                get_camera_snapshot(snapshots, now)
                if source == "camera"
                else None
            )

            if source == "sumo":
                observed_count = sum(
                    int(report[lane]["vehicles"]) for lane in inbound
                )
            elif snapshot is not None:
                observed_count = sum(
                    snapshot[a]["total"] for a in DIRECTIONS
                )
            else:
                observed_count = None

            if (
                observed_count is not None
                and now >= next_prediction_sample
            ):
                predictor.update(observed_count)
                predicted_count = predictor.predict()
                predicted_level = predictor.traffic_level(predicted_count)
                next_prediction_sample = now + prediction_interval

            # Publish live measurements to the local browser dashboard.
            direction_metrics = {}
            for approach, label in zip(DIRECTIONS, ("NORTH", "SOUTH", "EAST", "WEST")):
                edge_id = APPROACH_EDGES[approach]
                lane_rows = [
                    row for lane_id, row in report.items()
                    if lane_id.rsplit("_", 1)[0] == edge_id
                ]
                sumo_vehicles = sum(int(row.get("vehicles", 0)) for row in lane_rows)
                queue = sum(int(row.get("halting", 0)) for row in lane_rows)
                if source == "camera" and snapshot is not None:
                    visible_vehicles = int(snapshot[approach]["total"])
                else:
                    visible_vehicles = sumo_vehicles
                signal = "RED"
                if approach == current_approach:
                    signal = "GREEN" if phase == "green" else ("YELLOW" if phase == "yellow" else "RED")
                direction_metrics[label] = {
                    "vehicles": visible_vehicles,
                    "queue": queue,
                    "signal": signal,
                    "passed": 0,
                }
            dashboard_history.append({
                "time_s": round(now, 1),
                "queue": sum(item["queue"] for item in direction_metrics.values()),
            })
            update_dashboard({
                "status": f"Running {mode} controller",
                "emergency_alert": emergency_alert,
                "emergency_approaches": sorted(emergency_approaches),
                "controller": mode,
                "source": source,
                "time_s": round(now, 1),
                "step": step_count,
                "vehicles_passed": arrived_count,
                "vehicles_departed": departed_count,
                "vehicles_in_network": len(vehicle_ids),
                "decision_count": adaptive_decisions if mode == "adaptive" else len(green_log),
                "predicted_count": predicted_count,
                "predicted_level": predicted_level,
                "phase": phase,
                "active_direction": current_approach,
                "green_remaining": max(0, phase_remaining),
                "directions": direction_metrics,
                "events": dashboard_events[-100:],
                "emergency_events": emergency_events[-100:],
                "history": dashboard_history[-180:],
            })

            phase_remaining -= 1

            if phase_remaining > 0:
                continue

            if phase == "green":
                conn.trafficlight.setRedYellowGreenState(
                    groups.tls_id,
                    make_state(groups, current_approach, "y"),
                )
                phase = "yellow"
                phase_remaining = yellow_seconds
                continue

            if phase == "yellow":
                conn.trafficlight.setRedYellowGreenState(
                    groups.tls_id,
                    "r" * groups.signal_count,
                )
                phase = "all_red"
                phase_remaining = all_red_seconds
                continue

            # All-red interval is over. Select the next approach.
            report = get_lane_density_report(conn)
            starvation_used = False
            was_emergency = False
            prediction_adjustment = 0
            decision_reason_override = None

            if source == "sumo":
                emergency_alert_ids, emergency_alert_approaches, emergency_approaches = get_active_emergency_state(conn)
                pending_emergency_approaches.update(emergency_approaches)
                emergency_approaches = set(emergency_approaches) | set(pending_emergency_approaches)
            elif snapshot is not None:
                emergency_alert_ids = []
                emergency_alert_approaches = {
                    a for a in DIRECTIONS if snapshot[a]["emergency"] > 0
                }
                emergency_approaches = set(emergency_alert_approaches)
            else:
                emergency_alert_ids = []
                emergency_alert_approaches = set()
                emergency_approaches = set()

            emergency_labels = {
                "N": "NORTH", "S": "SOUTH", "E": "EAST", "W": "WEST"
            }
            emergency_alert = (
                "🚨 EMERGENCY VEHICLE DETECTED — "
                + ", ".join(emergency_labels[a] for a in sorted(emergency_alert_approaches))
                + (" · IDs: " + ", ".join(emergency_alert_ids[:4]) if emergency_alert_ids else "")
                if emergency_alert_ids or emergency_alert_approaches
                else ""
            )

            if mode == "fixed":
                # Preserve the original fixed-time cyclic baseline.
                current_approach = APPROACH_ORDER[
                    (APPROACH_ORDER.index(current_approach) + 1)
                    % len(APPROACH_ORDER)
                ]
                green_seconds = 30

            elif mode == "rl":
                # Q-learning state uses the same per-approach halting queues
                # as train_rl_agent.py. Emergency priority remains a safety override.
                queues = {}
                for direction, edge_id in APPROACH_EDGES.items():
                    queues[direction] = sum(
                        int(row.get("halting", 0))
                        for lane_id, row in report.items()
                        if lane_id.rsplit("_", 1)[0] == edge_id
                    )

                if emergency_approaches:
                    current_approach = max(
                        emergency_approaches, key=lambda a: queues.get(a, 0)
                    )
                    was_emergency = True
                    green_seconds = 40
                    emergency_priority_decisions += 1
                    decision_reason_override = "EMERGENCY TOP PRIORITY — starvation bypassed"
                else:
                    state = encode_state(queues)
                    action_index = rl_agent.choose_action(state, explore=False)
                    current_approach, green_seconds = ACTIONS[action_index]
                    decision_reason_override = "Q-learning policy"

                rl_decisions += 1

            else:
                overdue = {
                    a for a in APPROACH_ORDER
                    if now - last_served[a] >= 90.0
                }

                if emergency_approaches:
                    # Emergency has absolute priority over queue starvation,
                    # waiting-time fairness and traffic prediction adjustments.
                    if source == "camera" and snapshot is not None:
                        current_approach = max(
                            emergency_approaches,
                            key=lambda a: camera_demand(snapshot, a),
                        )
                    else:
                        emergency_queues = {
                            direction: sum(
                                int(row.get("halting", 0))
                                for lane_id, row in report.items()
                                if lane_id.rsplit("_", 1)[0] == APPROACH_EDGES[direction]
                            )
                            for direction in emergency_approaches
                        }
                        current_approach = max(
                            emergency_approaches,
                            key=lambda a: emergency_queues.get(a, 0),
                        )
                    was_emergency = True
                    starvation_used = False
                    base_green = 40
                elif source == "camera" and snapshot is not None:
                    # Emergency replay counts override starvation and demand.
                    if emergency_approaches:
                        current_approach = max(
                            emergency_approaches,
                            key=lambda a: camera_demand(snapshot, a),
                        )
                        was_emergency = True
                        starvation_used = False
                        base_green = 40
                    else:
                        overdue_candidates = [
                            a for a in APPROACH_ORDER if a in overdue
                        ]
                        candidates = overdue_candidates if overdue_candidates else list(APPROACH_ORDER)
                        current_approach = max(
                            candidates,
                            key=lambda a: camera_demand(snapshot, a),
                        )
                        starvation_used = current_approach in overdue
                        base_green = max(10, min(40, int(10 + camera_demand(snapshot, current_approach))))

                elif source == "camera":
                    # No camera sample is available at this simulation time.
                    current_approach = APPROACH_ORDER[
                        (APPROACH_ORDER.index(current_approach) + 1)
                        % len(APPROACH_ORDER)
                    ]
                    base_green = 20

                else:
                    current_approach, was_emergency = choose_next_approach(
                        report,
                        last_served,
                        now,
                        emergency_approaches,
                        previous_was_emergency,
                        max_red_wait=90.0,
                    )

                    starvation_used = (
                        current_approach in overdue and not was_emergency
                    )

                    base_green = adaptive_green_seconds(
                        approach_demand(report, current_approach)
                    )

                if was_emergency:
                    emergency_priority_decisions += 1

                if starvation_used:
                    starvation_preventions += 1

                prediction_adjustment = 0 if was_emergency else {
                    "LOW": -2,
                    "MEDIUM": 0,
                    "HIGH": 2,
                }[predicted_level]

                green_seconds = max(
                    10,
                    min(40, base_green + prediction_adjustment),
                )
                adaptive_decisions += 1

            previous_was_emergency = was_emergency
            last_served[current_approach] = now

            selected_emergency_ids = []
            if was_emergency:
                granted_ids = sorted(pending_emergency_ids.get(current_approach, set()))
                active_ids_here = [
                    vid for vid in emergency_ids
                    if vid not in priority_granted_ids
                ]
                granted_ids = sorted(set(granted_ids) | set(active_ids_here))
                selected_emergency_ids = list(granted_ids)
                if granted_ids:
                    priority_granted_ids.update(granted_ids)
                emergency_events.append({
                    "time_s": round(now, 1),
                    "vehicle_id": ", ".join(granted_ids) if granted_ids else "emergency request",
                    "approach": current_approach,
                    "event": "PRIORITY GREEN GRANTED — starvation bypassed",
                })
                pending_emergency_approaches.discard(current_approach)
                pending_emergency_ids.pop(current_approach, None)

            if source == "camera" and snapshot is not None:
                demand = camera_demand(snapshot, current_approach)
            else:
                demand = approach_demand(report, current_approach)

            decision_reason = []
            if decision_reason_override:
                decision_reason.append(decision_reason_override)
            else:
                if was_emergency:
                    decision_reason.append("Emergency priority")
                if starvation_used:
                    decision_reason.append("Starvation prevention")
                if prediction_adjustment:
                    decision_reason.append(f"Prediction {prediction_adjustment:+d}s")
                if not decision_reason:
                    if mode == "adaptive":
                        decision_reason.append("Demand-based")
                    elif mode == "rl":
                        decision_reason.append("Q-learning policy")
                    else:
                        decision_reason.append("Fixed-time cycle")
            dashboard_events.append({
                "time_s": round(now, 1),
                "approach": current_approach,
                "green_s": green_seconds,
                "demand": round(demand, 2),
                "reason": ", ".join(decision_reason),
            })
            update_dashboard({
                "status": f"Running {mode} controller",
                "emergency_alert": emergency_alert,
                "emergency_approaches": sorted(emergency_approaches),
                "controller": mode,
                "source": source,
                "time_s": round(now, 1),
                "step": step_count,
                "vehicles_passed": arrived_count,
                "vehicles_departed": departed_count,
                "vehicles_in_network": len(conn.vehicle.getIDList()),
                "decision_count": adaptive_decisions if mode == "adaptive" else len(green_log) + 1,
                "predicted_count": predicted_count,
                "predicted_level": predicted_level,
                "phase": "green",
                "active_direction": current_approach,
                "green_remaining": green_seconds,
                "directions": direction_metrics,
                "events": dashboard_events[-100:],
                "emergency_events": emergency_events[-100:],
                "history": dashboard_history[-180:],
            })

            green_log.append({
                "time_s": round(now, 1),
                "approach": current_approach,
                "green_s": green_seconds,
                "approach_demand": round(demand, 2),
                "predicted_count": (
                    predicted_count if mode == "adaptive" else ""
                ),
                "predicted_level": (
                    predicted_level if mode == "adaptive" else ""
                ),
                "prediction_adjustment_s": (
                    prediction_adjustment if mode == "adaptive" else ""
                ),
                "event_type": "SIGNAL_DECISION",
                "emergency_vehicle_ids": ", ".join(selected_emergency_ids or sorted(pending_emergency_ids.get(current_approach, set()))),
                "emergency_present": int(was_emergency or current_approach in emergency_approaches),
                "emergency_priority_used": int(was_emergency),
                "starvation_prevention_used": int(starvation_used),
                "source": source,
            })

            conn.trafficlight.setRedYellowGreenState(
                groups.tls_id,
                make_state(groups, current_approach, "G"),
            )
            phase = "green"
            phase_remaining = green_seconds

        return {
            "controller": mode,
            "source": source,
            "simulation_seconds": round(conn.simulation.getTime(), 1),
            "steps": step_count,
            "vehicles_departed": departed_count,
            "vehicles_arrived": arrived_count,
            "unfinished_expected": conn.simulation.getMinExpectedNumber(),
            "avg_inbound_queue_vehicles": round(
                total_halting_per_step / max(step_count, 1), 3
            ),
            "estimated_stopped_vehicle_steps_per_arrival": round(
                stopped_vehicle_steps / max(arrived_count, 1), 3
            ),
            "adaptive_green_decisions": adaptive_decisions,
            "rl_decisions": rl_decisions,
            "emergency_priority_decisions": emergency_priority_decisions,
            "starvation_prevention_decisions": starvation_preventions,
            "green_log": green_log,
        }

    finally:
        conn.close()


def write_outputs(results):
    """Write per-run results, all decisions, and controller averages."""
    if not results:
        print("No results to write.")
        return

    metrics_path = HERE / "comparison_results.csv"
    metric_fields = [key for key in results[0] if key != "green_log"]
    with metrics_path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=metric_fields)
        writer.writeheader()
        for result in results:
            writer.writerow({key: result.get(key, "") for key in metric_fields})

    log_path = HERE / "green_decisions.csv"
    fields = [
        "seed", "controller", "source", "time_s", "approach", "green_s",
        "approach_demand", "predicted_count", "predicted_level",
        "prediction_adjustment_s", "event_type", "emergency_vehicle_ids",
        "emergency_present", "emergency_priority_used", "starvation_prevention_used",
    ]
    with log_path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for result in results:
            for item in result["green_log"]:
                writer.writerow({"seed": result.get("seed", ""),
                                 "controller": result["controller"], **item})

    # Average numeric metrics by controller across the selected seeds.
    numeric_fields = [
        "simulation_seconds", "steps", "vehicles_departed", "vehicles_arrived",
        "unfinished_expected", "avg_inbound_queue_vehicles",
        "estimated_stopped_vehicle_steps_per_arrival", "adaptive_green_decisions",
        "rl_decisions", "emergency_priority_decisions", "starvation_prevention_decisions",
    ]
    summary_path = HERE / "multi_seed_summary.csv"
    with summary_path.open("w", newline="", encoding="utf-8") as file:
        fields = ["controller", "runs"] + [f"mean_{name}" for name in numeric_fields]
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for controller in ("fixed", "adaptive", "rl"):
            group = [r for r in results if r["controller"] == controller]
            if not group:
                continue
            row = {"controller": controller, "runs": len(group)}
            for name in numeric_fields:
                vals = [float(r[name]) for r in group if r.get(name) not in (None, "")]
                row[f"mean_{name}"] = round(sum(vals) / len(vals), 3) if vals else ""
            writer.writerow(row)

    print(f"\nPer-seed metrics saved to: {metrics_path}")
    print(f"All green decisions saved to: {log_path}")
    print(f"Controller averages saved to: {summary_path}")


def choose_source():
    """Show the startup menu and return the selected input source."""
    print("\n" + "=" * 48)
    print(" AI ADAPTIVE SMART TRAFFIC MANAGEMENT")
    print("=" * 48)
    print("Choose traffic input mode:\n")
    print("A) SUMO Simulation")
    print("B) Camera Video Replay")
    print("=" * 48)

    while True:
        choice = input("Enter your choice (A/B): ").strip().upper()

        if choice == "A":
            print("\nSelected: SUMO Simulation")
            return "sumo"

        if choice == "B":
            print("\nSelected: Camera Video Replay")
            return "camera"

        print("Invalid choice. Please enter A or B.")


def prepare_camera_data():
    """Run the detection and CSV preparation scripts for camera mode."""
    member1_dir = ROOT / "member1_vehicle_detection"
    detection_script = member1_dir / "camera_traffic_pipeline.py"
    preparation_script = member1_dir / "prepare_traffic_state.py"

    for script in (detection_script, preparation_script):
        if not script.is_file():
            raise FileNotFoundError(f"Required script not found: {script}")

    print("\nStep 1/2: Processing the four camera videos...")
    subprocess.run(
        [sys.executable, str(detection_script)],
        cwd=str(ROOT),
        check=True,
    )

    print("\nStep 2/2: Preparing traffic-state CSV...")
    subprocess.run(
        [sys.executable, str(preparation_script)],
        cwd=str(ROOT),
        check=True,
    )

    camera_csv = (
        member1_dir / "output" / "traffic_state_by_timestamp.csv"
    )

    if not camera_csv.is_file():
        raise FileNotFoundError(
            f"Prepared camera CSV was not created: {camera_csv}"
        )

    return camera_csv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration-cap", type=int, default=2500,
                        help="Maximum simulated seconds per controller run (default: 2500)")
    parser.add_argument("--seed", type=int, default=42,
                        help="Single seed to run when --seeds is not supplied")
    parser.add_argument("--seeds", type=int, nargs="+", default=None,
                        help="Run each controller for each seed, e.g. --seeds 42 99 123 2026")
    parser.add_argument("--source", choices=("sumo", "camera"), default=None,
                        help="Input source. Defaults to interactive menu if omitted.")
    parser.add_argument("--q-table", type=Path, default=HERE / "q_table.json",
                        help="Path to trained RL Q-table")
    parser.add_argument("--gui", action="store_true", help="Show SUMO GUI")
    args = parser.parse_args()

    seeds = args.seeds if args.seeds else [args.seed]
    source = args.source or choose_source()
    dashboard_url = start_dashboard(open_browser=True)
    print(f"Live dashboard: {dashboard_url}")
    update_dashboard({"status": "Starting controller evaluation"})
    camera_csv = prepare_camera_data() if source == "camera" else None

    net_file, route_file = build_network(seed=seeds[0], duration=args.duration_cap)
    results = []
    total_runs = len(seeds) * 3
    run_number = 0

    for seed in seeds:
        # Rebuild randomized demand once per seed; all three controllers share it.
        net_file, route_file = build_network(seed=seed, duration=args.duration_cap)
        print(f"\n{'=' * 58}\nEvaluating seed {seed}\n{'=' * 58}")
        for mode in ("fixed", "adaptive", "rl"):
            run_number += 1
            print(f"\n[{run_number}/{total_runs}] Running {mode.upper()} controller (seed={seed}, source={source})...")
            result = run_one(
                mode, net_file, route_file,
                duration_cap=args.duration_cap,
                gui=args.gui,
                source=source,
                camera_csv=camera_csv,
                seed=seed,
                q_table_path=args.q_table,
            )
            result["seed"] = seed
            results.append(result)
            for key, value in result.items():
                if key not in ("green_log",):
                    print(f"  {key}: {value}")

    write_outputs(results)
    # Read the controller-average CSV and switch the browser to the final visual comparison.
    summary_path = HERE / "multi_seed_summary.csv"
    with summary_path.open("r", newline="", encoding="utf-8") as f:
        summary_rows = list(csv.DictReader(f))
    update_dashboard({
        "view": "comparison",
        "status": "Comparison complete",
        "controller": "Fixed-Time vs Adaptive vs Q-Learning RL",
        "source": source.upper(),
        "comparison": summary_rows,
        "seeds": seeds,
        "run_count": len(results),
    })
    print("\nMulti-seed evaluation completed.")
    print(f"Final visual comparison is available in the dashboard: {dashboard_url}")
    print(f"Seeds: {', '.join(map(str, seeds))}")
    print(f"Runs performed: {len(results)} (3 controllers × {len(seeds)} seeds)")
    print("Review multi_seed_summary.csv, and check unfinished_expected before comparing performance.")
    if source == "camera":
        print("Camera mode replays recorded data in SUMO; it does not directly control real-world traffic signals.")

    # Keep the dashboard HTTP server alive after comparison results are published.
    # The server runs on a daemon thread, so Python would otherwise exit and the
    # browser would show "page can't be found" after the simulation finishes.
    print("\\nComparison dashboard will remain open at:")
    print(f"  {dashboard_url}")
    try:
        input("Press Enter only when you want to stop the dashboard and exit... ")
    except (EOFError, KeyboardInterrupt):
        pass


if __name__ == "__main__":
    main()
