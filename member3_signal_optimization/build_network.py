"""Build a four-arm SUMO intersection with turning demand and emergency vehicles."""
from pathlib import Path
import os
import shutil
import subprocess
import random

HERE = Path(__file__).resolve().parent


def find_sumo_binary(name: str) -> str:
    found = shutil.which(name)
    if found:
        return found
    home = os.environ.get("SUMO_HOME")
    if home:
        for candidate in (Path(home) / "bin" / name, Path(home) / "bin" / f"{name}.exe"):
            if candidate.exists():
                return str(candidate)
    raise FileNotFoundError(
        f"Could not find {name}. Install SUMO and add its bin folder to PATH, or set SUMO_HOME."
    )



def write_routes(path: Path, seed: int = 42, duration: int = 1800) -> None:
    """Generate randomized, reproducible traffic demand for a SUMO seed.

    The same seed produces the same demand file, allowing fair controller
    comparisons. Different seeds create different arrival times, movements,
    directions and emergency-vehicle departures.
    """
    rng = random.Random(seed)
    approaches = {
        "N": {"right": "inN outW", "straight": "inN outS", "left": "inN outE"},
        "S": {"right": "inS outE", "straight": "inS outN", "left": "inS outW"},
        "E": {"right": "inE outN", "straight": "inE outW", "left": "inE outS"},
        "W": {"right": "inW outS", "straight": "inW outE", "left": "inW outN"},
    }
    shares = (("straight", 0.60), ("left", 0.20), ("right", 0.20))
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        "<routes>",
        '    <vType id="car" vClass="passenger" accel="2.6" decel="4.5" sigma="0.5" length="5" minGap="2.5" maxSpeed="13.89" speedFactor="1.0"/>',
        '    <vType id="emergency" vClass="emergency" accel="3.0" decel="6.0" sigma="0.2" length="5.5" minGap="2.5" maxSpeed="16.67" speedFactor="1.0"/>',
    ]

    # Define every route before individual trips.
    for approach, movements in approaches.items():
        for movement, edges in movements.items():
            lines.append(f'    <route id="r_{approach}_{movement}" edges="{edges}"/>')

    # Generate a variable number of vehicles in 5-minute demand windows.
    # Randomized direction rates permit changing/uneven demand over time.
    vehicle_events = []
    vehicle_counter = 0
    window = 300
    for window_start in range(0, duration, window):
        window_end = min(duration, window_start + window)
        # Each direction receives a randomized demand profile, in vehicles/hour.
        rates = {
            approach: rng.randint(220, 760)
            for approach in ("N", "S", "E", "W")
        }
        for approach, rate in rates.items():
            expected_count = rate * (window_end - window_start) / 3600.0
            count = int(expected_count)
            if rng.random() < (expected_count - count):
                count += 1
            times = sorted(
                rng.uniform(window_start, max(window_start + 0.01, window_end - 0.01))
                for _ in range(count)
            )
            movement_names = [name for name, _ in shares]
            movement_weights = [weight for _, weight in shares]
            for depart in times:
                movement = rng.choices(movement_names, weights=movement_weights, k=1)[0]
                vehicle_counter += 1
                vehicle_events.append((
                    depart, 0,
                    f'    <vehicle id="car_{vehicle_counter:05d}" type="car" '
                    f'route="r_{approach}_{movement}" depart="{depart:.2f}" '
                    f'departLane="best" departSpeed="max"/>'
                ))

    # Ensure several emergency vehicles are present even in a short GUI demo.
    # Their arrival times and approaches are deterministic so the visual alert
    # can be demonstrated; ordinary traffic remains randomized by seed.
    emergency_schedule = [
        (30.0, "N", "straight"),
        (300.0, "E", "straight"),
        (600.0, "S", "left"),
        (900.0, "W", "right"),
    ]
    for index, (depart, approach, movement) in enumerate(emergency_schedule, start=1):
        if depart >= duration - 5:
            continue
        emergency_id = f"emergency_{index:02d}_{approach}"
        vehicle_events.append((
            depart, 1,
            f'    <vehicle id="{emergency_id}" type="emergency" '
            f'route="r_{approach}_{movement}" depart="{depart:.2f}" '
            f'departLane="best" departSpeed="max"/> '
        ))

    for depart, _, line in sorted(vehicle_events, key=lambda item: (item[0], item[1])):
        lines.append(f'    <!-- Randomized departure at {depart:.2f}s -->')
        lines.append(line)

    lines.append("</routes>")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def build_network(seed: int = 42, duration: int = 1800):
    netconvert = find_sumo_binary("netconvert")
    net = HERE / "four_way.net.xml"
    routes = HERE / "traffic_demand.rou.xml"
    command = [
        netconvert,
        "--node-files", str(HERE / "nodes.nod.xml"),
        "--edge-files", str(HERE / "edges.edg.xml"),
        "--output-file", str(net),
        "--no-turnarounds", "true",
        "--junctions.corner-detail", "5",
        "--geometry.remove", "true",
        "--tls.guess", "false",
    ]
    print("Building four-way signalized intersection...")
    subprocess.run(command, check=True)
    write_routes(routes, seed=seed, duration=duration)
    print(f"Network: {net}\nDemand:  {routes}\nTraffic seed: {seed}, duration: {duration}s")
    return net, routes


if __name__ == "__main__":
    build_network()
