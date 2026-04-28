import argparse
import json
from pathlib import Path

from conflict_checker import DroneModel, UAVDeconflictionSystem
from geofence import load_geojson_zones
from mavlink_replay import load_mavlink_log
from sample_data import get_sample_missions
from visualization import create_visualization


def _print_status(result):
    print(f"\nStatus: {result['status'].upper()}")
    print(
        f"Algorithm: {result['summary']['algorithm']} "
        f"(index: {result['summary']['spatial_index']}, "
        f"input: {result['summary']['input_format']})"
    )

    if result["conflicts"]:
        print(f"Conflicts detected: {len(result['conflicts'])}")
        for i, c in enumerate(result["conflicts"][:5], 1):
            loc = c["location"]
            print(
                f"  {i}. {c['conflict_with']} at "
                f"({loc[0]:.2f}, {loc[1]:.2f}, {loc[2]:.2f}) "
                f"t={c['time']}s | min_dist={c['min_distance']}m | "
                f"P={c['probability']} | {c['severity']}"
            )

    if result.get("geofence_violations"):
        print(f"\nGeofence violations: {len(result['geofence_violations'])}")
        for v in result["geofence_violations"][:5]:
            if "error" in v:
                print(f"  - error: {v['error']}")
                continue
            print(f"  - {v['zone_name']} ({v['severity']}): t=[{v['t_enter']}, {v['t_exit']}]s")

    feas = result.get("feasibility", {})
    if not feas.get("feasible", True):
        print("\nKinematic feasibility issues:")
        for it in feas["issues"][:5]:
            print(f"  - {it}")


def main():
    parser = argparse.ArgumentParser(description="UAV Conflict Detection System")
    parser.add_argument("--scenario", type=int, default=1, help="Built-in scenario index (1-3)")
    parser.add_argument(
        "--mavlink-log",
        type=str,
        default=None,
        help="Path to a .tlog/.bin/.log file to use as the "
        "primary mission instead of a built-in scenario",
    )
    parser.add_argument(
        "--no-fly-zones", type=str, default=None, help="Optional GeoJSON file of no-fly zones"
    )
    parser.add_argument("--visualize", action="store_true", help="Generate visualization PNGs")
    parser.add_argument("--safety-radius", type=float, default=5.0)
    parser.add_argument(
        "--max-speed",
        type=float,
        default=100.0,
        help="Drone max speed (m/s) used for kinematic check",
    )
    args = parser.parse_args()

    # Optional NFZ loading
    zones = []
    if args.no_fly_zones:
        zones = load_geojson_zones(args.no_fly_zones)
        print(f"Loaded {len(zones)} no-fly zones from {args.no_fly_zones}")

    system = UAVDeconflictionSystem(
        safety_radius=args.safety_radius,
        time_tolerance=2.0,
        drone_model=DroneModel(max_speed_mps=args.max_speed),
        no_fly_zones=zones,
    )

    # Mission source: MAVLink log OR built-in scenario
    if args.mavlink_log:
        primary_mission = load_mavlink_log(args.mavlink_log, sample_hz=1.0, max_waypoints=300)
        other_drones = []
        scenario_name = f"MAVLink replay: {Path(args.mavlink_log).name}"
        print(f"Loaded {len(primary_mission)} waypoints from {args.mavlink_log}")
    else:
        primary_mission, other_drones, scenario_name = get_sample_missions(args.scenario)

    print(f"\n=== {scenario_name} ===")
    print(f"Primary mission: {len(primary_mission)} waypoints")
    print(f"Other drones: {len(other_drones)} active flights")

    result = system.check_conflicts(primary_mission, other_drones)
    _print_status(result)

    if args.visualize and not args.mavlink_log:
        # Visualization currently expects ENU x/y/z waypoints; skip when
        # the mission is in WGS84 (MAVLink) until we add a map renderer.
        print("\nGenerating visualization...")
        create_visualization(primary_mission, other_drones, result["conflicts"], scenario_name)
        print("Visualization saved.")

    out_name = (
        f"results_mavlink_{Path(args.mavlink_log).stem}.json"
        if args.mavlink_log
        else f"results_scenario_{args.scenario}.json"
    )
    with open(out_name, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    print(f"\nResult written to {out_name}")
    return result


if __name__ == "__main__":
    main()
