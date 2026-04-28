def get_sample_missions(scenario: int = 1):
    """Get sample mission data for different scenarios"""

    if scenario == 1:
        # Scenario 1: Conflict detected
        primary_mission = [
            {"x": 0, "y": 0, "z": 0, "time": 0},
            {"x": 10, "y": 10, "z": 5, "time": 10},
            {"x": 20, "y": 20, "z": 10, "time": 20},
        ]

        other_drones = [
            [  # Drone 0 - intersects with primary
                {"x": 2, "y": 2, "z": 1, "time": 2},
                {"x": 12, "y": 12, "z": 6, "time": 12},
            ],
            [  # Drone 1 - safe path
                {"x": 50, "y": 50, "z": 20, "time": 0},
                {"x": 60, "y": 60, "z": 25, "time": 25},
            ],
        ]
        scenario_name = "Conflict Detection Scenario"

    elif scenario == 2:
        # Scenario 2: No conflicts
        primary_mission = [
            {"x": 0, "y": 0, "z": 0, "time": 0},
            {"x": 10, "y": 0, "z": 0, "time": 10},
            {"x": 20, "y": 0, "z": 0, "time": 20},
        ]

        other_drones = [
            [  # Drone 0 - parallel but safe distance
                {"x": 0, "y": 20, "z": 0, "time": 0},
                {"x": 20, "y": 20, "z": 0, "time": 20},
            ],
            [  # Drone 1 - different altitude
                {"x": 0, "y": 0, "z": 50, "time": 5},
                {"x": 20, "y": 0, "z": 50, "time": 25},
            ],
        ]
        scenario_name = "No Conflict Scenario"

    elif scenario == 3:
        # Scenario 3: Multiple conflicts
        primary_mission = [
            {"x": 0, "y": 0, "z": 10, "time": 0},
            {"x": 20, "y": 20, "z": 10, "time": 20},
            {"x": 40, "y": 40, "z": 10, "time": 40},
        ]

        other_drones = [
            [  # Drone 0 - early conflict
                {"x": 1, "y": 1, "z": 10, "time": 1},
                {"x": 5, "y": 5, "z": 10, "time": 5},
            ],
            [  # Drone 1 - mid conflict
                {"x": 18, "y": 22, "z": 12, "time": 18},
                {"x": 22, "y": 18, "z": 8, "time": 22},
            ],
            [  # Drone 2 - late conflict
                {"x": 38, "y": 38, "z": 10, "time": 38},
                {"x": 42, "y": 42, "z": 10, "time": 42},
            ],
        ]
        scenario_name = "Multiple Conflicts Scenario"

    else:
        raise ValueError(f"Unknown scenario: {scenario}. Use 1, 2, or 3.")

    return primary_mission, other_drones, scenario_name


# For backward compatibility
primary_mission, other_drones, _ = get_sample_missions(1)
