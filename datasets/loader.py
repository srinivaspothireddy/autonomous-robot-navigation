from pathlib import Path
from simulation.environment import GridEnvironment


def load_map(file_path):

    file_path = Path(file_path)

    with file_path.open("r") as file:
        lines = file.read().splitlines()

    # Read map metadata
    map_type = lines[0].split()[1]
    rows = int(lines[1].split()[1])
    cols = int(lines[2].split()[1])

    if lines[3].strip() != "map":
        raise ValueError("Invalid map header")

    map_data = lines[4:]

    # Validate map dimensions
    if len(map_data) != rows:
        raise ValueError("Invalid number of rows")

    environment = GridEnvironment(rows, cols)

    # Convert dataset symbols into grid values
    for row, line in enumerate(map_data):

        if len(line) != cols:
            raise ValueError(f"Invalid width at row {row}")

        for col, symbol in enumerate(line):

            if symbol in ("@", "T", "O", "W"):
                environment.add_obstacle((row, col))

            elif symbol in (".", "G"):
                continue

            else:
                raise ValueError(
                    f"Unsupported terrain symbol: {symbol}"
                )

    return environment


def load_scenarios(file_path):

    file_path = Path(file_path)

    with file_path.open("r") as file:
        lines = file.read().splitlines()

    # Validate scenario file version
    if lines[0].strip() != "version 1":
        raise ValueError("Unsupported scenario version")

    scenarios = []

    # Skip the version header
    for scenario_id, line in enumerate(lines[1:]):

        if not line.strip():
            continue

        fields = line.split()

        if len(fields) != 9:
            raise ValueError(
                f"Invalid scenario: {scenario_id}"
            )

        bucket = int(fields[0])
        map_name = fields[1]

        width = int(fields[2])
        height = int(fields[3])

        start_x = int(fields[4])
        start_y = int(fields[5])

        goal_x = int(fields[6])
        goal_y = int(fields[7])

        reference_cost = float(fields[8])

        # Convert (x, y) to (row, col)
        start = (start_y, start_x)
        goal = (goal_y, goal_x)

        scenario = {
            "scenario_id": scenario_id,
            "bucket": bucket,
            "map_name": map_name,
            "rows": height,
            "cols": width,
            "start": start,
            "goal": goal,
            "reference_cost": reference_cost
        }

        scenarios.append(scenario)

    return scenarios