
import random

from simulation.environment import GridEnvironment


def generate_random_environment(
    rows,
    cols,
    obstacle_density,
    seed=42,
    start=None,
    goal=None
):

    if rows <= 0 or cols <= 0:
        raise ValueError(
            "Grid dimensions must be positive"
        )

    if not 0 <= obstacle_density <= 1:
        raise ValueError(
            "Obstacle density must be between 0 and 1"
        )

    if start is None:
        start = (0, 0)

    if goal is None:
        goal = (rows - 1, cols - 1)

    rng = random.Random(seed)

    # Create an empty environment
    environment = GridEnvironment(
        rows=rows,
        cols=cols
    )

    if not environment.is_valid(start):
        raise ValueError("Invalid start position")

    if not environment.is_valid(goal):
        raise ValueError("Invalid goal position")

    # Protect the start and goal cells
    protected_cells = {start, goal}

    # All possible obstacle positions
    available_cells = [
        (row, col)
        for row in range(rows)
        for col in range(cols)
        if (row, col) not in protected_cells
    ]

    # Calculate the required obstacle count
    obstacle_count = int(
        rows * cols * obstacle_density
    )

    if obstacle_count > len(available_cells):
        raise ValueError(
            "Too many obstacles for available cells"
        )

    # Select unique obstacle positions
    obstacles = rng.sample(
        available_cells,
        obstacle_count
    )

    # Populate the environment
    for obstacle in obstacles:

        environment.add_obstacle(obstacle)

    return environment
