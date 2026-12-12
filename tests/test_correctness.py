
import pytest

from algorithms.astar import AStar
from algorithms.dstar_lite import DStarLite

from simulation.environment import GridEnvironment
from simulation.robot import Robot
from simulation.simulator import Simulator

from datasets.generator import (
    generate_random_environment
)

from tests.reference_bfs import (
    bfs_shortest_path_cost
)


# -------------------------------------------
# Shared path validation
# -------------------------------------------

def validate_planner_result(
    environment,
    start,
    goal,
    result
):

    reference_cost = bfs_shortest_path_cost(
        environment,
        start,
        goal
    )

    assert result["path_cost"] == reference_cost

    if reference_cost == float("inf"):

        assert result["success"] is False
        assert result["path"] == []

        return

    assert result["success"] is True

    path = result["path"]

    assert path[0] == start
    assert path[-1] == goal

    assert len(path) - 1 == reference_cost

    for current, neighbor in zip(
        path,
        path[1:]
    ):

        assert environment.get_cost(
            current,
            neighbor
        ) == 1


# -------------------------------------------
# TEST 1: Randomized initial planning
# -------------------------------------------

@pytest.mark.parametrize(
    "grid_size",
    [10, 20, 30]
)

@pytest.mark.parametrize(
    "density",
    [0.10, 0.20, 0.30]
)

@pytest.mark.parametrize(
    "seed",
    [42, 43, 44, 45, 46]
)

def test_initial_planning(
    grid_size,
    density,
    seed
):

    start = (0, 0)

    goal = (
        grid_size - 1,
        grid_size - 1
    )

    environment = generate_random_environment(
        rows=grid_size,
        cols=grid_size,
        obstacle_density=density,
        seed=seed,
        start=start,
        goal=goal
    )

    astar = AStar()

    astar_result = astar.plan(
        environment,
        start,
        goal
    )

    validate_planner_result(
        environment,
        start,
        goal,
        astar_result
    )

    dstar = DStarLite(
        planning_map=environment,
        start=start,
        goal=goal
    )

    dstar_result = dstar.plan()

    validate_planner_result(
        environment,
        start,
        goal,
        dstar_result
    )


# -------------------------------------------
# TEST 2: Incremental obstacle repair
# -------------------------------------------

@pytest.mark.parametrize(
    "seed",
    [42, 43, 44, 45, 46]
)

def test_incremental_repair(seed):

    start = (0, 0)
    goal = (19, 19)

    environment = generate_random_environment(
        rows=20,
        cols=20,
        obstacle_density=0.10,
        seed=seed
    )

    planner = DStarLite(
        planning_map=environment,
        start=start,
        goal=goal
    )

    result = planner.plan()

    validate_planner_result(
        environment,
        start,
        goal,
        result
    )

    # Introduce up to 10 successive obstacles
    for _ in range(10):

        if not result["success"]:
            break

        path = result["path"]

        # Protect start and goal
        if len(path) <= 2:
            break

        # Block a cell on the existing path
        obstacle = path[len(path) // 2]

        environment.add_obstacle(obstacle)

        result = planner.plan(
            changed_cells=[obstacle]
        )

        validate_planner_result(
            environment,
            start,
            goal,
            result
        )


# -------------------------------------------
# TEST 3: Moving start position
# -------------------------------------------

@pytest.mark.parametrize(
    "seed",
    [42, 43, 44, 45, 46]
)

def test_moving_start(seed):

    start = (0, 0)
    goal = (19, 19)

    environment = generate_random_environment(
        rows=20,
        cols=20,
        obstacle_density=0.10,
        seed=seed
    )

    planner = DStarLite(
        planning_map=environment,
        start=start,
        goal=goal
    )

    result = planner.plan()

    validate_planner_result(
        environment,
        start,
        goal,
        result
    )

    # Move along the computed path
    while result["success"] and start != goal:

        start = result["path"][1]

        result = planner.plan(
            new_start=start
        )

        validate_planner_result(
            environment,
            start,
            goal,
            result
        )


# -------------------------------------------
# TEST 4: Autonomous navigation
# -------------------------------------------

@pytest.mark.parametrize(
    "algorithm",
    ["Repeated A*", "D* Lite"]
)

@pytest.mark.parametrize(
    "seed",
    [42, 43, 44, 45, 46]
)

@pytest.mark.parametrize(
    "density",
    [0.10, 0.20, 0.30]
)

def test_autonomous_navigation(
    algorithm,
    seed,
    density
):

    start = (0, 0)
    goal = (19, 19)

    environment = generate_random_environment(
        rows=20,
        cols=20,
        obstacle_density=density,
        seed=seed
    )

    robot = Robot(
        environment=environment,
        start=start,
        goal=goal,
        sensing_radius=1
    )

    simulator = Simulator(
        robot,
        max_steps=10000
    )

    if algorithm == "Repeated A*":

        result = simulator.run_repeated_astar(
            verbose=False
        )

    else:

        result = simulator.run_dstar_lite(
            verbose=False
        )

    path = result["path"]

    # Validate actual movement
    assert path[0] == start

    assert result["path_cost"] == len(path) - 1

    assert result["steps"] == len(path) - 1

    for current, neighbor in zip(
        path,
        path[1:]
    ):

        assert environment.get_cost(
            current,
            neighbor
        ) == 1

    # Determine ground-truth reachability
    optimal_cost = bfs_shortest_path_cost(
        environment,
        start,
        goal
    )

    if optimal_cost != float("inf"):

        assert result["success"] is True

        assert path[-1] == goal

        assert result["path_cost"] >= optimal_cost

    else:

        assert result["success"] is False

        assert (
            result["termination_reason"]
            == "No feasible path"
        )


# -------------------------------------------
# TEST 5: Start equals goal
# -------------------------------------------

def test_start_equals_goal():

    environment = GridEnvironment(
        rows=5,
        cols=5
    )

    start = (2, 2)
    goal = (2, 2)

    astar = AStar()

    astar_result = astar.plan(
        environment,
        start,
        goal
    )

    dstar = DStarLite(
        planning_map=environment,
        start=start,
        goal=goal
    )

    dstar_result = dstar.plan()

    validate_planner_result(
        environment,
        start,
        goal,
        astar_result
    )

    validate_planner_result(
        environment,
        start,
        goal,
        dstar_result
    )


# -------------------------------------------
# TEST 6: Unreachable goal
# -------------------------------------------

def test_unreachable_goal():

    environment = GridEnvironment(
        rows=3,
        cols=3,
        obstacles=[
            (1, 0),
            (1, 1),
            (1, 2)
        ]
    )

    start = (0, 0)
    goal = (2, 2)

    astar = AStar()

    astar_result = astar.plan(
        environment,
        start,
        goal
    )

    dstar = DStarLite(
        planning_map=environment,
        start=start,
        goal=goal
    )

    dstar_result = dstar.plan()

    validate_planner_result(
        environment,
        start,
        goal,
        astar_result
    )

    validate_planner_result(
        environment,
        start,
        goal,
        dstar_result
    )
