
import pytest

from algorithms.astar import AStar
from algorithms.adaptive_astar import AdaptiveAStar

from simulation.environment import GridEnvironment
from simulation.robot import Robot
from simulation.simulator import Simulator

from datasets.generator import (
    generate_random_environment
)

from tests.reference_bfs import (
    bfs_shortest_path_cost
)

from tests.test_correctness import (
    validate_planner_result
)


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
def test_adaptive_initial_planning(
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

    planner = AdaptiveAStar()

    result = planner.plan(
        environment,
        start,
        goal
    )

    validate_planner_result(
        environment,
        start,
        goal,
        result
    )

    # Compare first search against standard A*
    astar = AStar()

    astar_result = astar.plan(
        environment,
        start,
        goal
    )

    assert result["success"] == astar_result["success"]

    assert result["path_cost"] == astar_result["path_cost"]

    assert result["path"] == astar_result["path"]

    assert (
        result["expanded_nodes"]
        == astar_result["expanded_nodes"]
    )

    assert (
        result["generated_nodes"]
        == astar_result["generated_nodes"]
    )


# -------------------------------------------
# TEST 2: Incremental obstacle discovery
# -------------------------------------------

@pytest.mark.parametrize(
    "seed",
    [42, 43, 44, 45, 46]
)
def test_adaptive_incremental_replanning(seed):

    start = (0, 0)
    goal = (19, 19)

    environment = generate_random_environment(
        rows=20,
        cols=20,
        obstacle_density=0.10,
        seed=seed
    )

    planner = AdaptiveAStar()

    result = planner.plan(
        environment,
        start,
        goal
    )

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

        if len(path) <= 2:
            break

        obstacle = path[len(path) // 2]

        previous_cache = planner.heuristic_cache.copy()

        environment.add_obstacle(obstacle)

        result = planner.plan(
            environment,
            start,
            goal
        )

        validate_planner_result(
            environment,
            start,
            goal,
            result
        )

        # Learned heuristics must not decrease
        for state, old_h in previous_cache.items():

            assert state in planner.heuristic_cache

            assert (
                planner.heuristic_cache[state] >= old_h
            )


# -------------------------------------------
# TEST 3: Moving start position
# -------------------------------------------

@pytest.mark.parametrize(
    "seed",
    [42, 43, 44, 45, 46]
)
def test_adaptive_moving_start(seed):

    start = (0, 0)
    goal = (19, 19)

    environment = generate_random_environment(
        rows=20,
        cols=20,
        obstacle_density=0.10,
        seed=seed
    )

    planner = AdaptiveAStar()

    result = planner.plan(
        environment,
        start,
        goal
    )

    validate_planner_result(
        environment,
        start,
        goal,
        result
    )

    while result["success"] and start != goal:

        start = result["path"][1]

        result = planner.plan(
            environment,
            start,
            goal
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
    "seed",
    [42, 43, 44, 45, 46]
)
@pytest.mark.parametrize(
    "density",
    [0.10, 0.20, 0.30]
)
def test_adaptive_autonomous_navigation(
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

    result = simulator.run_adaptive_astar(
        verbose=False
    )

    path = result["path"]

    assert result["algorithm"] == "Adaptive A*"

    assert path[0] == start

    assert result["path_cost"] == len(path) - 1

    assert result["steps"] == len(path) - 1

    assert result["replanning_count"] == max(
        0,
        result["planning_calls"] - 1
    )

    assert len(result["planning_history"]) == (
        result["planning_calls"]
    )

    # Validate actual robot movement
    for current, neighbor in zip(
        path,
        path[1:]
    ):

        assert environment.get_cost(
            current,
            neighbor
        ) == 1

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

    # Verify heuristic cache persists
    cache_sizes = [
        event["heuristic_cache_size"]
        for event in result["planning_history"]
    ]

    assert cache_sizes == sorted(cache_sizes)


# -------------------------------------------
# TEST 5: Start equals goal
# -------------------------------------------

def test_adaptive_start_equals_goal():

    environment = GridEnvironment(
        rows=5,
        cols=5
    )

    start = (2, 2)
    goal = (2, 2)

    planner = AdaptiveAStar()

    result = planner.plan(
        environment,
        start,
        goal
    )

    validate_planner_result(
        environment,
        start,
        goal,
        result
    )

    assert result["expanded_nodes"] == 0

    assert result["path_cost"] == 0

    assert planner.heuristic_cache == {}


# -------------------------------------------
# TEST 6: Unreachable goal
# -------------------------------------------

def test_adaptive_unreachable_goal():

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

    planner = AdaptiveAStar()

    result = planner.plan(
        environment,
        start,
        goal
    )

    validate_planner_result(
        environment,
        start,
        goal,
        result
    )

    assert planner.heuristic_cache == {}


# -------------------------------------------
# TEST 7: Heuristic learning
# -------------------------------------------

def test_adaptive_heuristic_learning():

    environment = GridEnvironment(
        rows=5,
        cols=5,
        obstacles=[
            (0, 2),
            (1, 2),
            (2, 2),
            (3, 2)
        ]
    )

    start = (0, 0)
    goal = (0, 4)

    planner = AdaptiveAStar()

    initial_h = planner.heuristic(
        start,
        goal
    )

    assert initial_h == 4

    result = planner.plan(
        environment,
        start,
        goal
    )

    validate_planner_result(
        environment,
        start,
        goal,
        result
    )

    assert result["path_cost"] == 12

    assert planner.heuristic_cache[start] == 12

    assert planner.heuristic(start, goal) == 12

    assert len(planner.heuristic_cache) == (
        result["expanded_nodes"]
    )

    assert planner.heuristic(goal, goal) == 0

    # Validate admissibility and consistency
    for state, learned_h in planner.heuristic_cache.items():

        true_cost = bfs_shortest_path_cost(
            environment,
            state,
            goal
        )

        assert learned_h <= true_cost

        assert learned_h >= AStar().heuristic(
            state,
            goal
        )

        for neighbor in environment.get_neighbors(state):

            assert learned_h <= (
                environment.get_cost(state, neighbor)
                + planner.heuristic(neighbor, goal)
            )


# -------------------------------------------
# TEST 8: Heuristic persistence
# -------------------------------------------

def test_adaptive_heuristic_persistence():

    environment = GridEnvironment(
        rows=5,
        cols=5,
        obstacles=[
            (0, 2),
            (1, 2),
            (2, 2),
            (3, 2)
        ]
    )

    start = (0, 0)
    goal = (0, 4)

    planner = AdaptiveAStar()

    first_result = planner.plan(
        environment,
        start,
        goal
    )

    assert first_result["success"] is True

    previous_cache = planner.heuristic_cache.copy()

    assert len(previous_cache) > 0

    new_start = first_result["path"][1]

    second_result = planner.plan(
        environment,
        new_start,
        goal
    )

    validate_planner_result(
        environment,
        new_start,
        goal,
        second_result
    )

    for state, old_h in previous_cache.items():

        assert state in planner.heuristic_cache

        assert (
            planner.heuristic_cache[state] >= old_h
        )


# -------------------------------------------
# TEST 9: Goal change
# -------------------------------------------

def test_adaptive_goal_change():

    environment = GridEnvironment(
        rows=5,
        cols=5,
        obstacles=[
            (0, 2),
            (1, 2),
            (2, 2),
            (3, 2)
        ]
    )

    start = (0, 0)
    first_goal = (0, 4)
    second_goal = (0, 1)

    planner = AdaptiveAStar()

    first_result = planner.plan(
        environment,
        start,
        first_goal
    )

    assert first_result["success"] is True

    assert planner.heuristic_cache[start] == 12

    second_result = planner.plan(
        environment,
        start,
        second_goal
    )

    validate_planner_result(
        environment,
        start,
        second_goal,
        second_result
    )

    assert planner.goal == second_goal

    assert second_result["path_cost"] == 1

    assert planner.heuristic_cache[start] == 1

    assert len(planner.heuristic_cache) == 1


# -------------------------------------------
# TEST 10: Failed search preserves cache
# -------------------------------------------

def test_adaptive_failed_search_preserves_cache():

    environment = GridEnvironment(
        rows=5,
        cols=5,
        obstacles=[
            (0, 2),
            (1, 2),
            (2, 2),
            (3, 2)
        ]
    )

    start = (0, 0)
    goal = (0, 4)

    planner = AdaptiveAStar()

    first_result = planner.plan(
        environment,
        start,
        goal
    )

    assert first_result["success"] is True

    previous_cache = planner.heuristic_cache.copy()

    # Block the only remaining passage
    environment.add_obstacle((4, 2))

    second_result = planner.plan(
        environment,
        start,
        goal
    )

    validate_planner_result(
        environment,
        start,
        goal,
        second_result
    )

    assert second_result["success"] is False

    assert planner.heuristic_cache == previous_cache


# -------------------------------------------
# TEST 11: Explicit heuristic cache reset
# -------------------------------------------

def test_adaptive_cache_reset():

    environment = GridEnvironment(
        rows=5,
        cols=5
    )

    start = (0, 0)
    goal = (4, 4)

    planner = AdaptiveAStar()

    result = planner.plan(
        environment,
        start,
        goal
    )

    assert result["success"] is True

    assert len(planner.heuristic_cache) > 0

    planner.reset()

    assert planner.heuristic_cache == {}

    assert planner.goal is None

    assert planner.heuristic(start, goal) == 8
