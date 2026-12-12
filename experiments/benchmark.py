
import time
import math
from pathlib import Path

import pandas as pd
import numpy as np

from simulation.environment import GridEnvironment
from simulation.robot import Robot
from simulation.simulator import Simulator
from datasets.loader import load_map, load_scenarios

from datasets.generator import (
    generate_random_environment
)

from tests.reference_bfs import (
    bfs_shortest_path_cost
)

from experiments.metrics import (
    calculate_path_quality,
    summarize_repetitions
)


ALGORITHMS = [
    "Repeated A*",
    "D* Lite",
    "Adaptive A*"
]


# -------------------------------------------
# Run one navigation experiment
# -------------------------------------------

def run_navigation(
    algorithm,
    ground_truth,
    start,
    goal,
    sensing_radius=1
):

    # Create a fresh copy of the environment
    environment = GridEnvironment(
        rows=ground_truth.rows,
        cols=ground_truth.cols
    )

    environment.grid = ground_truth.grid.copy()

    # Create a fresh robot
    robot = Robot(
        environment=environment,
        start=start,
        goal=goal,
        sensing_radius=sensing_radius
    )

    # Generous limit for static navigation
    cell_count = (
        environment.rows
        * environment.cols
    )

    simulator = Simulator(
        robot,
        max_steps=cell_count ** 2
    )

    if algorithm == "Repeated A*":

        result = simulator.run_repeated_astar(
            verbose=False
        )

    elif algorithm == "D* Lite":

        result = simulator.run_dstar_lite(
            verbose=False
        )

    elif algorithm == "Adaptive A*":

        result = simulator.run_adaptive_astar(
            verbose=False
        )

    else:

        raise ValueError(
            f"Unknown algorithm: {algorithm}"
        )

    return result


# -------------------------------------------
# Validate actual navigation
# -------------------------------------------

def validate_navigation(
    environment,
    start,
    goal,
    result,
    optimal_cost
):

    path = result["path"]

    assert path[0] == start

    assert (
        result["path_cost"]
        == len(path) - 1
    )

    assert (
        result["steps"]
        == len(path) - 1
    )

    # Check every movement
    for current, neighbor in zip(
        path,
        path[1:]
    ):

        assert environment.get_cost(
            current,
            neighbor
        ) == 1, "Invalid robot movement"

    if result["success"]:

        assert path[-1] == goal

        assert not math.isinf(optimal_cost)

        assert (
            result["path_cost"]
            >= optimal_cost
        )

    elif math.isinf(optimal_cost):

        assert (
            result["termination_reason"]
            == "No feasible path"
        )

    else:

        raise AssertionError(
            "Robot failed on a reachable map: "
            + result["termination_reason"]
        )


# -------------------------------------------
# Benchmark one map
# -------------------------------------------

def benchmark_environment(
    environment,
    start,
    goal,
    sensing_radius=1,
    repetitions=3
):

    if repetitions < 1:

        raise ValueError(
            "Repetitions must be positive"
        )

    # Offline ground-truth optimal path cost
    optimal_cost = bfs_shortest_path_cost(
        environment,
        start,
        goal
    )

    reachable = not math.isinf(
        optimal_cost
    )

    all_results = {
        algorithm: []
        for algorithm in ALGORITHMS
    }

    # Rotate algorithm execution order
    for repetition in range(repetitions):

        offset = repetition % len(ALGORITHMS)

        execution_order = (
                ALGORITHMS[offset:]
                + ALGORITHMS[:offset]
        )

        for algorithm in execution_order:

            result = run_navigation(
                algorithm=algorithm,
                ground_truth=environment,
                start=start,
                goal=goal,
                sensing_radius=sensing_radius
            )

            validate_navigation(
                environment,
                start,
                goal,
                result,
                optimal_cost
            )

            all_results[algorithm].append(
                result
            )

    # Aggregate repeated executions
    records = []

    for algorithm in ALGORITHMS:

        summary = summarize_repetitions(
            all_results[algorithm]
        )

        suboptimality, overhead = (
            calculate_path_quality(
                success=summary["success"],
                traveled_cost=summary["path_cost"],
                optimal_cost=optimal_cost
            )
        )

        record = {
            "algorithm": algorithm,

            "rows": environment.rows,

            "cols": environment.cols,

            "total_cells":
                environment.rows
                * environment.cols,

            "sensing_radius": sensing_radius,

            "reachable": reachable,

            "optimal_path_cost": (
                optimal_cost
                if reachable
                else None
            ),

            "path_suboptimality":
                suboptimality,

            "path_overhead_pct":
                overhead
        }

        record.update(summary)

        records.append(record)

    return records


# -------------------------------------------
# Run scalability experiments
# -------------------------------------------

def run_scalability_benchmark(
    grid_sizes=(10, 25, 50, 100),
    densities=(0.10, 0.20, 0.30),
    seeds=(42, 43, 44, 45, 46),
    sensing_radius=1,
    repetitions=3
):

    benchmark_start = time.perf_counter()

    records = []

    total_maps = (
        len(grid_sizes)
        * len(densities)
        * len(seeds)
    )

    completed_maps = 0

    for grid_size in grid_sizes:

        for density in densities:

            for seed in seeds:

                start = (0, 0)

                goal = (
                    grid_size - 1,
                    grid_size - 1
                )

                environment = (
                    generate_random_environment(
                        rows=grid_size,
                        cols=grid_size,
                        obstacle_density=density,
                        seed=seed,
                        start=start,
                        goal=goal
                    )
                )

                map_id = (
                    f"random_{grid_size}x{grid_size}"
                    f"_density_{int(density * 100)}"
                    f"_seed_{seed}"
                )

                print(
                    f"\n[{completed_maps + 1}"
                    f"/{total_maps}] {map_id}"
                )

                map_records = benchmark_environment(
                    environment=environment,
                    start=start,
                    goal=goal,
                    sensing_radius=sensing_radius,
                    repetitions=repetitions
                )

                for record in map_records:

                    record["map_id"] = map_id

                    record["obstacle_density"] = (
                        density
                    )

                    record["seed"] = seed

                    record["map_type"] = "random"

                    records.append(record)

                    print(
                        f'  {record["algorithm"]:12}'
                        f' | Success: '
                        f'{str(record["success"]):5}'
                        f' | Expansions: '
                        f'{record["expanded_nodes"]:8}'
                        f' | Replans: '
                        f'{record["replanning_count"]:4}'
                        f' | Time: '
                        f'{record["planning_time_ms"]:.4f} ms'
                    )

                completed_maps += 1

    dataframe = pd.DataFrame(records)

    total_time = (
        time.perf_counter() - benchmark_start
    )

    print("\nBenchmark completed.")

    print("Unique maps:", completed_maps)

    print("Result records:", len(dataframe))

    print(
        "Navigation executions:",
        len(dataframe) * repetitions
    )

    print(
        "Benchmark execution time:",
        f"{total_time:.2f} seconds"
    )

    return dataframe


# -------------------------------------------
# Save experimental results
# -------------------------------------------

def save_results(dataframe, filename):

    project_root = (
        Path(__file__).resolve().parents[1]
    )

    output_directory = (
        project_root
        / "results"
        / "metrics"
    )

    output_directory.mkdir(
        parents=True,
        exist_ok=True
    )

    output_path = (
        output_directory / filename
    )

    dataframe.to_csv(
        output_path,
        index=False
    )

    print(
        "\nResults saved to:",
        output_path
    )

    return output_path



# -------------------------------------------
# Run sensing radius experiments
# -------------------------------------------

def run_sensing_benchmark(
    grid_sizes=(25, 50, 100),
    densities=(0.10, 0.20, 0.30),
    seeds=(42, 43, 44, 45, 46),
    sensing_radii=(1, 2, 3),
    repetitions=3
):

    benchmark_start = time.perf_counter()

    dataframes = []

    for radius in sensing_radii:

        print("\n" + "#" * 70)

        print(
            f"SENSING RADIUS EXPERIMENT: R = {radius}"
        )

        print("#" * 70)

        dataframe = run_scalability_benchmark(
            grid_sizes=grid_sizes,
            densities=densities,
            seeds=seeds,
            sensing_radius=radius,
            repetitions=repetitions
        )

        dataframes.append(dataframe)

    # Combine all sensing radius experiments
    combined_results = pd.concat(
        dataframes,
        ignore_index=True
    )

    total_time = (
        time.perf_counter() - benchmark_start
    )

    print("\n" + "=" * 70)

    print("SENSING BENCHMARK COMPLETED")

    print("=" * 70)

    print(
        "Unique maps:",
        combined_results["map_id"].nunique()
    )

    print(
        "Sensing radii:",
        list(sensing_radii)
    )

    print(
        "Result records:",
        len(combined_results)
    )

    print(
        "Navigation executions:",
        len(combined_results) * repetitions
    )

    print(
        "Total execution time:",
        f"{total_time:.2f} seconds"
    )

    return combined_results


def run_external_random_benchmark(
        densities=(10, 20, 30),
        map_ids=(0, 1, 2),
        buckets=(10, 25, 50, 75, 100),
        sensing_radius=1,
        repetitions=3):

    project_root = Path(__file__).resolve().parents[1]

    dataset_root = (
        project_root / "datasets" / "maps" / "random"
    )

    map_directory = dataset_root / "random-map"
    scenario_directory = dataset_root / "random-scen"

    records = []

    total_problems = (
        len(densities) *
        len(map_ids) *
        len(buckets)
    )

    completed = 0

    benchmark_start = time.perf_counter()

    # Iterate through obstacle densities
    for density in densities:

        # Iterate through map instances
        for map_index in map_ids:

            map_name = (
                f"random512-{density}-{map_index}.map"
            )

            map_path = map_directory / map_name

            scenario_path = (
                scenario_directory / f"{map_name}.scen"
            )

            # Validate file availability
            if not map_path.is_file():
                raise FileNotFoundError(map_path)

            if not scenario_path.is_file():
                raise FileNotFoundError(scenario_path)

            # Load external map and scenarios
            environment = load_map(map_path)

            scenarios = load_scenarios(scenario_path)

            # Calculate actual obstacle density
            blocked_cells = int(
                np.count_nonzero(
                    environment.grid ==
                    GridEnvironment.BLOCKED
                )
            )

            total_cells = (
                environment.rows * environment.cols
            )

            actual_density = blocked_cells / total_cells

            # Select scenarios across difficulty buckets
            selected_scenarios = []

            for bucket in buckets:

                candidates = [
                    scenario
                    for scenario in scenarios
                    if scenario["bucket"] == bucket
                ]

                if not candidates:
                    raise ValueError(
                        f"Bucket {bucket} unavailable "
                        f"for {map_name}"
                    )

                # Deterministic scenario selection
                selected_scenarios.append(candidates[0])

            # Execute selected navigation problems
            for scenario in selected_scenarios:

                start = scenario["start"]
                goal = scenario["goal"]

                # Validate scenario metadata
                assert scenario["map_name"] == map_name

                assert scenario["rows"] == environment.rows
                assert scenario["cols"] == environment.cols

                assert environment.is_free(start)
                assert environment.is_free(goal)

                completed += 1

                print(
                    f"\n[{completed}/{total_problems}] "
                    f"{map_name} | "
                    f"Bucket: {scenario['bucket']}"
                )

                print(f"Start: {start}, Goal: {goal}")

                # Execute all three algorithms
                results = benchmark_environment(
                    environment=environment,
                    start=start,
                    goal=goal,
                    sensing_radius=sensing_radius,
                    repetitions=repetitions
                )

                # Unique navigation problem identifier
                problem_id = (
                    f"{map_name}_"
                    f"scenario_{scenario['scenario_id']}"
                )

                for result in results:

                    result.update({
                        "dataset": "Moving AI Lab",
                        "map_type": "random",
                        "map_id": problem_id,
                        "map_name": map_name,
                        "map_index": map_index,
                        "scenario_id": scenario["scenario_id"],
                        "bucket": scenario["bucket"],
                        "obstacle_density": density / 100,
                        "actual_obstacle_density": actual_density,
                        "blocked_cells": blocked_cells,
                        "start": start,
                        "goal": goal,
                        "octile_reference_cost":
                            scenario["reference_cost"]
                    })

                    records.append(result)

                    print(
                        f"  {result['algorithm']} | "
                        f"Success: {result['success']} | "
                        f"Cost: {result['path_cost']} | "
                        f"Expansions: "
                        f"{result['expanded_nodes']} | "
                        f"Planning: "
                        f"{result['planning_time_ms']:.4f} ms"
                    )

    elapsed = time.perf_counter() - benchmark_start

    print("\n" + "=" * 60)
    print("External Random Benchmark Completed")
    print("=" * 60)

    print("Navigation problems:", completed)
    print("Result records:", len(records))
    print("Total executions:", len(records) * repetitions)
    print(f"Benchmark runtime: {elapsed:.2f} seconds")

    return pd.DataFrame(records)