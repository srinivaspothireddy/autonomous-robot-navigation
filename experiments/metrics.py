
import math
import statistics


def calculate_path_quality(
    success,
    traveled_cost,
    optimal_cost
):

    # Path quality is undefined for failed runs
    if not success:

        return None, None

    if math.isinf(optimal_cost):

        return None, None

    # Start equals goal
    if optimal_cost == 0:

        if traveled_cost == 0:
            return 1.0, 0.0

        return None, None

    suboptimality = (
        traveled_cost / optimal_cost
    )

    overhead = (
        (suboptimality - 1) * 100
    )

    return suboptimality, overhead


def summarize_repetitions(results):

    if not results:

        raise ValueError(
            "No experiment results provided"
        )

    # Verify deterministic navigation behavior
    reference = results[0]

    deterministic_metrics = [
        "success",
        "termination_reason",
        "path_cost",
        "planning_calls",
        "replanning_count",
        "expanded_nodes",
        "generated_nodes",
        "discovered_obstacles"
    ]

    for result in results[1:]:

        for metric in deterministic_metrics:

            assert (
                result[metric]
                == reference[metric]
            ), f"Inconsistent metric: {metric}"

        assert (
            result["path"]
            == reference["path"]
        ), "Inconsistent navigation path"

    planning_times = [
        result["planning_time"] * 1000
        for result in results
    ]

    simulation_times = [
        result["simulation_time"] * 1000
        for result in results
    ]

    return {
        "success": reference["success"],

        "termination_reason":
            reference["termination_reason"],

        "path_cost": reference["path_cost"],

        "planning_calls":
            reference["planning_calls"],

        "replanning_count":
            reference["replanning_count"],

        "expanded_nodes":
            reference["expanded_nodes"],

        "generated_nodes":
            reference["generated_nodes"],

        "discovered_obstacles":
            reference["discovered_obstacles"],

        "planning_time_ms":
            statistics.median(planning_times),

        "planning_time_min_ms":
            min(planning_times),

        "planning_time_max_ms":
            max(planning_times),

        "simulation_time_ms":
            statistics.median(simulation_times),

        "repetitions": len(results)
    }