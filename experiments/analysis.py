
import pandas as pd
import numpy as np

BASELINE_ALGORITHM = "Repeated A*"

COMPARISON_ALGORITHMS = [
    "D* Lite",
    "Adaptive A*"
]

def summarize_results(dataframe):

    # Analyze successful navigation separately
    successful = dataframe[
        dataframe["success"] == True
    ].copy()

    summary = successful.groupby(
        [
            "rows",
            "cols",
            "obstacle_density",
            "algorithm"
        ],
        as_index=False
    ).agg(
        successful_maps=("success", "size"),

        mean_expanded_nodes=(
            "expanded_nodes", "mean"
        ),

        mean_generated_nodes=(
            "generated_nodes", "mean"
        ),

        mean_planning_time_ms=(
            "planning_time_ms", "mean"
        ),

        mean_simulation_time_ms=(
            "simulation_time_ms", "mean"
        ),

        mean_replanning_count=(
            "replanning_count", "mean"
        ),

        mean_path_cost=(
            "path_cost", "mean"
        ),

        mean_path_suboptimality=(
            "path_suboptimality", "mean"
        ),

        mean_path_overhead_pct=(
            "path_overhead_pct", "mean"
        )
    )

    return summary


def summarize_reliability(dataframe):

    summary = dataframe.groupby(
        [
            "rows",
            "cols",
            "obstacle_density",
            "algorithm"
        ],
        as_index=False
    ).agg(
        total_maps=("success", "size"),

        successful_maps=("success", "sum"),

        reachable_maps=("reachable", "sum")
    )

    summary["success_rate_pct"] = (
        summary["successful_maps"]
        / summary["total_maps"]
        * 100
    )

    # Validated runs cannot succeed
    # on unreachable maps
    summary["reachable_success_rate_pct"] = (
        summary["successful_maps"]
        / summary["reachable_maps"].replace(
            0, float("nan")
        )
        * 100
    )

    return summary


def compare_algorithms(dataframe):

    baseline = dataframe[
        dataframe["algorithm"] == BASELINE_ALGORITHM
    ].copy()

    comparisons = []

    for algorithm in COMPARISON_ALGORITHMS:

        alternative = dataframe[
            dataframe["algorithm"] == algorithm
        ].copy()

        if alternative.empty:
            continue

        # Match identical navigation configurations
        comparison = baseline.merge(
            alternative,
            on=["map_id", "sensing_radius"],
            suffixes=("_astar", "_alternative"),
            validate="one_to_one"
        )

        comparison["comparison_algorithm"] = algorithm

        # State expansion reduction
        comparison["expansion_reduction_pct"] = (
            1 -
            comparison["expanded_nodes_alternative"]
            / comparison["expanded_nodes_astar"].replace(
                0, np.nan
            )
        ) * 100

        # Generated node reduction
        comparison["generation_reduction_pct"] = (
            1 -
            comparison["generated_nodes_alternative"]
            / comparison["generated_nodes_astar"].replace(
                0, np.nan
            )
        ) * 100

        # Planning time reduction
        comparison["planning_time_reduction_pct"] = (
            1 -
            comparison["planning_time_ms_alternative"]
            / comparison["planning_time_ms_astar"].replace(
                0, np.nan
            )
        ) * 100

        # Planning speedup
        comparison["planning_speedup"] = (
            comparison["planning_time_ms_astar"]
            / comparison["planning_time_ms_alternative"].replace(
                0, np.nan
            )
        )

        # Simulation speedup
        comparison["simulation_speedup"] = (
            comparison["simulation_time_ms_astar"]
            / comparison["simulation_time_ms_alternative"].replace(
                0, np.nan
            )
        )

        # Performance indicators
        comparison["alternative_faster"] = (
            comparison["planning_speedup"] > 1
        )

        comparison["alternative_fewer_expansions"] = (
            comparison["expanded_nodes_alternative"]
            < comparison["expanded_nodes_astar"]
        )

        comparisons.append(comparison)

    if not comparisons:

        raise ValueError(
            "No alternative algorithm results available"
        )

    return pd.concat(
        comparisons,
        ignore_index=True
    )


def print_summary(dataframe):

    summary = summarize_results(dataframe)

    reliability = summarize_reliability(
        dataframe
    )

    comparison = compare_algorithms(
        dataframe
    )

    print("\n" + "=" * 70)
    print("SUCCESSFUL NAVIGATION SUMMARY")
    print("=" * 70)

    columns = [
        "rows",
        "obstacle_density",
        "algorithm",
        "successful_maps",
        "mean_expanded_nodes",
        "mean_planning_time_ms",
        "mean_replanning_count",
        "mean_path_overhead_pct"
    ]

    print(
        summary[columns]
        .round(4)
        .to_string(index=False)
    )

    print("\n" + "=" * 70)
    print("RELIABILITY SUMMARY")
    print("=" * 70)

    print(
        reliability
        .round(2)
        .to_string(index=False)
    )

    # Retain successful paired navigation results
    successful_pairs = comparison[
        comparison["success_astar"]
        & comparison["success_alternative"]
    ].copy()

    print("\n" + "=" * 70)
    print("PAIRED ALGORITHM COMPARISON")
    print("Baseline: Repeated A*")
    print("=" * 70)

    if successful_pairs.empty:

        print("No successful map pairs.")

    else:

        paired_summary = successful_pairs.groupby(
            [
                "rows_astar",
                "obstacle_density_astar",
                "comparison_algorithm"
            ],
            as_index=False
        ).agg(
            map_pairs=("map_id", "size"),

            mean_expansion_reduction_pct=(
                "expansion_reduction_pct",
                "mean"
            ),

            mean_generation_reduction_pct=(
                "generation_reduction_pct",
                "mean"
            ),

            mean_planning_time_reduction_pct=(
                "planning_time_reduction_pct",
                "mean"
            ),

            median_planning_speedup=(
                "planning_speedup",
                "median"
            ),

            faster_maps=(
                "alternative_faster",
                "sum"
            ),

            fewer_expansions_maps=(
                "alternative_fewer_expansions",
                "sum"
            )
        )

        print(
            paired_summary
            .round(4)
            .to_string(index=False)
        )

        for algorithm in COMPARISON_ALGORITHMS:

            algorithm_pairs = successful_pairs[
                successful_pairs["comparison_algorithm"]
                == algorithm
            ]

            print(f"\n{algorithm} vs. Repeated A*")

            print(
                "Successful paired maps:",
                len(algorithm_pairs)
            )

            print(
                "Maps with faster planning:",
                int(
                    algorithm_pairs[
                        "alternative_faster"
                    ].sum()
                )
            )

            print(
                "Maps with fewer expansions:",
                int(
                    algorithm_pairs[
                        "alternative_fewer_expansions"
                    ].sum()
                )
            )

    return summary, reliability, comparison



# -------------------------------------------
# Analyze sensing radius experiments
# -------------------------------------------

def summarize_sensing_results(dataframe):

    successful = dataframe[
        dataframe["success"] == True
    ].copy()

    summary = successful.groupby(
        [
            "rows",
            "cols",
            "obstacle_density",
            "sensing_radius",
            "algorithm"
        ],
        as_index=False
    ).agg(
        successful_maps=("success", "size"),

        mean_expanded_nodes=(
            "expanded_nodes", "mean"
        ),

        mean_generated_nodes=(
            "generated_nodes", "mean"
        ),

        mean_planning_time_ms=(
            "planning_time_ms", "mean"
        ),

        mean_simulation_time_ms=(
            "simulation_time_ms", "mean"
        ),

        mean_replanning_count=(
            "replanning_count", "mean"
        ),

        mean_path_cost=(
            "path_cost", "mean"
        ),

        mean_path_suboptimality=(
            "path_suboptimality", "mean"
        ),

        mean_path_overhead_pct=(
            "path_overhead_pct", "mean"
        ),

        mean_discovered_obstacles=(
            "discovered_obstacles", "mean"
        )
    )

    return summary


# -------------------------------------------
# Compare against sensing radius 1
# -------------------------------------------

def compare_sensing_radii(dataframe):

    baseline = dataframe[
        dataframe["sensing_radius"] == 1
    ].copy()

    alternatives = dataframe[
        dataframe["sensing_radius"] > 1
    ].copy()

    comparison = alternatives.merge(
        baseline,
        on=["map_id", "algorithm"],
        suffixes=("_current", "_baseline"),
        validate="many_to_one"
    )

    # Compare successful navigation pairs
    comparison = comparison[
        comparison["success_current"]
        & comparison["success_baseline"]
    ].copy()

    metrics = {
        "expanded_nodes":
            "expansion_reduction_pct",

        "planning_time_ms":
            "planning_time_reduction_pct",

        "simulation_time_ms":
            "simulation_time_reduction_pct",

        "replanning_count":
            "replanning_reduction_pct",

        "path_cost":
            "path_cost_reduction_pct"
    }

    for metric, output_column in metrics.items():

        baseline_values = comparison[
            f"{metric}_baseline"
        ]

        current_values = comparison[
            f"{metric}_current"
        ]

        comparison[output_column] = (
            (baseline_values - current_values)
            / baseline_values.replace(
                0, float("nan")
            )
            * 100
        )

    # Absolute change in replanning count
    comparison["replans_avoided"] = (
        comparison["replanning_count_baseline"]
        - comparison["replanning_count_current"]
    )

    # Absolute change in traveled distance
    comparison["movements_saved"] = (
        comparison["path_cost_baseline"]
        - comparison["path_cost_current"]
    )

    return comparison


# -------------------------------------------
# Reliability by sensing radius
# -------------------------------------------

def summarize_sensing_reliability(dataframe):

    summary = dataframe.groupby(
        [
            "sensing_radius",
            "algorithm"
        ],
        as_index=False
    ).agg(
        total_maps=("success", "size"),

        successful_maps=("success", "sum"),

        reachable_maps=("reachable", "sum")
    )

    summary["success_rate_pct"] = (
        summary["successful_maps"]
        / summary["total_maps"]
        * 100
    )

    summary["reachable_success_rate_pct"] = (
        summary["successful_maps"]
        / summary["reachable_maps"].replace(
            0, float("nan")
        )
        * 100
    )

    return summary


# -------------------------------------------
# Print sensing radius analysis
# -------------------------------------------

def print_sensing_summary(dataframe):

    summary = summarize_sensing_results(
        dataframe
    )

    comparison = compare_sensing_radii(
        dataframe
    )

    reliability = summarize_sensing_reliability(
        dataframe
    )

    successful = dataframe[
        dataframe["success"] == True
    ].copy()

    overall_summary = successful.groupby(
        [
            "sensing_radius",
            "algorithm"
        ],
        as_index=False
    ).agg(
        successful_maps=("success", "size"),

        mean_expanded_nodes=(
            "expanded_nodes", "mean"
        ),

        mean_planning_time_ms=(
            "planning_time_ms", "mean"
        ),

        mean_simulation_time_ms=(
            "simulation_time_ms", "mean"
        ),

        mean_replanning_count=(
            "replanning_count", "mean"
        ),

        mean_path_cost=(
            "path_cost", "mean"
        ),

        mean_path_overhead_pct=(
            "path_overhead_pct", "mean"
        )
    )

    print("\n" + "=" * 70)

    print("OVERALL SENSING RADIUS SUMMARY")

    print("=" * 70)

    print(
        overall_summary
        .round(4)
        .to_string(index=False)
    )

    print("\n" + "=" * 70)

    print("COMPARISON AGAINST SENSING RADIUS 1")

    print("=" * 70)

    paired_summary = comparison.groupby(
        [
            "sensing_radius_current",
            "algorithm"
        ],
        as_index=False
    ).agg(
        map_pairs=("map_id", "size"),

        mean_expansion_reduction_pct=(
            "expansion_reduction_pct", "mean"
        ),

        mean_planning_time_reduction_pct=(
            "planning_time_reduction_pct", "mean"
        ),

        mean_simulation_time_reduction_pct=(
            "simulation_time_reduction_pct", "mean"
        ),

        mean_replans_avoided=(
            "replans_avoided", "mean"
        ),

        mean_movements_saved=(
            "movements_saved", "mean"
        ),

        mean_path_cost_reduction_pct=(
            "path_cost_reduction_pct", "mean"
        )
    )

    print(
        paired_summary
        .round(4)
        .to_string(index=False)
    )

    print("\n" + "=" * 70)

    print("SENSING RADIUS RELIABILITY")

    print("=" * 70)

    print(
        reliability
        .round(4)
        .to_string(index=False)
    )

    return (
        summary,
        comparison,
        reliability,
        overall_summary,
        paired_summary
    )


def summarize_external_results(dataframe, group_columns=None):

    if group_columns is None:
        group_columns = ["algorithm"]

    successful = dataframe[
        dataframe["success"] == True
    ]

    summary = successful.groupby(
        group_columns
    ).agg(
        successful_problems=("success", "size"),

        mean_expanded_nodes=("expanded_nodes", "mean"),

        median_expanded_nodes=("expanded_nodes", "median"),

        mean_generated_nodes=("generated_nodes", "mean"),

        mean_planning_time_ms=("planning_time_ms", "mean"),

        median_planning_time_ms=("planning_time_ms", "median"),

        mean_simulation_time_ms=("simulation_time_ms", "mean"),

        mean_replanning_count=("replanning_count", "mean"),

        mean_path_cost=("path_cost", "mean"),

        mean_optimal_path_cost=("optimal_path_cost", "mean"),

        mean_path_suboptimality=("path_suboptimality", "mean"),

        mean_path_overhead_pct=("path_overhead_pct", "mean"),

        mean_discovered_obstacles=("discovered_obstacles", "mean")

    ).reset_index()

    return summary


def compare_external_algorithms(dataframe):

    comparison = compare_algorithms(dataframe)

    # Retain successfully solved navigation pairs
    comparison = comparison[
        comparison["success_astar"] &
        comparison["success_alternative"]
    ].copy()

    # Path cost difference
    comparison["path_cost_difference"] = (
        comparison["path_cost_astar"] -
        comparison["path_cost_alternative"]
    )

    # Identify algorithm with shorter traveled path
    comparison["shorter_path_algorithm"] = np.where(
        comparison["path_cost_difference"] > 0,
        comparison["comparison_algorithm"],
        np.where(
            comparison["path_cost_difference"] < 0,
            BASELINE_ALGORITHM,
            "Equal"
        )
    )

    return comparison

def summarize_external_comparison(
        comparison,
        group_columns=None):

    comparison = comparison.copy()

    if group_columns is None:

        comparison["group"] = "Overall"
        group_columns = ["group"]

    # Keep each alternative algorithm separate
    group_columns = list(group_columns)

    if "comparison_algorithm" not in group_columns:

        group_columns.append(
            "comparison_algorithm"
        )

    records = []

    for group, data in comparison.groupby(group_columns):

        if not isinstance(group, tuple):
            group = (group,)

        record = dict(zip(group_columns, group))

        algorithm = record["comparison_algorithm"]

        total_expanded_astar = data[
            "expanded_nodes_astar"
        ].sum()

        total_expanded_alternative = data[
            "expanded_nodes_alternative"
        ].sum()

        total_time_astar = data[
            "planning_time_ms_astar"
        ].sum()

        total_time_alternative = data[
            "planning_time_ms_alternative"
        ].sum()

        record.update({

            "navigation_problems": len(data),

            "aggregate_expansion_reduction_pct":
                (
                    1 - total_expanded_alternative /
                    total_expanded_astar
                ) * 100
                if total_expanded_astar > 0 else np.nan,

            "mean_expansion_reduction_pct":
                data["expansion_reduction_pct"].mean(),

            "median_expansion_reduction_pct":
                data["expansion_reduction_pct"].median(),

            "mean_generation_reduction_pct":
                data["generation_reduction_pct"].mean(),

            "aggregate_planning_speedup":
                total_time_astar / total_time_alternative
                if total_time_alternative > 0 else np.nan,

            "mean_planning_speedup":
                data["planning_speedup"].mean(),

            "median_planning_speedup":
                data["planning_speedup"].median(),

            "min_planning_speedup":
                data["planning_speedup"].min(),

            "max_planning_speedup":
                data["planning_speedup"].max(),

            "alternative_faster_count":
                int(data["alternative_faster"].sum()),

            "alternative_faster_pct":
                data["alternative_faster"].mean() * 100,

            "alternative_fewer_expansions_count":
                int(
                    data[
                        "alternative_fewer_expansions"
                    ].sum()
                ),

            "alternative_shorter_path_count":
                int((
                    data["shorter_path_algorithm"]
                    == algorithm
                ).sum()),

            "astar_shorter_path_count":
                int((
                    data["shorter_path_algorithm"]
                    == BASELINE_ALGORITHM
                ).sum()),

            "equal_path_cost_count":
                int((
                    data["shorter_path_algorithm"]
                    == "Equal"
                ).sum())
        })

        records.append(record)

    return pd.DataFrame(records)


def analyze_external_results(dataframe):

    overall = summarize_external_results(
        dataframe
    )

    density_summary = summarize_external_results(
        dataframe,
        ["obstacle_density", "algorithm"]
    )

    difficulty_summary = summarize_external_results(
        dataframe,
        ["bucket", "algorithm"]
    )

    combined_summary = summarize_external_results(
        dataframe,
        ["obstacle_density", "bucket", "algorithm"]
    )

    reliability = dataframe.groupby(
        ["algorithm"]
    ).agg(
        total_problems=("success", "size"),
        successful_problems=("success", "sum"),
        reachable_problems=("reachable", "sum")
    ).reset_index()

    reliability["success_rate_pct"] = (
        reliability["successful_problems"] /
        reliability["total_problems"] * 100
    )

    reliability["reachable_success_rate_pct"] = (
        reliability["successful_problems"] /
        reliability["reachable_problems"].replace(
            0, np.nan
        ) * 100
    )

    comparison = compare_external_algorithms(
        dataframe
    )

    overall_comparison = summarize_external_comparison(
        comparison
    )

    density_comparison = summarize_external_comparison(
        comparison,
        ["obstacle_density_astar"]
    )

    difficulty_comparison = summarize_external_comparison(
        comparison,
        ["bucket_astar"]
    )

    combined_comparison = summarize_external_comparison(
        comparison,
        ["obstacle_density_astar", "bucket_astar"]
    )

    # Select best and worst cases for each algorithm
    best_cases_list = []
    worst_cases_list = []

    for algorithm in COMPARISON_ALGORITHMS:

        algorithm_data = comparison[
            comparison["comparison_algorithm"]
            == algorithm
        ]

        if algorithm_data.empty:
            continue

        best_cases_list.append(
            algorithm_data.nlargest(
                5, "planning_speedup"
            )
        )

        worst_cases_list.append(
            algorithm_data.nsmallest(
                5, "planning_speedup"
            )
        )

    best_cases = (
        pd.concat(best_cases_list, ignore_index=True)
        if best_cases_list
        else comparison.iloc[0:0].copy()
    )

    worst_cases = (
        pd.concat(worst_cases_list, ignore_index=True)
        if worst_cases_list
        else comparison.iloc[0:0].copy()
    )

    summaries = {
        "overall_summary": overall,
        "density_summary": density_summary,
        "difficulty_summary": difficulty_summary,
        "combined_summary": combined_summary,
        "reliability": reliability,
        "comparison": comparison,
        "overall_comparison": overall_comparison,
        "density_comparison": density_comparison,
        "difficulty_comparison": difficulty_comparison,
        "combined_comparison": combined_comparison,
        "best_cases": best_cases,
        "worst_cases": worst_cases
    }

    return summaries