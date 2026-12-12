import matplotlib.pyplot as plt
import argparse

from visualization.results_plot import ResultsPlot


def main(smoke_test=False):

    plotter = ResultsPlot(
        smoke_test=smoke_test
    )

    overall = plotter.load_results(
        "external_random_overall_summary.csv"
    )

    difficulty = plotter.load_results(
        "external_random_difficulty_comparison.csv"
    )

    density = plotter.load_results(
        "external_random_density_comparison.csv"
    )

    comparison = plotter.load_results(
        "external_random_comparison.csv"
    )

    # Figure 16: Overall state expansions
    plotter.plot_external_overall_metric(
        dataframe=overall,
        metric="mean_expanded_nodes",
        ylabel="Mean State Expansions",
        title="External Benchmark: State Expansions",
        filename="16_external_expansions.png"
    )

    # Figure 17: Overall planning runtime
    plotter.plot_external_overall_metric(
        dataframe=overall,
        metric="mean_planning_time_ms",
        ylabel="Mean Planning Runtime (ms)",
        title="External Benchmark: Planning Runtime",
        filename="17_external_runtime.png"
    )

    # Figure 18: Speedup vs. difficulty
    plotter.plot_external_comparison(
        dataframe=difficulty,
        x_column="bucket_astar",
        metrics=[
            "aggregate_planning_speedup",
            "median_planning_speedup"
        ],
        labels=[
            "Aggregate Speedup",
            "Median Speedup"
        ],
        xlabel="Scenario Bucket",
        ylabel="Planning Speedup (×)",
        title="Planning Speedup vs. Scenario Difficulty",
        filename="18_external_difficulty_speedup.png",
        baseline=1
    )

    # Figure 19: Expansion reduction vs. difficulty
    plotter.plot_external_comparison(
        dataframe=difficulty,
        x_column="bucket_astar",
        metrics=[
            "aggregate_expansion_reduction_pct",
            "mean_expansion_reduction_pct"
        ],
        labels=[
            "Aggregate Reduction",
            "Mean Per-Scenario Reduction"
        ],
        xlabel="Scenario Bucket",
        ylabel="Expansion Reduction (%)",
        title="Expansion Reduction vs. Scenario Difficulty",
        filename="19_external_difficulty_reduction.png"
    )

    # Figure 20: Expansion reduction vs. density
    plotter.plot_external_comparison(
        dataframe=density,
        x_column="obstacle_density_astar",
        metrics=[
            "aggregate_expansion_reduction_pct",
            "mean_expansion_reduction_pct"
        ],
        labels=[
            "Aggregate Reduction",
            "Mean Per-Scenario Reduction"
        ],
        xlabel="Obstacle Density",
        ylabel="Expansion Reduction (%)",
        title="Expansion Reduction vs. Obstacle Density",
        filename="20_external_density_reduction.png",
        percentage_x=True
    )

    # Figure 21: Speedup vs. density
    plotter.plot_external_comparison(
        dataframe=density,
        x_column="obstacle_density_astar",
        metrics=[
            "aggregate_planning_speedup",
            "median_planning_speedup"
        ],
        labels=[
            "Aggregate Speedup",
            "Median Speedup"
        ],
        xlabel="Obstacle Density",
        ylabel="Planning Speedup (×)",
        title="Planning Speedup vs. Obstacle Density",
        filename="21_external_density_speedup.png",
        baseline=1,
        percentage_x=True
    )

    # Figure 22: Path quality
    plotter.plot_external_path_quality(
        dataframe=overall
    )

    # Figure 23: Runtime advantage
    plotter.plot_external_runtime_wins(
        dataframe=difficulty
    )

    # Figure 24: Individual scenario distribution
    plotter.plot_external_performance_distribution(
        dataframe=comparison
    )

    print("\nExternal benchmark visualization completed!")

    plt.show()


if __name__ == "__main__":

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--smoke-test",
        action="store_true"
    )

    args = parser.parse_args()

    main(smoke_test=args.smoke_test)