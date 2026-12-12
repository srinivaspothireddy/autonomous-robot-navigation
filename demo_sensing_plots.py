import matplotlib.pyplot as plt
import argparse

from visualization.results_plot import ResultsPlot


def main(smoke_test=False):

    plotter = ResultsPlot(
        smoke_test=smoke_test
    )

    results = plotter.load_results(
        "sensing_results.csv"
    )

    # Figure 09: State expansions
    plotter.plot_sensing_metric(
        dataframe=results,
        metric="expanded_nodes",
        ylabel="Mean State Expansions (Log Scale)",
        title="Impact of Sensing Radius on State Expansions",
        filename="09_sensing_expansions.png",
        log_scale=True
    )

    # Figure 10: Planning runtime
    plotter.plot_sensing_metric(
        dataframe=results,
        metric="planning_time_ms",
        ylabel="Mean Planning Time (ms, Log Scale)",
        title="Impact of Sensing Radius on Planning Runtime",
        filename="10_sensing_runtime.png",
        log_scale=True
    )

    # Figure 11: Replanning frequency
    plotter.plot_sensing_metric(
        dataframe=results,
        metric="replanning_count",
        ylabel="Mean Replanning Events",
        title="Impact of Sensing Radius on Replanning",
        filename="11_sensing_replanning.png"
    )

    # Figure 12: Traveled path cost
    plotter.plot_sensing_metric(
        dataframe=results,
        metric="path_cost",
        ylabel="Mean Traveled Path Cost",
        title="Impact of Sensing Radius on Navigation Cost",
        filename="12_sensing_path_cost.png"
    )

    # Figure 13: Path overhead
    plotter.plot_sensing_metric(
        dataframe=results,
        metric="path_overhead_pct",
        ylabel="Mean Path Overhead (%)",
        title="Impact of Sensing Radius on Path Quality",
        filename="13_sensing_path_quality.png"
    )

    # Figure 14: Total simulation runtime
    plotter.plot_sensing_metric(
        dataframe=results,
        metric="simulation_time_ms",
        ylabel="Mean Simulation Time (ms, Log Scale)",
        title="Impact of Sensing Radius on Simulation Runtime",
        filename="14_sensing_simulation_time.png",
        log_scale=True
    )

    # Figure 15: Discovered obstacles
    plotter.plot_sensing_metric(
        dataframe=results,
        metric="discovered_obstacles",
        ylabel="Mean Discovered Obstacles",
        title="Impact of Sensing Radius on Obstacle Discovery",
        filename="15_sensing_obstacle_discovery.png"
    )

    # Print verified numerical results
    print("\n" + "=" * 70)
    print("SENSING RADIUS EXPERIMENT SUMMARY")
    print("=" * 70)

    overall = plotter.load_results(
        "sensing_overall_summary.csv"
    )

    print(overall.to_string(index=False))

    paired = plotter.load_results(
        "sensing_paired_summary.csv"
    )

    print("\nPAIRED SENSING RADIUS COMPARISON")
    print(paired.to_string(index=False))

    reliability = plotter.load_results(
        "sensing_reliability.csv"
    )

    print("\nRELIABILITY SUMMARY")
    print(reliability.to_string(index=False))

    print("\nSensing visualization completed!")

    plt.show()


if __name__ == "__main__":

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--smoke-test",
        action="store_true"
    )

    args = parser.parse_args()

    main(smoke_test=args.smoke_test)