import matplotlib.pyplot as plt
import argparse

from visualization.results_plot import ResultsPlot


def main(smoke_test=False):

    plotter = ResultsPlot(
        smoke_test=smoke_test
    )

    results = plotter.load_results(
        "scalability_results.csv"
    )

    comparison = plotter.load_results(
        "scalability_comparison.csv"
    )

    # Figure 04: State expansions
    plotter.plot_scalability_metric(
        dataframe=results,
        metric="expanded_nodes",
        ylabel="Mean State Expansions (Log Scale)",
        title="State Expansions vs. Grid Size",
        filename="04_scalability_expansions.png",
        log_scale=True
    )

    # Figure 05: Planning runtime
    plotter.plot_scalability_metric(
        dataframe=results,
        metric="planning_time_ms",
        ylabel="Mean Planning Time (ms, Log Scale)",
        title="Planning Runtime vs. Grid Size",
        filename="05_scalability_runtime.png",
        log_scale=True
    )

    # Figure 06: State expansion reduction
    plotter.plot_scalability_comparison(
        dataframe=comparison,
        metric="expansion_reduction_pct",
        ylabel="Mean Expansion Reduction (%)",
        title="State Expansion Reduction vs. Repeated A*",
        filename="06_scalability_expansion_reduction.png",
        aggregation="mean",
        baseline=0
    )

    # Figure 07: Planning speedup
    plotter.plot_scalability_comparison(
        dataframe=comparison,
        metric="planning_speedup",
        ylabel="Median Planning Speedup (×)",
        title="Planning Speedup vs. Repeated A*",
        filename="07_scalability_speedup.png",
        aggregation="median",
        baseline=1
    )

    # Figure 08: Path quality
    plotter.plot_scalability_metric(
        dataframe=results,
        metric="path_overhead_pct",
        ylabel="Mean Path Overhead (%)",
        title="Navigation Path Quality vs. Grid Size",
        filename="08_scalability_path_quality.png",
        log_scale=False
    )

    print("\nScalability visualization completed!")

    plt.show()


if __name__ == "__main__":

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--smoke-test",
        action="store_true"
    )

    args = parser.parse_args()

    main(smoke_test=args.smoke_test)