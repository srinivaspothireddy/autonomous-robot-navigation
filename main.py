import argparse
import subprocess
import sys

from pathlib import Path

import pandas as pd

from experiments.benchmark import (
    run_scalability_benchmark,
    run_sensing_benchmark,
    run_external_random_benchmark,
    save_results
)

from experiments.analysis import (
    print_summary,
    print_sensing_summary,
    compare_algorithms,
    analyze_external_results
)


PROJECT_ROOT = Path(__file__).resolve().parent

METRICS_DIRECTORY = (
    PROJECT_ROOT / "results" / "metrics"
)

## Scalability Benchmark

def run_scalability(smoke_test=False):

    if smoke_test:

        dataframe = run_scalability_benchmark(
            grid_sizes=(10, 25),
            densities=(0.1,),
            seeds=(42,),
            sensing_radius=1,
            repetitions=1
        )

        prefix = "smoke_scalability"

    else:

        dataframe = run_scalability_benchmark(
            grid_sizes=(10, 25, 50, 100),
            densities=(0.1, 0.2, 0.3),
            seeds=(42, 43, 44, 45, 46),
            sensing_radius=1,
            repetitions=3
        )

        prefix = "scalability"

    save_results(
        dataframe,
        f"{prefix}_results.csv"
    )

    summary, reliability, comparison = (
        print_summary(dataframe)
    )

    save_results(
        summary,
        f"{prefix}_summary.csv"
    )

    save_results(
        reliability,
        f"{prefix}_reliability.csv"
    )

    save_results(
        comparison,
        f"{prefix}_comparison.csv"
    )

## Sensing radius benchmark

def run_sensing(smoke_test=False):

    if smoke_test:

        dataframe = run_sensing_benchmark(
            grid_sizes=(25,),
            densities=(0.1,),
            seeds=(42,),
            sensing_radii=(1, 2, 3),
            repetitions=1
        )

        prefix = "smoke_sensing"

    else:

        dataframe = run_sensing_benchmark(
            grid_sizes=(25, 50, 100),
            densities=(0.1, 0.2, 0.3),
            seeds=(42, 43, 44, 45, 46),
            sensing_radii=(1, 2, 3),
            repetitions=3
        )

        prefix = "sensing"

    save_results(
        dataframe,
        f"{prefix}_results.csv"
    )

    (
        summary,
        comparison,
        reliability,
        overall_summary,
        paired_summary
    ) = print_sensing_summary(dataframe)

    outputs = {
        "summary": summary,
        "comparison": comparison,
        "reliability": reliability,
        "overall_summary": overall_summary,
        "paired_summary": paired_summary,
        "algorithm_comparison": compare_algorithms(
            dataframe
        )
    }

    for name, result in outputs.items():

        save_results(
            result,
            f"{prefix}_{name}.csv"
        )


## Ai external Datasets Benchmark

def run_external_random(smoke_test=False):

    if smoke_test:

        dataframe = run_external_random_benchmark(
            densities=(10,),
            map_ids=(0,),
            buckets=(10, 25),
            sensing_radius=1,
            repetitions=3
        )

        prefix = "smoke_external_random"

    else:

        dataframe = run_external_random_benchmark(
            densities=(10, 20, 30),
            map_ids=(0, 1, 2),
            buckets=(10, 25, 50, 75, 100),
            sensing_radius=1,
            repetitions=3
        )

        prefix = "external_random"

    save_results(
        dataframe,
        f"{prefix}_results.csv"
    )

    summaries = analyze_external_results(
        dataframe
    )

    for name, summary in summaries.items():

        save_results(
            summary,
            f"{prefix}_{name}.csv"
        )

    print("\nEXTERNAL BENCHMARK SUMMARY")

    print(
        summaries["overall_summary"].T
    )

    print(
        summaries["overall_comparison"].T
    )


'''
## Perform Analysis without running algorithms
We should also be able to regenerate our analysis without executing the 
algorithms again. This is just to generate the analysis charts with out 
running any computation again and again'''

def run_analysis():

    # Scalability analysis
    scalability_path = (
        METRICS_DIRECTORY /
        "scalability_results.csv"
    )

    if scalability_path.exists():

        print("\nSCALABILITY ANALYSIS")

        dataframe = pd.read_csv(
            scalability_path
        )

        summary, reliability, comparison = (
            print_summary(dataframe)
        )

        save_results(
            summary,
            "scalability_summary.csv"
        )

        save_results(
            reliability,
            "scalability_reliability.csv"
        )

        save_results(
            comparison,
            "scalability_comparison.csv"
        )

    else:

        print("Scalability results not found.")

    # Sensing analysis
    sensing_path = (
        METRICS_DIRECTORY /
        "sensing_results.csv"
    )

    if sensing_path.exists():

        print("\nSENSING RADIUS ANALYSIS")

        dataframe = pd.read_csv(
            sensing_path
        )

        (
            summary,
            comparison,
            reliability,
            overall_summary,
            paired_summary
        ) = print_sensing_summary(dataframe)

        outputs = {
            "summary": summary,
            "comparison": comparison,
            "reliability": reliability,
            "overall_summary": overall_summary,
            "paired_summary": paired_summary,
            "algorithm_comparison": compare_algorithms(
                dataframe
            )
        }

        for name, result in outputs.items():

            save_results(
                result,
                f"sensing_{name}.csv"
            )

    else:

        print("Sensing results not found.")

    # External benchmark analysis
    external_path = (
        METRICS_DIRECTORY /
        "external_random_results.csv"
    )

    if external_path.exists():

        print("\nEXTERNAL BENCHMARK ANALYSIS")

        dataframe = pd.read_csv(
            external_path
        )

        summaries = analyze_external_results(
            dataframe
        )

        for name, summary in summaries.items():

            save_results(
                summary,
                f"external_random_{name}.csv"
            )

        print(
            summaries["overall_summary"].T
        )

        print(
            summaries["overall_comparison"].T
        )

    else:

        print("External benchmark results not found.")

    print("\nAnalysis completed!")


'''
Integrate Visualization Scripts
'''

def run_script(filename, headless=False):

    script_path = PROJECT_ROOT / filename

    if not script_path.exists():

        raise FileNotFoundError(
            f"Script not found: {script_path}"
        )

    command = [
        sys.executable,
        str(script_path)
    ]

    print("\nExecuting:", filename)

    env = None

    if headless:

        import os

        env = os.environ.copy()
        env["MPLBACKEND"] = "Agg"

    subprocess.run(
        command,
        cwd=PROJECT_ROOT,
        check=True,
        env=env
    )


def run_visualizations():

    scripts = [
        "demo_visualization.py",
        "demo_navigation_comparison.py",
        "demo_scalability_plots.py",
        "demo_sensing_plots.py",
        "demo_external_plots.py"
    ]

    for script in scripts:

        run_script(
            script,
            headless=True
        )

    print("\nAll research figures generated!")


'''Integrate Correctness testing'''

def run_tests():

    subprocess.run(
        [
            sys.executable,
            "-m",
            "pytest",
            "tests/",
            "-v"
        ],
        cwd=PROJECT_ROOT,
        check=True
    )

'''Final Command-Line Interface to run the main'''

def main():

    parser = argparse.ArgumentParser(
        description=(
            "Autonomous Robot Navigation in "
            "Partially Unknown Environments: "
            "Repeated A* vs. D* Lite vs. Adaptive A*"
        )
    )

    parser.add_argument(
        "--experiment",
        choices=[
            "demo",
            "navigation",
            "scalability",
            "sensing",
            "external-random",
            "analysis",
            "visualize",
            "animation",
            "test"
        ],
        required=True,
        help="Select the experiment or operation."
    )

    parser.add_argument(
        "--smoke-test",
        action="store_true",
        help="Run a smaller benchmark configuration."
    )

    args = parser.parse_args()

    if args.smoke_test and args.experiment not in (
        "scalability",
        "sensing",
        "external-random"
    ):

        parser.error(
            "--smoke-test is only supported "
            "for benchmark experiments."
        )

    if args.experiment == "demo":

        run_script(
            "demo_visualization.py"
        )

    elif args.experiment == "navigation":

        run_script(
            "demo_navigation_comparison.py"
        )

    elif args.experiment == "scalability":

        run_scalability(args.smoke_test)

    elif args.experiment == "sensing":

        run_sensing(args.smoke_test)

    elif args.experiment == "external-random":

        run_external_random(args.smoke_test)

    elif args.experiment == "analysis":

        run_analysis()

    elif args.experiment == "visualize":

        run_visualizations()

    elif args.experiment == "animation":

        run_script(
            "demo_animation.py",
            headless=True
        )

    elif args.experiment == "test":

        run_tests()


if __name__ == "__main__":
    main()