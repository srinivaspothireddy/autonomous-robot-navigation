from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


class ResultsPlot:

    ASTAR_COLOR = "#2563EB"
    DSTAR_COLOR = "#0D9488"
    ADAPTIVE_COLOR = "#7C3AED"

    ALGORITHMS = [
        "Repeated A*",
        "D* Lite",
        "Adaptive A*"
    ]

    ALGORITHM_COLORS = {
        "Repeated A*": ASTAR_COLOR,
        "D* Lite": DSTAR_COLOR,
        "Adaptive A*": ADAPTIVE_COLOR
    }

    ALGORITHM_LINESTYLES = {
        "Repeated A*": "-",
        "D* Lite": "--",
        "Adaptive A*": "-."
    }

    ALGORITHM_MARKERS = {
        "Repeated A*": "o",
        "D* Lite": "s",
        "Adaptive A*": "^"
    }

    DENSITY_COLORS = {
        0.1: "#2563EB",
        0.2: "#D97706",
        0.3: "#0D9488"
    }

    def __init__(self, smoke_test=False):

        self.project_root = (
            Path(__file__).resolve().parents[1]
        )

        self.metrics_directory = (
                self.project_root / "results" / "metrics"
        )

        self.plots_directory = (
                self.project_root / "results" / "plots"
        )

        self.filename_prefix = (
            "smoke_" if smoke_test else ""
        )

        if smoke_test:
            self.plots_directory = (
                    self.plots_directory / "smoke"
            )

        self.plots_directory.mkdir(
            parents=True,
            exist_ok=True
        )

    def load_results(self, filename):

        file_path = self.metrics_directory / (
                self.filename_prefix + filename
        )

        if not file_path.exists():
            raise FileNotFoundError(
                f"Results file not found: {file_path}"
            )

        dataframe = pd.read_csv(file_path)

        print(
            f"Loaded {filename}: "
            f"{len(dataframe)} records"
        )

        return dataframe

    def save_figure(self, fig, filename):

        output_path = self.plots_directory / filename

        fig.savefig(
            output_path,
            dpi=300,
            bbox_inches="tight",
            facecolor="white"
        )

        print("Plot saved to:", output_path)

        return output_path

    def format_axis(
            self,
            ax,
            title,
            xlabel,
            ylabel):

        ax.set_title(
            title,
            fontsize=12,
            fontweight="bold"
        )

        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)

        ax.grid(
            True,
            linestyle="--",
            alpha=0.3
        )

        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    def plot_scalability_metric(
            self,
            dataframe,
            metric,
            ylabel,
            title,
            filename,
            log_scale=False):

        algorithms = [
            algorithm
            for algorithm in self.ALGORITHMS
            if algorithm in dataframe["algorithm"].unique()
        ]

        # Retain successful navigation results
        successful = dataframe[
            dataframe["success"] == True
            ].copy()

        # Retain maps successfully solved by all algorithms
        paired_ids = (
            successful.groupby("map_id")["algorithm"]
            .nunique()
        )

        paired_ids = paired_ids[
            paired_ids == len(algorithms)
            ].index

        successful = successful[
            successful["map_id"].isin(paired_ids)
        ]

        if successful.empty:
            raise ValueError(
                "No complete successful paired scenarios"
            )

        summary = (
            successful.groupby(
                ["rows", "obstacle_density", "algorithm"]
            )[metric]
            .mean()
            .reset_index()
        )

        densities = sorted(
            summary["obstacle_density"].unique()
        )

        fig, axes = plt.subplots(
            1,
            len(densities),
            figsize=(5 * len(densities), 5),
            sharey=True,
            squeeze=False
        )

        axes = axes.ravel()

        for ax, density in zip(axes, densities):

            density_data = summary[
                summary["obstacle_density"] == density
                ]

            for algorithm in algorithms:
                algorithm_data = density_data[
                    density_data["algorithm"] == algorithm
                    ].sort_values("rows")

                ax.plot(
                    algorithm_data["rows"],
                    algorithm_data[metric],
                    marker=self.ALGORITHM_MARKERS[algorithm],
                    linestyle=self.ALGORITHM_LINESTYLES[algorithm],
                    markersize=7,
                    linewidth=2.5,
                    color=self.ALGORITHM_COLORS[algorithm],
                    label=algorithm
                )

            self.format_axis(
                ax=ax,
                title=f"{density * 100:.0f}% Obstacles",
                xlabel="Grid Size (N × N)",
                ylabel=ylabel
            )

            sizes = sorted(
                density_data["rows"].unique()
            )

            ax.set_xticks(sizes)

            ax.set_xticklabels([
                f"{size}×{size}" for size in sizes
            ])

            if log_scale:
                ax.set_yscale("log")

            ax.legend(frameon=False)

        fig.suptitle(
            title,
            fontsize=16,
            fontweight="bold"
        )

        fig.tight_layout(
            rect=[0, 0, 1, 0.92]
        )

        self.save_figure(fig, filename)

        return fig

    def plot_scalability_comparison(
            self,
            dataframe,
            metric,
            ylabel,
            title,
            filename,
            aggregation="mean",
            baseline=None):

        successful = dataframe[
            (dataframe["success_astar"] == True) &
            (dataframe["success_alternative"] == True)
            ].copy()

        if successful.empty:
            raise ValueError(
                "No successful paired scenarios"
            )

        summary = (
            successful.groupby(
                [
                    "rows_astar",
                    "obstacle_density_astar",
                    "comparison_algorithm"
                ]
            )[metric]
            .agg(aggregation)
            .reset_index()
        )

        algorithms = [
            algorithm
            for algorithm in self.ALGORITHMS
            if algorithm in summary[
                "comparison_algorithm"
            ].unique()
        ]

        fig, axes = plt.subplots(
            1,
            len(algorithms),
            figsize=(7 * len(algorithms), 6),
            sharey=True,
            squeeze=False
        )

        axes = axes.ravel()

        for ax, algorithm in zip(axes, algorithms):

            algorithm_data = summary[
                summary["comparison_algorithm"]
                == algorithm
                ]

            densities = sorted(
                algorithm_data[
                    "obstacle_density_astar"
                ].unique()
            )

            for density in densities:
                density_data = algorithm_data[
                    algorithm_data["obstacle_density_astar"]
                    == density
                    ].sort_values("rows_astar")

                ax.plot(
                    density_data["rows_astar"],
                    density_data[metric],
                    marker=self.ALGORITHM_MARKERS[algorithm],
                    linestyle=self.ALGORITHM_LINESTYLES[algorithm],
                    markersize=8,
                    linewidth=2.5,
                    color=self.DENSITY_COLORS.get(density),
                    label=f"{density * 100:.0f}% Obstacles"
                )

            if baseline is not None:
                ax.axhline(
                    y=baseline,
                    color="gray",
                    linestyle="--",
                    linewidth=1.5,
                    label="Equal Performance"
                )

            self.format_axis(
                ax=ax,
                title=f"{algorithm} vs. Repeated A*",
                xlabel="Grid Size (N × N)",
                ylabel=ylabel
            )

            sizes = sorted(
                algorithm_data["rows_astar"].unique()
            )

            ax.set_xticks(sizes)

            ax.set_xticklabels([
                f"{size}×{size}" for size in sizes
            ])

            ax.legend(frameon=False)

        fig.suptitle(
            title,
            fontsize=16,
            fontweight="bold"
        )

        fig.tight_layout(
            rect=[0, 0, 1, 0.92]
        )

        self.save_figure(fig, filename)

        return fig

    def plot_sensing_metric(
            self,
            dataframe,
            metric,
            ylabel,
            title,
            filename,
            log_scale=False):

        successful = dataframe[
            dataframe["success"] == True
            ].copy()

        radii = sorted(
            dataframe["sensing_radius"].unique()
        )

        algorithms = [
            algorithm
            for algorithm in self.ALGORITHMS
            if algorithm in dataframe["algorithm"].unique()
        ]

        # Retain maps successfully completed by all
        # algorithms across all sensing radii
        paired = (
            successful[
                ["map_id", "sensing_radius", "algorithm"]
            ]
            .drop_duplicates()
            .groupby("map_id")
            .size()
        )

        paired_ids = paired[
            paired == len(radii) * len(algorithms)
            ].index

        successful = successful[
            successful["map_id"].isin(paired_ids)
        ]

        if successful.empty:
            raise ValueError(
                "No complete successful paired scenarios"
            )

        summary = (
            successful.groupby(
                ["rows", "sensing_radius", "algorithm"]
            )[metric]
            .mean()
            .reset_index()
        )

        sizes = sorted(
            summary["rows"].unique()
        )

        fig, axes = plt.subplots(
            1,
            len(sizes),
            figsize=(5 * len(sizes), 5),
            sharey=True,
            squeeze=False
        )

        axes = axes.ravel()

        for ax, size in zip(axes, sizes):

            size_data = summary[
                summary["rows"] == size
                ]

            for algorithm in algorithms:
                algorithm_data = size_data[
                    size_data["algorithm"] == algorithm
                    ].sort_values("sensing_radius")

                ax.plot(
                    algorithm_data["sensing_radius"],
                    algorithm_data[metric],
                    marker=self.ALGORITHM_MARKERS[algorithm],
                    linestyle=self.ALGORITHM_LINESTYLES[algorithm],
                    markersize=8,
                    linewidth=2.5,
                    color=self.ALGORITHM_COLORS[algorithm],
                    label=algorithm
                )

            self.format_axis(
                ax=ax,
                title=f"{size} × {size} Grid",
                xlabel="Sensing Radius",
                ylabel=ylabel
            )

            ax.set_xticks(radii)

            if log_scale:
                ax.set_yscale("log")

            ax.legend(frameon=False)

        fig.suptitle(
            title,
            fontsize=16,
            fontweight="bold"
        )

        fig.tight_layout(
            rect=[0, 0, 1, 0.92]
        )

        self.save_figure(fig, filename)

        return fig

    def plot_external_overall_metric(
            self,
            dataframe,
            metric,
            ylabel,
            title,
            filename):

        algorithms = [
            algorithm
            for algorithm in self.ALGORITHMS
            if algorithm in dataframe["algorithm"].unique()
        ]

        values = [
            dataframe.loc[
                dataframe["algorithm"] == algorithm,
                metric
            ].iloc[0]
            for algorithm in algorithms
        ]

        fig, ax = plt.subplots(figsize=(9, 5))

        bars = ax.bar(
            algorithms,
            values,
            color=[
                self.ALGORITHM_COLORS[algorithm]
                for algorithm in algorithms
            ],
            width=0.5
        )

        ax.bar_label(
            bars,
            labels=[
                f"{value:,.2f}"
                for value in values
            ],
            padding=5,
            fontsize=11,
            fontweight="bold"
        )

        ax.set_ylim(
            0,
            max(values) * 1.20 if max(values) > 0 else 1
        )

        self.format_axis(
            ax=ax,
            title=title,
            xlabel="Planning Algorithm",
            ylabel=ylabel
        )

        ax.set_axisbelow(True)

        fig.tight_layout()

        self.save_figure(fig, filename)

        return fig

    def plot_external_comparison(
            self,
            dataframe,
            x_column,
            metrics,
            labels,
            xlabel,
            ylabel,
            title,
            filename,
            baseline=None,
            percentage_x=False):

        algorithms = [
            algorithm
            for algorithm in self.ALGORITHMS
            if algorithm in dataframe[
                "comparison_algorithm"
            ].unique()
        ]

        if not algorithms:
            raise ValueError(
                "No algorithm comparison results available"
            )

        fig, axes = plt.subplots(
            1,
            len(algorithms),
            figsize=(7 * len(algorithms), 6),
            sharey=True,
            squeeze=False
        )

        axes = axes.ravel()

        metric_styles = ["-", "--", "-."]
        metric_markers = ["o", "s", "^"]

        for ax, algorithm in zip(axes, algorithms):

            algorithm_data = dataframe[
                dataframe["comparison_algorithm"]
                == algorithm
                ].sort_values(x_column)

            x_values = algorithm_data[
                x_column
            ].to_numpy()

            if percentage_x:
                x_values = x_values * 100

            for i, (metric, label) in enumerate(
                    zip(metrics, labels)):

                values = algorithm_data[
                    metric
                ].to_numpy()

                ax.plot(
                    x_values,
                    values,
                    marker=metric_markers[
                        i % len(metric_markers)
                        ],
                    linestyle=metric_styles[
                        i % len(metric_styles)
                        ],
                    markersize=8,
                    linewidth=2.5,
                    color=self.ALGORITHM_COLORS[algorithm],
                    label=label
                )

                for x, y in zip(x_values, values):

                    if not np.isfinite(y):
                        continue

                    ax.annotate(
                        f"{y:.2f}",
                        (x, y),
                        textcoords="offset points",
                        xytext=(
                            0,
                            8 if i == 0 else -14
                        ),
                        ha="center",
                        fontsize=9
                    )

            if baseline is not None:
                ax.axhline(
                    y=baseline,
                    color="gray",
                    linestyle="--",
                    linewidth=1.5,
                    label="Equal Performance"
                )

            ax.set_xticks(x_values)

            if percentage_x:
                ax.set_xticklabels([
                    f"{value:.0f}%"
                    for value in x_values
                ])

            self.format_axis(
                ax=ax,
                title=f"{algorithm} vs. Repeated A*",
                xlabel=xlabel,
                ylabel=ylabel
            )

            ax.margins(y=0.20)

            ax.legend(frameon=False)

        fig.suptitle(
            title,
            fontsize=16,
            fontweight="bold"
        )

        fig.tight_layout(
            rect=[0, 0, 1, 0.92]
        )

        self.save_figure(fig, filename)

        return fig

    def plot_external_path_quality(self, dataframe):

        algorithms = [
            algorithm
            for algorithm in self.ALGORITHMS
            if algorithm in dataframe["algorithm"].unique()
        ]

        astar = dataframe[
            dataframe["algorithm"] == "Repeated A*"
            ].iloc[0]

        labels = [
                     "BFS\n(Full Knowledge)"
                 ] + algorithms

        values = [
                     astar["mean_optimal_path_cost"]
                 ] + [
                     dataframe.loc[
                         dataframe["algorithm"] == algorithm,
                         "mean_path_cost"
                     ].iloc[0]
                     for algorithm in algorithms
                 ]

        colors = [
                     "#64748B"
                 ] + [
                     self.ALGORITHM_COLORS[algorithm]
                     for algorithm in algorithms
                 ]

        fig, ax = plt.subplots(figsize=(10, 6))

        bars = ax.bar(
            labels,
            values,
            color=colors,
            width=0.55
        )

        ax.bar_label(
            bars,
            labels=[
                f"{value:.2f}"
                for value in values
            ],
            padding=5,
            fontsize=11,
            fontweight="bold"
        )

        ax.set_ylim(
            0,
            max(values) * 1.30 if max(values) > 0 else 1
        )

        self.format_axis(
            ax=ax,
            title="Navigation Path Quality",
            xlabel="Algorithm / Reference",
            ylabel="Mean Path Cost"
        )

        ax.set_axisbelow(True)

        overhead_labels = []

        for algorithm in algorithms:
            overhead = dataframe.loc[
                dataframe["algorithm"] == algorithm,
                "mean_path_overhead_pct"
            ].iloc[0]

            overhead_labels.append(
                f"{algorithm} = {overhead:.2f}%"
            )

        ax.text(
            0.5,
            -0.20,
            "Mean per-scenario path overhead:\n"
            + " | ".join(overhead_labels),
            transform=ax.transAxes,
            ha="center",
            fontsize=10
        )

        fig.tight_layout()

        self.save_figure(
            fig,
            "22_external_path_quality.png"
        )

        return fig

    def plot_external_runtime_wins(self, dataframe):

        algorithms = [
            algorithm
            for algorithm in self.ALGORITHMS
            if algorithm in dataframe[
                "comparison_algorithm"
            ].unique()
        ]

        if not algorithms:
            raise ValueError(
                "No algorithm comparison results available"
            )

        fig, axes = plt.subplots(
            1,
            len(algorithms),
            figsize=(7 * len(algorithms), 6),
            sharey=True,
            squeeze=False
        )

        axes = axes.ravel()

        for ax, algorithm in zip(axes, algorithms):

            algorithm_data = dataframe[
                dataframe["comparison_algorithm"]
                == algorithm
                ].sort_values("bucket_astar")

            buckets = algorithm_data[
                "bucket_astar"
            ].astype(str)

            alternative_wins = algorithm_data[
                "alternative_faster_count"
            ]

            other_cases = (
                    algorithm_data["navigation_problems"]
                    - alternative_wins
            )

            ax.bar(
                buckets,
                alternative_wins,
                color=self.ALGORITHM_COLORS[algorithm],
                label=f"{algorithm} Faster"
            )

            ax.bar(
                buckets,
                other_cases,
                bottom=alternative_wins,
                color=self.ASTAR_COLOR,
                label="Repeated A* Faster or Equal"
            )

            for i, (_, row) in enumerate(
                    algorithm_data.iterrows()):
                ax.text(
                    i,
                    row["navigation_problems"] + 0.2,
                    f"{row['alternative_faster_pct']:.1f}%",
                    ha="center",
                    fontweight="bold"
                )

            self.format_axis(
                ax=ax,
                title=f"{algorithm} vs. Repeated A*",
                xlabel="Scenario Bucket",
                ylabel="Number of Navigation Problems"
            )

            ax.set_ylim(
                0,
                max(
                    1,
                    dataframe[
                        "navigation_problems"
                    ].max() * 1.30
                )
            )

            ax.legend(frameon=False)

        fig.suptitle(
            "Runtime Advantage by Scenario Difficulty",
            fontsize=16,
            fontweight="bold"
        )

        fig.tight_layout(
            rect=[0, 0, 1, 0.92]
        )

        self.save_figure(
            fig,
            "23_external_runtime_wins.png"
        )

        return fig

    def plot_external_performance_distribution(
            self,
            dataframe):

        successful = dataframe[
            (dataframe["success_astar"] == True) &
            (dataframe["success_alternative"] == True)
            ].copy()

        algorithms = [
            algorithm
            for algorithm in self.ALGORITHMS
            if algorithm in successful[
                "comparison_algorithm"
            ].unique()
        ]

        if not algorithms:
            raise ValueError(
                "No successful paired scenarios"
            )

        fig, axes = plt.subplots(
            1,
            len(algorithms),
            figsize=(7 * len(algorithms), 6),
            sharex=True,
            sharey=True,
            squeeze=False
        )

        axes = axes.ravel()

        for ax, algorithm in zip(axes, algorithms):

            algorithm_data = successful[
                successful["comparison_algorithm"]
                == algorithm
                ]

            densities = sorted(
                algorithm_data[
                    "obstacle_density_astar"
                ].unique()
            )

            for density in densities:
                density_data = algorithm_data[
                    algorithm_data["obstacle_density_astar"]
                    == density
                    ]

                ax.scatter(
                    density_data["expansion_reduction_pct"],
                    density_data["planning_speedup"],
                    s=65,
                    alpha=0.8,
                    marker=self.ALGORITHM_MARKERS[algorithm],
                    color=self.DENSITY_COLORS.get(density),
                    edgecolors="white",
                    linewidths=0.6,
                    label=f"{density * 100:.0f}% Obstacles"
                )

            ax.axhline(
                y=1,
                color="gray",
                linestyle="--",
                label="Equal Runtime"
            )

            ax.axvline(
                x=0,
                color="gray",
                linestyle=":"
            )

            ax.set_yscale("log")

            self.format_axis(
                ax=ax,
                title=f"{algorithm} vs. Repeated A*",
                xlabel="State Expansion Reduction (%)",
                ylabel="Planning Speedup (×, Log Scale)"
            )

            ax.legend(frameon=False)

        fig.suptitle(
            "Individual Scenario Performance",
            fontsize=16,
            fontweight="bold"
        )

        fig.tight_layout(
            rect=[0, 0, 1, 0.92]
        )

        self.save_figure(
            fig,
            "24_external_performance_distribution.png"
        )

        return fig