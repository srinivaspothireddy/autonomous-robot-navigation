from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

from simulation.robot import Robot
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Patch
from matplotlib.lines import Line2D


class GridPlot:

    UNKNOWN_COLOR = "#CBD5E1"
    FREE_COLOR = "#FFFFFF"
    OBSTACLE_COLOR = "#252B35"

    START_COLOR = "#16A34A"
    GOAL_COLOR = "#DC2626"

    ASTAR_COLOR = "#2563EB"
    DSTAR_COLOR = "#0D9488"
    ADAPTIVE_COLOR = "#7C3AED"

    ROBOT_COLOR = "#F59E0B"

    def __init__(self):

        self.cmap = ListedColormap([
            self.UNKNOWN_COLOR,
            self.FREE_COLOR,
            self.OBSTACLE_COLOR
        ])

        self.norm = BoundaryNorm(
            [-1.5, -0.5, 0.5, 1.5],
            self.cmap.N
        )

    def draw_grid(
            self,
            ax,
            grid,
            start=None,
            goal=None,
            path=None,
            robot_position=None,
            title="Grid Environment",
            path_color=None):

        rows, cols = grid.shape

        if path_color is None:
            path_color = self.ASTAR_COLOR

        # Display the grid
        ax.imshow(
            grid,
            cmap=self.cmap,
            norm=self.norm,
            origin="upper",
            interpolation="nearest"
        )

        # Draw individual cell boundaries
        # only for smaller environments
        if rows <= 50 and cols <= 50:

            ax.set_xticks(
                np.arange(-0.5, cols, 1),
                minor=True
            )

            ax.set_yticks(
                np.arange(-0.5, rows, 1),
                minor=True
            )

            ax.grid(
                which="minor",
                color="#94A3B8",
                linewidth=0.4,
                alpha=0.6
            )

        # Draw robot trajectory
        if path is not None and len(path) > 0:

            path_rows = [
                position[0] for position in path
            ]

            path_cols = [
                position[1] for position in path
            ]

            ax.plot(
                path_cols,
                path_rows,
                color=path_color,
                linewidth=2,
                alpha=0.9,
                zorder=3
            )

        # Draw start position
        if start is not None:

            ax.scatter(
                start[1],
                start[0],
                color=self.START_COLOR,
                s=100,
                edgecolors="white",
                linewidths=1,
                zorder=5
            )

        # Draw goal position
        if goal is not None:

            ax.scatter(
                goal[1],
                goal[0],
                color=self.GOAL_COLOR,
                marker="*",
                s=180,
                edgecolors="white",
                linewidths=1,
                zorder=5
            )

        # Draw current robot position
        if robot_position is not None:

            ax.scatter(
                robot_position[1],
                robot_position[0],
                color=self.ROBOT_COLOR,
                marker="D",
                s=70,
                edgecolors="black",
                linewidths=0.8,
                zorder=6
            )

        ax.set_title(
            title,
            fontsize=12,
            fontweight="bold"
        )

        ax.set_xlabel("Column")
        ax.set_ylabel("Row")

        ax.tick_params(
            which="minor",
            bottom=False,
            left=False
        )

        ax.set_aspect("equal")

    def add_legend(self, fig, include_adaptive=False):

        handles = [

            Patch(
                facecolor=self.UNKNOWN_COLOR,
                edgecolor="gray",
                label="Unknown"
            ),

            Patch(
                facecolor=self.FREE_COLOR,
                edgecolor="gray",
                label="Free"
            ),

            Patch(
                facecolor=self.OBSTACLE_COLOR,
                label="Obstacle"
            ),

            Line2D(
                [0], [0],
                marker="o",
                color="none",
                markerfacecolor=self.START_COLOR,
                markeredgecolor=self.START_COLOR,
                markersize=8,
                label="Start"
            ),

            Line2D(
                [0], [0],
                marker="*",
                color="none",
                markerfacecolor=self.GOAL_COLOR,
                markeredgecolor=self.GOAL_COLOR,
                markersize=12,
                label="Goal"
            ),

            Line2D(
                [0], [0],
                marker="D",
                color="none",
                markerfacecolor=self.ROBOT_COLOR,
                markeredgecolor="black",
                markersize=7,
                label="Robot"
            ),

            Line2D(
                [0], [0],
                color=self.ASTAR_COLOR,
                linewidth=2,
                label="Repeated A*"
            ),

            Line2D(
                [0], [0],
                color=self.DSTAR_COLOR,
                linewidth=2,
                label="D* Lite"
            )
        ]

        if include_adaptive:
            handles.append(
                Line2D(
                    [0], [0],
                    color=self.ADAPTIVE_COLOR,
                    linewidth=2,
                    label="Adaptive A*"
                )
            )

        fig.legend(
            handles=handles,
            loc="lower center",
            ncol=5 if include_adaptive else 4,
            fontsize=9,
            frameon=False
        )

    def save_figure(self, fig, filename):

        project_root = Path(
            __file__
        ).resolve().parents[1]

        output_directory = (
            project_root / "results" / "plots"
        )

        output_directory.mkdir(
            parents=True,
            exist_ok=True
        )

        output_path = output_directory / filename

        fig.savefig(
            output_path,
            dpi=300,
            bbox_inches="tight",
            facecolor="white"
        )

        print("Plot saved to:", output_path)

        return output_path

    def plot_navigation_comparison(
            self,
            environment,
            start,
            goal,
            astar_result,
            dstar_result,
            adaptive_result=None):

        results = [
            (astar_result, self.ASTAR_COLOR),
            (dstar_result, self.DSTAR_COLOR)
        ]

        if adaptive_result is not None:
            results.append(
                (adaptive_result, self.ADAPTIVE_COLOR)
            )

        fig, axes = plt.subplots(
            1,
            len(results),
            figsize=(6 * len(results), 7)
        )

        for ax, (result, color) in zip(axes, results):
            self.draw_grid(
                ax=ax,
                grid=environment.grid,
                start=start,
                goal=goal,
                path=result["path"],
                title=result["algorithm"],
                path_color=color
            )

            status = (
                "Goal reached"
                if result["success"]
                else result["termination_reason"]
            )

            metrics = (
                f"Status: {status}\n"
                f"Path cost: {result['path_cost']}\n"
                f"Replanning events: "
                f"{result['replanning_count']}\n"
                f"State expansions: "
                f"{result['expanded_nodes']:,}\n"
                f"Planning time: "
                f"{result['planning_time'] * 1000:.3f} ms"
            )

            ax.text(
                0.5,
                -0.15,
                metrics,
                transform=ax.transAxes,
                ha="center",
                va="top",
                fontsize=10,
                linespacing=1.5
            )

        algorithm_names = " vs. ".join(
            result["algorithm"]
            for result, _ in results
        )

        fig.suptitle(
            f"Autonomous Navigation: {algorithm_names}",
            fontsize=16,
            fontweight="bold"
        )

        self.add_legend(
            fig,
            include_adaptive=adaptive_result is not None
        )

        fig.tight_layout(
            rect=[0, 0.22, 1, 0.93]
        )

        self.save_figure(
            fig,
            "02_navigation_comparison.png"
        )

        return fig

    def plot_knowledge_comparison(
            self,
            environment,
            astar_robot,
            dstar_robot,
            adaptive_robot=None):

        robots = [
            (astar_robot, "Repeated A*", self.ASTAR_COLOR),
            (dstar_robot, "D* Lite", self.DSTAR_COLOR)
        ]

        if adaptive_robot is not None:
            robots.append(
                (
                    adaptive_robot,
                    "Adaptive A*",
                    self.ADAPTIVE_COLOR
                )
            )

        number_of_panels = len(robots) + 1

        fig, axes = plt.subplots(
            1,
            number_of_panels,
            figsize=(5.5 * number_of_panels, 6)
        )

        # Ground-truth environment
        self.draw_grid(
            ax=axes[0],
            grid=environment.grid,
            start=astar_robot.start,
            goal=astar_robot.goal,
            title="Ground-Truth Environment"
        )

        for ax, (robot, algorithm, color) in zip(
                axes[1:], robots):
            known_cells = int(
                np.count_nonzero(
                    robot.known_map != Robot.UNKNOWN
                )
            )

            total_cells = robot.known_map.size

            coverage = (
                               known_cells / total_cells
                       ) * 100

            self.draw_grid(
                ax=ax,
                grid=robot.known_map,
                start=robot.start,
                goal=robot.goal,
                path=robot.path,
                title=f"{algorithm} — Final Knowledge",
                path_color=color
            )

            metrics = (
                f"Known cells: {known_cells}/{total_cells}\n"
                f"Map coverage: {coverage:.1f}%\n"
                f"Discovered obstacles: "
                f"{len(robot.discovered_obstacles)}"
            )

            ax.text(
                0.5,
                -0.15,
                metrics,
                transform=ax.transAxes,
                ha="center",
                va="top",
                fontsize=10
            )

        fig.suptitle(
            "Environment Knowledge After Autonomous Navigation",
            fontsize=16,
            fontweight="bold"
        )

        self.add_legend(
            fig,
            include_adaptive=adaptive_robot is not None
        )

        fig.tight_layout(
            rect=[0, 0.18, 1, 0.93]
        )

        self.save_figure(
            fig,
            "03_final_knowledge_comparison.png"
        )

        return fig