from pathlib import Path

import matplotlib.pyplot as plt

from matplotlib.animation import FuncAnimation
from matplotlib.animation import PillowWriter

from simulation.robot import Robot
from visualization.grid_plot import GridPlot


class NavigationAnimation:

    def __init__(self):

        self.plotter = GridPlot()

        self.project_root = (
            Path(__file__).resolve().parents[1]
        )

        self.output_directory = (
            self.project_root / "results" / "plots"
        )

        self.output_directory.mkdir(
            parents=True,
            exist_ok=True
        )

    def build_frames(
            self,
            environment,
            start,
            goal,
            sensing_radius,
            result):

        replay_robot = Robot(
            environment=environment,
            start=start,
            goal=goal,
            sensing_radius=sensing_radius
        )

        frames = []

        history = result["planning_history"]

        history_index = 0
        active_plan = []

        planning_calls = 0
        cumulative_expansions = 0

        for step, position in enumerate(result["path"]):

            # Replay actual movement
            if step > 0:

                if not replay_robot.move(position):

                    raise RuntimeError(
                        f"Invalid replay movement: {position}"
                    )

            # Reconstruct sensor observations
            replay_robot.sense()

            replanned = False

            # Process planning events in recorded order
            while history_index < len(history):

                event = history[history_index]

                if event["robot_position"] != position:
                    break

                planning_calls += 1

                cumulative_expansions += (
                    event["expanded_nodes"]
                )

                active_plan = event["path"].copy()

                replanned = planning_calls > 1

                history_index += 1

            # Remove already traveled portion
            remaining_plan = []

            if position in active_plan:

                current_index = active_plan.index(
                    position
                )

                remaining_plan = active_plan[
                    current_index:
                ]

            frames.append({

                "step": step,

                "position": position,

                "known_map": (
                    replay_robot.known_map.copy()
                ),

                "traveled_path": (
                    replay_robot.path.copy()
                ),

                "planned_path": remaining_plan,

                "discovered_obstacles": len(
                    replay_robot.discovered_obstacles
                ),

                "planning_calls": planning_calls,

                "replanning_count": max(
                    0, planning_calls - 1
                ),

                "expanded_nodes": (
                    cumulative_expansions
                ),

                "replanned": replanned
            })

        return frames
    def animate(
            self,
            environment,
            start,
            goal,
            sensing_radius,
            result,
            filename,
            interval=500):

        frames = self.build_frames(
            environment=environment,
            start=start,
            goal=goal,
            sensing_radius=sensing_radius,
            result=result
        )

        algorithm = result["algorithm"]

        algorithm_colors = {
            "Repeated A*": self.plotter.ASTAR_COLOR,
            "D* Lite": self.plotter.DSTAR_COLOR,
            "Adaptive A*": self.plotter.ADAPTIVE_COLOR
        }

        path_color = algorithm_colors[algorithm]

        fig, axes = plt.subplots(
            1, 2,
            figsize=(12, 7)
        )

        def update(frame_index):

            frame = frames[frame_index]

            for ax in axes:
                ax.clear()

            # Ground truth
            self.plotter.draw_grid(
                ax=axes[0],
                grid=environment.grid,
                start=start,
                goal=goal,
                path=frame["traveled_path"],
                robot_position=frame["position"],
                title="Ground-Truth Environment",
                path_color=path_color
            )

            # Robot knowledge
            self.plotter.draw_grid(
                ax=axes[1],
                grid=frame["known_map"],
                start=start,
                goal=goal,
                path=frame["traveled_path"],
                robot_position=frame["position"],
                title="Robot's Known Environment",
                path_color=path_color
            )

            # Remaining planned path
            planned_path = frame["planned_path"]

            if planned_path:

                rows = [
                    position[0]
                    for position in planned_path
                ]

                cols = [
                    position[1]
                    for position in planned_path
                ]

                axes[1].plot(
                    cols,
                    rows,
                    linestyle="--",
                    color="#F59E0B",
                    linewidth=2,
                    alpha=0.9
                )

            if frame["position"] == goal:

                status = "GOAL REACHED"
                status_color = "#16A34A"

            elif frame_index == len(frames) - 1:

                status = result["termination_reason"]
                status_color = "#DC2626"

            elif frame["replanned"]:

                status = "REPLANNING"
                status_color = "#DC2626"

            else:

                status = "NAVIGATING"
                status_color = "#2563EB"

            fig.suptitle(
                f"{algorithm} | {status}",
                fontsize=16,
                fontweight="bold",
                color=status_color
            )

            metrics = (
                f"Step: {frame['step']}    |    "
                f"Position: {frame['position']}    |    "
                f"Replans: {frame['replanning_count']}\n"
                f"State expansions: "
                f"{frame['expanded_nodes']:,}    |    "
                f"Discovered obstacles: "
                f"{frame['discovered_obstacles']}\n"
                "Solid line: traveled path    |    "
                "Dashed line: remaining planned path"
            )

            axes[0].set_xlabel(
                metrics,
                fontsize=10,
                labelpad=15
            )

            return axes

        self.plotter.add_legend(
            fig,
            include_adaptive=(algorithm == "Adaptive A*")
        )

        fig.subplots_adjust(
            bottom=0.23,
            top=0.88,
            wspace=0.25
        )

        animation = FuncAnimation(
            fig,
            update,
            frames=len(frames),
            interval=interval,
            repeat=True
        )

        output_path = (
            self.output_directory / filename
        )

        animation.save(
            output_path,
            writer=PillowWriter(
                fps=1000 / interval
            ),
            dpi=120
        )

        print("Animation saved to:", output_path)

        plt.close(fig)

        return output_path