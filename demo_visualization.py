import matplotlib.pyplot as plt

from simulation.environment import GridEnvironment
from simulation.robot import Robot
from visualization.grid_plot import GridPlot


def main():

    obstacles = [
        (1, 3),
        (2, 3),
        (3, 3),
        (4, 3),
        (4, 5),
        (4, 6),
        (4, 7),
        (5, 7),
        (6, 7),
        (7, 2),
        (7, 3),
        (7, 4),
        (3, 0),
        (3, 1),
        (3, 2),
        (9, 5),
        (8, 5)
    ]

    environment = GridEnvironment(
        rows=10,
        cols=10,
        obstacles=obstacles
    )

    start = (0, 0)
    goal = (9, 9)

    robot = Robot(
        environment=environment,
        start=start,
        goal=goal,
        sensing_radius=1
    )

    # Perform initial sensing
    robot.sense()

    # Move the robot manually
    movements = [
        (1, 0),
        (2, 0),
        (2, 1),
        (2, 2)
    ]

    for position in movements:

        if not robot.move(position):
            raise RuntimeError(
                f"Invalid movement: {position}"
            )

        robot.sense()

    plotter = GridPlot()

    fig, axes = plt.subplots(
        1,
        2,
        figsize=(12, 6)
    )

    # Ground-truth environment
    plotter.draw_grid(
        ax=axes[0],
        grid=environment.grid,
        start=start,
        goal=goal,
        path=robot.path,
        robot_position=robot.position,
        title="Ground-Truth Environment"
    )

    # Robot's current knowledge
    plotter.draw_grid(
        ax=axes[1],
        grid=robot.known_map,
        start=start,
        goal=goal,
        path=robot.path,
        robot_position=robot.position,
        title="Robot's Partially Known Environment"
    )

    fig.suptitle(
        "Autonomous Navigation in a Partially Unknown Environment",
        fontsize=15,
        fontweight="bold"
    )

    plotter.add_legend(fig)

    fig.tight_layout(
        rect=[0, 0.12, 1, 0.93]
    )

    plotter.save_figure(
        fig,
        "01_environment_and_robot_knowledge.png"
    )

    plt.show()


if __name__ == "__main__":
    main()