from simulation.environment import GridEnvironment
from simulation.robot import Robot
from simulation.simulator import Simulator

from visualization.animation import NavigationAnimation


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

    start = (0, 0)
    goal = (9, 9)

    sensing_radius = 1

    animator = NavigationAnimation()

    algorithms = [
        "Repeated A*",
        "D* Lite",
        "Adaptive A*"
    ]

    for algorithm in algorithms:

        environment = GridEnvironment(
            rows=10,
            cols=10,
            obstacles=obstacles
        )

        robot = Robot(
            environment=environment,
            start=start,
            goal=goal,
            sensing_radius=sensing_radius
        )

        simulator = Simulator(robot)

        if algorithm == "Repeated A*":

            result = simulator.run_repeated_astar(
                verbose=False
            )

            filename = "25_repeated_astar_navigation.gif"

        elif algorithm == "D* Lite":

            result = simulator.run_dstar_lite(
                verbose=False
            )

            filename = "26_dstar_lite_navigation.gif"

        elif algorithm == "Adaptive A*":

            result = simulator.run_adaptive_astar(
                verbose=False
            )

            filename = "27_adaptive_astar_navigation.gif"

        else:

            raise ValueError(
                f"Unsupported algorithm: {algorithm}"
            )

        print("\nAlgorithm:", algorithm)
        print("Success:", result["success"])
        print("Path cost:", result["path_cost"])
        print("Replans:", result["replanning_count"])
        print("Expansions:", result["expanded_nodes"])

        animator.animate(
            environment=environment,
            start=start,
            goal=goal,
            sensing_radius=sensing_radius,
            result=result,
            filename=filename,
            interval=500
        )

    print("\nNavigation animations completed!")


if __name__ == "__main__":
    main()