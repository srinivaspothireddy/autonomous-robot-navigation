
import matplotlib.pyplot as plt

from simulation.environment import GridEnvironment
from simulation.robot import Robot
from simulation.simulator import Simulator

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

    start = (0, 0)
    goal = (9, 9)

    # Independent environments
    astar_environment = GridEnvironment(
        rows=10,
        cols=10,
        obstacles=obstacles
    )

    dstar_environment = GridEnvironment(
        rows=10,
        cols=10,
        obstacles=obstacles
    )

    adaptive_environment = GridEnvironment(
        rows=10,
        cols=10,
        obstacles=obstacles
    )

    # Independent robots
    astar_robot = Robot(
        environment=astar_environment,
        start=start,
        goal=goal,
        sensing_radius=1
    )

    dstar_robot = Robot(
        environment=dstar_environment,
        start=start,
        goal=goal,
        sensing_radius=1
    )

    adaptive_robot = Robot(
        environment=adaptive_environment,
        start=start,
        goal=goal,
        sensing_radius=1
    )

    # Run Repeated A*
    astar_simulator = Simulator(astar_robot)

    astar_result = (
        astar_simulator.run_repeated_astar(
            verbose=False
        )
    )

    # Run D* Lite
    dstar_simulator = Simulator(dstar_robot)

    dstar_result = (
        dstar_simulator.run_dstar_lite(
            verbose=False
        )
    )

    # Run Adaptive A*
    adaptive_simulator = Simulator(adaptive_robot)

    adaptive_result = (
        adaptive_simulator.run_adaptive_astar(
            verbose=False
        )
    )

    results = [
        astar_result,
        dstar_result,
        adaptive_result
    ]

    # Capture final sensor observations for visualization
    astar_robot.sense()
    dstar_robot.sense()
    adaptive_robot.sense()

    # Print measured results
    for result in results:

        print("\n" + "=" * 60)

        print("Algorithm:", result["algorithm"])
        print("Success:", result["success"])

        print(
            "Termination reason:",
            result["termination_reason"]
        )

        print("Path cost:", result["path_cost"])
        print("Planning calls:", result["planning_calls"])
        print("Replanning count:", result["replanning_count"])
        print("Expanded nodes:", result["expanded_nodes"])
        print("Generated nodes:", result["generated_nodes"])

        print(
            "Planning time:",
            round(result["planning_time"] * 1000, 4),
            "ms"
        )

        print(
            "Simulation time:",
            round(result["simulation_time"] * 1000, 4),
            "ms"
        )

        print(
            "Discovered obstacles:",
            result["discovered_obstacles"]
        )

        print("Path:", result["path"])

    # Print Adaptive A* heuristic learning history
    print("\n" + "=" * 60)
    print("ADAPTIVE A* HEURISTIC LEARNING")
    print("=" * 60)

    for event in adaptive_result["planning_history"]:

        print(
            f"Planning call: {event['planning_call']} | "
            f"Position: {event['robot_position']} | "
            f"Path cost: {event['path_cost']} | "
            f"Expanded: {event['expanded_nodes']} | "
            f"Cache size: {event['heuristic_cache_size']}"
        )

    # Comparative performance summary
    print("\n" + "=" * 90)
    print("THREE-ALGORITHM PERFORMANCE COMPARISON")
    print("=" * 90)

    print(
        f"{'Metric':<30}"
        f"{'Repeated A*':>18}"
        f"{'D* Lite':>18}"
        f"{'Adaptive A*':>18}"
    )

    print("-" * 84)

    metrics = [
        ("Success", "success"),
        ("Path cost", "path_cost"),
        ("Planning calls", "planning_calls"),
        ("Replanning count", "replanning_count"),
        ("Expanded nodes", "expanded_nodes"),
        ("Generated nodes", "generated_nodes"),
        ("Discovered obstacles", "discovered_obstacles")
    ]

    for label, key in metrics:

        values = [
            str(result[key])
            for result in results
        ]

        print(
            f"{label:<30}"
            f"{values[0]:>18}"
            f"{values[1]:>18}"
            f"{values[2]:>18}"
        )

    for label, key in [
        ("Planning time (ms)", "planning_time"),
        ("Simulation time (ms)", "simulation_time")
    ]:

        values = [
            result[key] * 1000
            for result in results
        ]

        print(
            f"{label:<30}"
            f"{values[0]:>18.4f}"
            f"{values[1]:>18.4f}"
            f"{values[2]:>18.4f}"
        )

    print("-" * 84)

    # Compare against Repeated A* baseline
    print("\nPERFORMANCE AGAINST REPEATED A*")

    for result in [dstar_result, adaptive_result]:

        print(f"\n{result['algorithm']}:")

        if astar_result["expanded_nodes"] > 0:

            expansion_reduction = (
                1 - result["expanded_nodes"]
                / astar_result["expanded_nodes"]
            ) * 100

            print(
                "Expansion reduction:",
                f"{expansion_reduction:.2f}%"
            )

        if astar_result["generated_nodes"] > 0:

            generation_reduction = (
                1 - result["generated_nodes"]
                / astar_result["generated_nodes"]
            ) * 100

            print(
                "Generation reduction:",
                f"{generation_reduction:.2f}%"
            )

        if result["planning_time"] > 0:

            speedup = (
                astar_result["planning_time"]
                / result["planning_time"]
            )

            print(
                "Planning speedup:",
                f"{speedup:.2f}x"
            )

    # Generate research figures
    plotter = GridPlot()

    plotter.plot_navigation_comparison(
        environment=astar_environment,
        start=start,
        goal=goal,
        astar_result=astar_result,
        dstar_result=dstar_result,
        adaptive_result=adaptive_result
    )

    plotter.plot_knowledge_comparison(
        environment=astar_environment,
        astar_robot=astar_robot,
        dstar_robot=dstar_robot,
        adaptive_robot=adaptive_robot
    )

    plt.show()


if __name__ == "__main__":
    main()
