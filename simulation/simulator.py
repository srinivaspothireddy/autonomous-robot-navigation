
import time

from collections import deque

from algorithms.astar import AStar
from algorithms.dstar_lite import DStarLite
from algorithms.adaptive_astar import AdaptiveAStar

class Simulator:

    def __init__(self, robot, max_steps=10000):

        self.robot = robot
        self.max_steps = max_steps

    def is_path_blocked(self, path):
        """
        Check whether the remaining planned path
        contains any discovered obstacles.
        """

        for position in path:

            if self.robot.planning_map.is_blocked(
                position
            ):
                return True

        return False

    def run_repeated_astar(self, verbose=True):
        """
        Execute autonomous navigation using Repeated A*.
        """

        planner = AStar()

        simulation_start = time.perf_counter()

        # Remaining planned path
        planned_path = deque()

        # Cumulative performance metrics
        planning_calls = 0
        total_expanded_nodes = 0
        total_generated_nodes = 0
        total_planning_time = 0.0

        # Navigation metrics
        steps = 0
        success = False
        termination_reason = ""

        # Store individual planning events
        planning_history = []

        while not self.robot.reached_goal():

            # Prevent unlimited navigation
            if steps >= self.max_steps:

                termination_reason = "Maximum steps reached"

                break

            # PHASE 1: Sense surroundings
            changed_cells = self.robot.sense()

            if verbose and changed_cells:

                print(
                    "Discovered changes:",
                    changed_cells
                )

            # PHASE 2: Determine whether replanning is needed
            if (
                not planned_path
                or self.is_path_blocked(planned_path)
            ):

                planning_calls += 1

                # PHASE 3: Run A* search
                result = planner.plan(
                    self.robot.planning_map,
                    self.robot.position,
                    self.robot.goal
                )

                # Accumulate performance metrics
                total_expanded_nodes += (
                    result["expanded_nodes"]
                )

                total_generated_nodes += (
                    result["generated_nodes"]
                )

                total_planning_time += (
                    result["planning_time"]
                )

                # Record this planning event
                planning_history.append({
                    "planning_call": planning_calls,
                    "robot_position": self.robot.position,
                    "changed_cells": changed_cells.copy(),
                    "success": result["success"],
                    "path": result["path"].copy(),
                    "path_cost": result["path_cost"],
                    "expanded_nodes": result["expanded_nodes"],
                    "generated_nodes": result["generated_nodes"],
                    "planning_time": result["planning_time"]
                })

                if verbose:

                    print(
                        f"\nPlanning call #{planning_calls}"
                    )

                    print(
                        "Robot position:",
                        self.robot.position
                    )

                    print(
                        "Planned path:",
                        result["path"]
                    )

                    print(
                        "Planned path cost:",
                        result["path_cost"]
                    )

                    print(
                        "Expanded nodes:",
                        result["expanded_nodes"]
                    )

                # No feasible path exists
                if not result["success"]:

                    termination_reason = "No feasible path"

                    break

                # Exclude robot's current position
                planned_path = deque(
                    result["path"][1:]
                )

            # Defensive check
            if not planned_path:

                termination_reason = "Empty planned path"

                break

            # PHASE 4: Execute next movement
            next_position = planned_path.popleft()

            moved = self.robot.move(next_position)

            if not moved:

                termination_reason = "Movement failed"

                break

            steps += 1

            if verbose:

                print(
                    f"Step {steps}: "
                    f"Robot moved to {self.robot.position}"
                )

        # PHASE 5: Determine navigation outcome
        if self.robot.reached_goal():

            success = True

            termination_reason = "Goal reached"

        total_simulation_time = (
            time.perf_counter() - simulation_start
        )

        # Return final navigation results
        return {
            "algorithm": "Repeated A*",
            "success": success,
            "termination_reason": termination_reason,
            "path": self.robot.path.copy(),
            "path_cost": self.robot.get_path_cost(),
            "steps": steps,
            "planning_calls": planning_calls,
            "replanning_count": max(0, planning_calls - 1),
            "expanded_nodes": total_expanded_nodes,
            "generated_nodes": total_generated_nodes,
            "planning_time": total_planning_time,
            "simulation_time": total_simulation_time,
            "discovered_obstacles": len(
                self.robot.discovered_obstacles
            ),
            "planning_history": planning_history
        }

    def run_dstar_lite(self, verbose=True):
        """
        Execute autonomous navigation using D* Lite.
        """

        simulation_start = time.perf_counter()

        # Initialize persistent planner once
        initialization_start = time.perf_counter()

        planner = DStarLite(
            planning_map=self.robot.planning_map,
            start=self.robot.position,
            goal=self.robot.goal
        )

        initialization_time = (
            time.perf_counter()
            - initialization_start
        )

        initial_generated_nodes = (
            planner.generated_nodes
        )

        # Remaining planned path
        planned_path = deque()

        # Accumulate all unprocessed cost changes
        pending_changes = set()

        # Cumulative performance metrics
        planning_calls = 0
        total_expanded_nodes = 0
        total_generated_nodes = 0
        total_planning_time = 0.0

        # Navigation metrics
        steps = 0
        success = False
        termination_reason = ""

        planning_history = []

        while not self.robot.reached_goal():

            # Prevent unlimited navigation
            if steps >= self.max_steps:

                termination_reason = "Maximum steps reached"

                break

            # PHASE 1: Sense surroundings
            changed_cells = self.robot.sense()

            pending_changes.update(changed_cells)

            if verbose and changed_cells:

                print(
                    "Discovered changes:",
                    changed_cells
                )

            # PHASE 2: Determine whether repair is needed
            if (
                not planned_path
                or self.is_path_blocked(planned_path)
            ):

                planning_calls += 1

                processed_changes = sorted(
                    pending_changes
                )

                # PHASE 3: Incremental search repair
                result = planner.plan(
                    new_start=self.robot.position,
                    changed_cells=processed_changes
                )

                # Include initial planner setup
                # in the first planning call
                if planning_calls == 1:

                    result["planning_time"] += (
                        initialization_time
                    )

                    result["generated_nodes"] += (
                        initial_generated_nodes
                    )

                pending_changes.clear()

                # Accumulate performance metrics
                total_expanded_nodes += (
                    result["expanded_nodes"]
                )

                total_generated_nodes += (
                    result["generated_nodes"]
                )

                total_planning_time += (
                    result["planning_time"]
                )

                # Record planning event
                planning_history.append({
                    "planning_call": planning_calls,
                    "robot_position": self.robot.position,
                    "changed_cells": changed_cells.copy(),
                    "processed_changes": processed_changes,
                    "success": result["success"],
                    "path": result["path"].copy(),
                    "path_cost": result["path_cost"],
                    "expanded_nodes": result["expanded_nodes"],
                    "generated_nodes": result["generated_nodes"],
                    "planning_time": result["planning_time"],
                    "km": planner.km
                })

                if verbose:

                    print(
                        f"\nPlanning call #{planning_calls}"
                    )

                    print(
                        "Robot position:",
                        self.robot.position
                    )

                    print(
                        "Processed changes:",
                        processed_changes
                    )

                    print(
                        "Planned path:",
                        result["path"]
                    )

                    print(
                        "Planned path cost:",
                        result["path_cost"]
                    )

                    print(
                        "Expanded nodes:",
                        result["expanded_nodes"]
                    )

                    print(
                        "Key modifier:",
                        planner.km
                    )

                # No feasible path exists
                if not result["success"]:

                    termination_reason = "No feasible path"

                    break

                # Exclude current robot position
                planned_path = deque(
                    result["path"][1:]
                )

            # Defensive check
            if not planned_path:

                termination_reason = "Empty planned path"

                break

            # PHASE 4: Execute next movement
            next_position = planned_path.popleft()

            moved = self.robot.move(next_position)

            if not moved:

                termination_reason = "Movement failed"

                break

            steps += 1

            if verbose:

                print(
                    f"Step {steps}: "
                    f"Robot moved to {self.robot.position}"
                )

        # PHASE 5: Determine navigation outcome
        if self.robot.reached_goal():

            success = True

            termination_reason = "Goal reached"

        total_simulation_time = (
            time.perf_counter() - simulation_start
        )

        return {
            "algorithm": "D* Lite",
            "success": success,
            "termination_reason": termination_reason,
            "path": self.robot.path.copy(),
            "path_cost": self.robot.get_path_cost(),
            "steps": steps,
            "planning_calls": planning_calls,
            "replanning_count": max(0, planning_calls - 1),
            "expanded_nodes": total_expanded_nodes,
            "generated_nodes": total_generated_nodes,
            "planning_time": total_planning_time,
            "simulation_time": total_simulation_time,
            "discovered_obstacles": len(
                self.robot.discovered_obstacles
            ),
            "planning_history": planning_history
        }


    def run_adaptive_astar(self, verbose=True):
        """
        Execute autonomous navigation using Adaptive A*.
        """

        # Initialize persistent planner once
        planner = AdaptiveAStar()

        simulation_start = time.perf_counter()

        # Remaining planned path
        planned_path = deque()

        # Cumulative performance metrics
        planning_calls = 0
        total_expanded_nodes = 0
        total_generated_nodes = 0
        total_planning_time = 0.0

        # Navigation metrics
        steps = 0
        success = False
        termination_reason = ""

        # Store individual planning events
        planning_history = []

        while not self.robot.reached_goal():

            # Prevent unlimited navigation
            if steps >= self.max_steps:

                termination_reason = "Maximum steps reached"

                break

            # PHASE 1: Sense surroundings
            changed_cells = self.robot.sense()

            if verbose and changed_cells:

                print(
                    "Discovered changes:",
                    changed_cells
                )

            # PHASE 2: Determine whether replanning is needed
            if (
                not planned_path
                or self.is_path_blocked(planned_path)
            ):

                planning_calls += 1

                # PHASE 3: Run Adaptive A* search
                result = planner.plan(
                    self.robot.planning_map,
                    self.robot.position,
                    self.robot.goal
                )

                # Accumulate performance metrics
                total_expanded_nodes += (
                    result["expanded_nodes"]
                )

                total_generated_nodes += (
                    result["generated_nodes"]
                )

                total_planning_time += (
                    result["planning_time"]
                )

                # Record this planning event
                planning_history.append({
                    "planning_call": planning_calls,
                    "robot_position": self.robot.position,
                    "changed_cells": changed_cells.copy(),
                    "success": result["success"],
                    "path": result["path"].copy(),
                    "path_cost": result["path_cost"],
                    "expanded_nodes": result["expanded_nodes"],
                    "generated_nodes": result["generated_nodes"],
                    "planning_time": result["planning_time"],
                    "heuristic_cache_size": len(
                        planner.heuristic_cache
                    )
                })

                if verbose:

                    print(
                        f"\nPlanning call #{planning_calls}"
                    )

                    print(
                        "Robot position:",
                        self.robot.position
                    )

                    print(
                        "Planned path:",
                        result["path"]
                    )

                    print(
                        "Planned path cost:",
                        result["path_cost"]
                    )

                    print(
                        "Expanded nodes:",
                        result["expanded_nodes"]
                    )

                    print(
                        "Learned heuristic states:",
                        len(planner.heuristic_cache)
                    )

                # No feasible path exists
                if not result["success"]:

                    termination_reason = "No feasible path"

                    break

                # Exclude robot's current position
                planned_path = deque(
                    result["path"][1:]
                )

            # Defensive check
            if not planned_path:

                termination_reason = "Empty planned path"

                break

            # PHASE 4: Execute next movement
            next_position = planned_path.popleft()

            moved = self.robot.move(next_position)

            if not moved:

                termination_reason = "Movement failed"

                break

            steps += 1

            if verbose:

                print(
                    f"Step {steps}: "
                    f"Robot moved to {self.robot.position}"
                )

        # PHASE 5: Determine navigation outcome
        if self.robot.reached_goal():

            success = True

            termination_reason = "Goal reached"

        total_simulation_time = (
            time.perf_counter() - simulation_start
        )

        # Return final navigation results
        return {
            "algorithm": "Adaptive A*",
            "success": success,
            "termination_reason": termination_reason,
            "path": self.robot.path.copy(),
            "path_cost": self.robot.get_path_cost(),
            "steps": steps,
            "planning_calls": planning_calls,
            "replanning_count": max(0, planning_calls - 1),
            "expanded_nodes": total_expanded_nodes,
            "generated_nodes": total_generated_nodes,
            "planning_time": total_planning_time,
            "simulation_time": total_simulation_time,
            "discovered_obstacles": len(
                self.robot.discovered_obstacles
            ),
            "planning_history": planning_history
        }
