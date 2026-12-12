
import heapq
import time

from itertools import count


class AStar:

    def heuristic(self, state, goal):
        """
        Manhattan distance heuristic.
        """

        row1, col1 = state
        row2, col2 = goal

        return abs(row1 - row2) + abs(col1 - col2)

    def reconstruct_path(self, parent, goal):
        """
        Reconstruct the path from goal to start.
        """

        path = [goal]
        current = goal

        while current in parent:

            current = parent[current]

            path.append(current)

        path.reverse()

        return path

    def plan(self, planning_map, start, goal):
        """
        Execute A* search on the robot's planning map.

        Return the computed path and performance metrics.
        """

        start_time = time.perf_counter()

        # Priority queue
        open_list = []

        # Tie-breaking counter
        counter = count()

        # Expanded states
        closed_set = set()

        # Actual accumulated costs
        g_cost = {start: 0}

        # Parent pointers for path reconstruction
        parent = {}

        # Performance metrics
        expanded_nodes = 0
        generated_nodes = 0

        # Validate start and goal
        if (not planning_map.is_free(start)
                or not planning_map.is_free(goal)):

            return {
                "success": False,
                "path": [],
                "path_cost": float("inf"),
                "expanded_nodes": 0,
                "generated_nodes": 0,
                "planning_time": (
                    time.perf_counter() - start_time
                )
            }

        # Calculate initial heuristic
        h_start = self.heuristic(start, goal)

        # Push the starting state
        heapq.heappush(
            open_list,
            (h_start, next(counter), 0, start)
        )

        generated_nodes += 1

        while open_list:

            # Pop state with lowest f(n)
            f, _, current_g, current = heapq.heappop(
                open_list
            )

            # Skip outdated priority queue entries
            if current_g != g_cost.get(
                current, float("inf")
            ):
                continue

            # Skip already expanded states
            if current in closed_set:
                continue

            # Check whether goal is reached
            if current == goal:

                path = self.reconstruct_path(
                    parent, goal
                )

                return {
                    "success": True,
                    "path": path,
                    "path_cost": g_cost[goal],
                    "expanded_nodes": expanded_nodes,
                    "generated_nodes": generated_nodes,
                    "planning_time": (
                        time.perf_counter() - start_time
                    )
                }

            # Mark current state as expanded
            closed_set.add(current)

            expanded_nodes += 1

            # Explore traversable neighbors
            for neighbor in planning_map.get_neighbors(
                current
            ):

                step_cost = planning_map.get_cost(
                    current, neighbor
                )

                tentative_g = (
                    g_cost[current] + step_cost
                )

                # Check whether a better path is found
                if tentative_g < g_cost.get(
                    neighbor, float("inf")
                ):

                    g_cost[neighbor] = tentative_g

                    parent[neighbor] = current

                    h = self.heuristic(
                        neighbor, goal
                    )

                    f = tentative_g + h

                    heapq.heappush(
                        open_list,
                        (
                            f,
                            next(counter),
                            tentative_g,
                            neighbor
                        )
                    )

                    generated_nodes += 1

        # No feasible path found
        return {
            "success": False,
            "path": [],
            "path_cost": float("inf"),
            "expanded_nodes": expanded_nodes,
            "generated_nodes": generated_nodes,
            "planning_time": (
                time.perf_counter() - start_time
            )
        }
