import numpy as np

from simulation.environment import GridEnvironment

class Robot:

    UNKNOWN = -1
    FREE = 0
    BLOCKED = 1

    def __init__(self, environment, start, goal,
                 sensing_radius=1):

        if not environment.is_free(start):
            raise ValueError("Invalid start position")

        if not environment.is_free(goal):
            raise ValueError("Invalid goal position")

        if sensing_radius < 1:
            raise ValueError("Sensing radius must be at least 1")

        # Actual physical environment
        self.environment = environment

        self.start = start
        self.goal = goal
        self.position = start
        self.sensing_radius = sensing_radius

        # Initially, all cells are unknown
        self.known_map = np.full(
            (environment.rows, environment.cols),
            self.UNKNOWN,
            dtype=np.int8
        )

        # Planning assumption: unknown cells are free
        self.planning_map = GridEnvironment(
            environment.rows,
            environment.cols
        )

        # Record actual robot movement
        self.path = [start]

        # Record discovered obstacles
        self.discovered_obstacles = set()

    def sense(self):
        """
        Observe cells within the sensing radius.

        Update the known map and planning map.

        Return cells whose planning costs have changed.
        """

        changed_cells = []

        row, col = self.position
        radius = self.sensing_radius

        for dr in range(-radius, radius + 1):

            for dc in range(-radius, radius + 1):

                # Manhattan-distance sensing radius
                if abs(dr) + abs(dc) > radius:
                    continue

                cell = (row + dr, col + dc)

                if not self.environment.is_valid(cell):
                    continue

                actual_value = self.environment.grid[cell]

                previous_planning_value = (
                    self.planning_map.grid[cell]
                )

                # Update robot's observed knowledge
                self.known_map[cell] = actual_value

                # Update the planner's map
                if actual_value == self.BLOCKED:

                    self.planning_map.add_obstacle(cell)
                    self.discovered_obstacles.add(cell)

                else:

                    self.planning_map.remove_obstacle(cell)
                    self.discovered_obstacles.discard(cell)

                # Record changes relevant to replanning
                if actual_value != previous_planning_value:
                    changed_cells.append(cell)

        return changed_cells

    def move(self, next_position):
        """
        Move the robot to an adjacent traversable cell.
        """

        cost = self.environment.get_cost(
            self.position,
            next_position
        )

        if cost == float("inf"):
            return False

        self.position = next_position

        self.path.append(next_position)

        return True

    def reached_goal(self):
        """
        Check whether the robot has reached its goal.
        """
        return self.position == self.goal

    def get_path_cost(self):
        """
        Return the actual traveled path cost.

        Every valid movement has unit cost.
        """
        return len(self.path) - 1

    def display_known_map(self):
        """
        Display the robot's observed map.
        """
        print(self.known_map)
