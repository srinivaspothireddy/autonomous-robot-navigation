import numpy as np

class GridEnvironment:

    FREE = 0
    BLOCKED = 1

    # Four-connected movement: Up, Down, Left, Right
    DIRECTIONS = [
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1)
    ]

    def __init__(self, rows, cols, obstacles=None):

        if rows <= 0 or cols <= 0:
            raise ValueError("Grid dimensions must be positive")

        self.rows = rows
        self.cols = cols

        # Initialize all cells as free
        self.grid = np.zeros((rows, cols), dtype=np.int8)

        # Add obstacles if provided
        if obstacles is not None:
            for position in obstacles:
                self.add_obstacle(position)

    def is_valid(self, position):
        """
        Check whether a position is within the grid boundaries.
        """
        row, col = position

        return (
            0 <= row < self.rows
            and 0 <= col < self.cols
        )

    def is_blocked(self, position):
        """
        Check whether a position is blocked.
        Invalid positions are also considered blocked.
        """
        if not self.is_valid(position):
            return True

        return self.grid[position] == self.BLOCKED

    def is_free(self, position):
        """
        Check whether a position is traversable.
        """
        return self.is_valid(position) and not self.is_blocked(position)

    def get_adjacent(self, position):
        """
        Return all adjacent positions within the grid,
        including blocked positions.
        """
        if not self.is_valid(position):
            return []

        row, col = position
        adjacent = []

        for dr, dc in self.DIRECTIONS:

            neighbor = (row + dr, col + dc)

            if self.is_valid(neighbor):
                adjacent.append(neighbor)

        return adjacent

    def get_neighbors(self, position):
        """
        Return all valid, traversable neighboring states.
        """
        if not self.is_free(position):
            return []

        return [
            neighbor
            for neighbor in self.get_adjacent(position)
            if self.is_free(neighbor)
        ]

    def get_cost(self, current, neighbor):
        """
        Return the cost of moving between two states.
        """
        if not self.is_free(current):
            return float("inf")

        if not self.is_free(neighbor):
            return float("inf")

        row1, col1 = current
        row2, col2 = neighbor

        distance = abs(row1 - row2) + abs(col1 - col2)

        if distance != 1:
            return float("inf")

        return 1

    def add_obstacle(self, position):
        """
        Mark a cell as blocked.
        """
        if not self.is_valid(position):
            raise ValueError(f"Invalid position: {position}")

        self.grid[position] = self.BLOCKED

    def remove_obstacle(self, position):
        """
        Mark a cell as free.
        """
        if not self.is_valid(position):
            raise ValueError(f"Invalid position: {position}")

        self.grid[position] = self.FREE

    def display(self):
        """
        Display the grid in the terminal.
        """
        print(self.grid)
