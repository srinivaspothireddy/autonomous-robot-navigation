import heapq
import time

from itertools import count
from collections import defaultdict


class DStarLite:

    INF = float("inf")

    def __init__(self, planning_map, start, goal):

        self.planning_map = planning_map

        self.start = start
        self.goal = goal
        self.last = start

        # Persistent cost-to-go estimates
        self.g = defaultdict(lambda: self.INF)

        # Persistent one-step lookahead estimates
        self.rhs = defaultdict(lambda: self.INF)

        # Key modifier
        self.km = 0

        # Priority queue
        self.open_list = []

        # Active priority queue entries
        self.open_entries = {}

        # Unique entry identifiers
        self.counter = count()

        # Cumulative performance metrics
        self.expanded_nodes = 0
        self.generated_nodes = 0

        # Initialize backward search from goal
        self.rhs[self.goal] = 0

        self.push(
            self.goal,
            self.calculate_key(self.goal)
        )

    def heuristic(self, state1, state2):
        """
        Manhattan distance.
        """

        row1, col1 = state1
        row2, col2 = state2

        return (
            abs(row1 - row2)
            + abs(col1 - col2)
        )

    def calculate_key(self, state):
        """
        Calculate the two-component D* Lite key.
        """

        value = min(
            self.g[state],
            self.rhs[state]
        )

        return (
            value
            + self.heuristic(self.start, state)
            + self.km,
            value
        )

    def push(self, state, key):
        """
        Insert or replace an active queue entry.
        """

        entry_id = next(self.counter)

        self.open_entries[state] = (
            key, entry_id
        )

        heapq.heappush(
            self.open_list,
            (
                key[0],
                key[1],
                entry_id,
                state
            )
        )

        self.generated_nodes += 1

    def remove(self, state):
        """
        Logically remove a state from OPEN.
        """

        self.open_entries.pop(state, None)

    def clean_queue(self):
        """
        Discard inactive heap entries.
        """

        while self.open_list:

            k1, k2, entry_id, state = (
                self.open_list[0]
            )

            active_entry = self.open_entries.get(
                state
            )

            if active_entry == (
                (k1, k2), entry_id
            ):
                break

            heapq.heappop(self.open_list)

    def top_key(self):
        """
        Return the smallest active priority key.
        """

        self.clean_queue()

        if not self.open_list:

            return (self.INF, self.INF)

        k1, k2, _, _ = self.open_list[0]

        return (k1, k2)

    def pop(self):
        """
        Remove and return the smallest active entry.
        """

        self.clean_queue()

        if not self.open_list:
            return None, None

        k1, k2, _, state = heapq.heappop(
            self.open_list
        )

        self.open_entries.pop(state, None)

        return (k1, k2), state

    def update_vertex(self, state):
        """
        Recalculate local consistency.
        """

        if state != self.goal:

            self.rhs[state] = min(
                (
                    self.planning_map.get_cost(
                        state, neighbor
                    )
                    + self.g[neighbor]

                    for neighbor in
                    self.planning_map.get_adjacent(
                        state
                    )
                ),
                default=self.INF
            )

        # Remove old active queue entry
        self.remove(state)

        # Only inconsistent states enter OPEN
        if self.g[state] != self.rhs[state]:

            self.push(
                state,
                self.calculate_key(state)
            )

    def compute_shortest_path(self):
        """
        Incrementally compute or repair
        the shortest-path information.
        """

        while (
            self.top_key()
            < self.calculate_key(self.start)

            or self.rhs[self.start]
            != self.g[self.start]
        ):

            old_key, state = self.pop()

            if state is None:
                raise RuntimeError(
                    "OPEN empty with inconsistent start"
                )

            new_key = self.calculate_key(state)

            # CASE 1: Priority key changed
            if old_key < new_key:

                self.push(state, new_key)

            # CASE 2: Overconsistent state
            elif self.g[state] > self.rhs[state]:

                self.g[state] = self.rhs[state]

                self.expanded_nodes += 1

                for predecessor in (
                    self.planning_map.get_adjacent(
                        state
                    )
                ):

                    self.update_vertex(predecessor)

            # CASE 3: Underconsistent state
            else:

                self.g[state] = self.INF

                self.expanded_nodes += 1

                self.update_vertex(state)

                for predecessor in (
                    self.planning_map.get_adjacent(
                        state
                    )
                ):

                    self.update_vertex(predecessor)

    def move_start(self, new_start):
        """
        Synchronize the planner with the robot.
        """

        self.km += self.heuristic(
            self.last,
            new_start
        )

        self.start = new_start

        self.last = new_start

    def update_obstacles(self, changed_cells):
        """
        Update vertices affected by changed
        traversal costs.

        The robot must update planning_map
        before calling this function.
        """

        affected_states = set()

        for cell in changed_cells:

            affected_states.add(cell)

            affected_states.update(
                self.planning_map.get_adjacent(cell)
            )

        # Sorted iteration for reproducibility
        for state in sorted(affected_states):

            self.update_vertex(state)

    def extract_path(self):
        """
        Extract a path from the current start
        using the stored cost-to-go estimates.
        """

        if not self.planning_map.is_free(
            self.start
        ):
            return []

        if not self.planning_map.is_free(
            self.goal
        ):
            return []

        if self.g[self.start] == self.INF:
            return []

        current = self.start

        path = [current]

        visited = {current}

        while current != self.goal:

            neighbors = (
                self.planning_map.get_neighbors(
                    current
                )
            )

            if not neighbors:
                return []

            # Choose successor minimizing c + g
            next_state = min(
                neighbors,
                key=lambda neighbor: (
                    self.planning_map.get_cost(
                        current, neighbor
                    )
                    + self.g[neighbor]
                )
            )

            next_cost = (
                self.planning_map.get_cost(
                    current, next_state
                )
                + self.g[next_state]
            )

            if next_cost == self.INF:
                return []

            # Defensive cycle detection
            if next_state in visited:
                return []

            current = next_state

            path.append(current)

            visited.add(current)

        return path

    def plan(self, new_start=None, changed_cells=None):
        """
        Initial planning or incremental replanning.
        """

        start_time = time.perf_counter()

        expanded_before = self.expanded_nodes
        generated_before = self.generated_nodes

        if new_start is not None:

            self.move_start(new_start)

        if changed_cells:

            self.update_obstacles(changed_cells)

        self.compute_shortest_path()

        path = self.extract_path()

        success = bool(path)

        return {
            "success": success,

            "path": path,

            "path_cost": (
                len(path) - 1
                if success
                else self.INF
            ),

            "expanded_nodes": (
                self.expanded_nodes
                - expanded_before
            ),

            "generated_nodes": (
                self.generated_nodes
                - generated_before
            ),

            "planning_time": (
                time.perf_counter()
                - start_time
            )
        }
