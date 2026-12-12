
from collections import deque


def bfs_shortest_path_cost(
    environment,
    start,
    goal
):

    if not environment.is_free(start):
        return float("inf")

    if not environment.is_free(goal):
        return float("inf")

    # Queue contains (state, distance)
    queue = deque([(start, 0)])

    visited = {start}

    while queue:

        current, distance = queue.popleft()

        if current == goal:

            return distance

        for neighbor in environment.get_neighbors(
            current
        ):

            if neighbor not in visited:

                visited.add(neighbor)

                queue.append(
                    (neighbor, distance + 1)
                )

    return float("inf")
