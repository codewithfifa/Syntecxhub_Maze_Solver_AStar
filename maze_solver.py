import heapq


class Node:
    def __init__(self, position, parent=None):
        self.position = position
        self.parent = parent
        self.g = 0
        self.h = 0
        self.f = 0

    def __lt__(self, other):
        return self.f < other.f


def heuristic(pos1, pos2):
    return abs(pos1[0] - pos2[0]) + abs(pos1[1] - pos2[1])


def reconstruct_path(node):
    path = []
    while node is not None:
        path.append(node.position)
        node = node.parent
    return path[::-1]


def astar_search(maze, start, goal):
    if maze[start[0]][start[1]] == 1 or maze[goal[0]][goal[1]] == 1:
        return None, set()

    rows, cols = len(maze), len(maze[0])
    start_node = Node(start)
    start_node.h = heuristic(start, goal)
    start_node.f = start_node.h

    open_list = []
    heapq.heappush(open_list, start_node)

    closed_set = set()
    g_scores = {start: 0}
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    while open_list:
        current = heapq.heappop(open_list)

        if current.position == goal:
            return reconstruct_path(current), closed_set

        if current.position in closed_set:
            continue

        closed_set.add(current.position)

        for dr, dc in directions:
            nr, nc = current.position[0] + dr, current.position[1] + dc
            neighbor_pos = (nr, nc)

            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            if maze[nr][nc] == 1:
                continue
            if neighbor_pos in closed_set:
                continue

            tentative_g = current.g + 1

            if neighbor_pos not in g_scores or tentative_g < g_scores[neighbor_pos]:
                g_scores[neighbor_pos] = tentative_g
                neighbor_node = Node(neighbor_pos, current)
                neighbor_node.g = tentative_g
                neighbor_node.h = heuristic(neighbor_pos, goal)
                neighbor_node.f = neighbor_node.g + neighbor_node.h
                heapq.heappush(open_list, neighbor_node)

    return None, closed_set


def print_maze(maze, start, goal, path=None, explored=None):
    path_set = set(path) if path else set()
    explored_set = explored if explored else set()

    print("\nLegend: S = Start | G = Goal | # = Wall | * = Path | . = Searched")
    print("-" * (len(maze[0]) * 2 + 3))
    for r in range(len(maze)):
        row_str = "| "
        for c in range(len(maze[0])):
            pos = (r, c)
            if pos == start:
                row_str += "S "
            elif pos == goal:
                row_str += "G "
            elif maze[r][c] == 1:
                row_str += "# "
            elif pos in path_set:
                row_str += "* "
            elif pos in explored_set:
                row_str += ". "
            else:
                row_str += "  "
        print(row_str + "|")
    print("-" * (len(maze[0]) * 2 + 3))


if __name__ == "__main__":
    # Test Case 1: Solvable Maze (0 = open path, 1 = wall)
    maze = [
        [0, 0, 0, 1, 0, 0],
        [1, 1, 0, 1, 0, 1],
        [0, 0, 0, 0, 0, 0],
        [0, 1, 1, 1, 1, 0],
        [0, 0, 0, 0, 1, 0],
        [1, 1, 0, 0, 0, 0],
    ]
    start = (0, 0)
    goal = (5, 5)

    print("=== Test Case 1: Solvable Maze ===")
    path, explored = astar_search(maze, start, goal)
    if path:
        print(f"Shortest Path Found ({len(path) - 1} steps):")
        print(path)
    else:
        print("No path found! Goal is unreachable.")
    print_maze(maze, start, goal, path, explored)

    # Test Case 2: Unreachable Goal
    unreachable_maze = [
        [0, 0, 1, 0],
        [0, 1, 1, 0],
        [0, 1, 0, 0],
        [0, 1, 0, 0],
    ]
    start2 = (0, 0)
    goal2 = (3, 3)

    print("\n=== Test Case 2: Unreachable Maze ===")
    path2, explored2 = astar_search(unreachable_maze, start2, goal2)
    if path2:
        print(f"Shortest Path Found ({len(path2) - 1} steps):")
        print(path2)
    else:
        print("No path found! Goal is unreachable.")
    print_maze(unreachable_maze, start2, goal2, path2, explored2)