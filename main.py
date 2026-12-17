"""Fastest maze shortest-path solver.

Strategy per maze, chosen by wall density:
- Sparse mazes: A* with a Manhattan heuristic and a two-bucket Dial
  queue (every push lands at f or f+2, so no heap is needed).  An
  expansion cap aborts to plain BFS when the heuristic misleads
  (e.g. no path in an open grid), bounding the wasted work.
- Dense mazes: bidirectional BFS, always expanding the smaller
  frontier one level at a time, which finishes shut-in or
  small-component sides immediately.

The grid is stored as a bytearray with stride C+1: newlines are
translated to '#' so each row ends in a wall, and wall rows pad the
top and bottom.  Neighbour checks therefore need no bounds tests
and can never wrap around an edge.
"""

import os

NL_TO_WALL = bytes(35 if i == 10 else i for i in range(256))


def prepare(chunk):
    """Return (grid, stride, start, exit) for one maze's bytes."""
    cols = chunk.find(10)
    if cols < 0:
        cols = len(chunk)
    stride = cols + 1
    wall_row = b'#' * stride
    grid = bytearray(wall_row)
    grid += chunk.translate(NL_TO_WALL)
    grid += b'#'
    grid += wall_row
    return grid, stride, grid.find(83), grid.find(69)


def astar(grid, stride, start, goal, cap):
    """A* search; return the distance, -1, or None if cap exceeded."""
    goal_row, goal_col = divmod(goal, stride)
    start_row, start_col = divmod(start, stride)
    dist = [-1] * len(grid)
    dist[start] = 0
    h0 = abs(start_row - goal_row) + abs(start_col - goal_col)
    # Frontier entries pack (cell, column, heuristic) into one int.
    cur = [start << 24 | start_col << 12 | h0]
    nxt = []
    f = h0
    row_top = goal_row * stride
    row_bot = row_top + stride
    expanded = 0
    while cur:
        while cur:
            code = cur.pop()
            cell = code >> 24
            heur = code & 4095
            depth = dist[cell]
            if depth + heur != f:
                continue
            if cell == goal:
                return depth
            expanded += 1
            if expanded > cap:
                return None
            col = (code >> 12) & 4095
            nd = depth + 1
            q = cell - stride
            if grid[q] != 35 and (dist[q] < 0 or nd < dist[q]):
                dist[q] = nd
                nh = heur - 1 if cell >= row_bot else heur + 1
                (cur if nd + nh == f else nxt).append(q << 24 | col << 12 | nh)
            q = cell + stride
            if grid[q] != 35 and (dist[q] < 0 or nd < dist[q]):
                dist[q] = nd
                nh = heur - 1 if cell < row_top else heur + 1
                (cur if nd + nh == f else nxt).append(q << 24 | col << 12 | nh)
            q = cell - 1
            if grid[q] != 35 and (dist[q] < 0 or nd < dist[q]):
                dist[q] = nd
                nh = heur - 1 if col > goal_col else heur + 1
                (cur if nd + nh == f else nxt).append(
                    q << 24 | (col - 1) << 12 | nh)
            q = cell + 1
            if grid[q] != 35 and (dist[q] < 0 or nd < dist[q]):
                dist[q] = nd
                nh = heur - 1 if col < goal_col else heur + 1
                (cur if nd + nh == f else nxt).append(
                    q << 24 | (col + 1) << 12 | nh)
        cur, nxt = nxt, []
        f += 2
    return -1


def bfs(grid, stride, start, goal):
    """Plain level-by-level BFS; visited cells are overwritten '#'."""
    grid[start] = 35
    front = [start]
    depth = 0
    while front:
        depth += 1
        nxt = []
        append = nxt.append
        for cell in front:
            q = cell - stride
            if grid[q] != 35:
                if q == goal:
                    return depth
                grid[q] = 35
                append(q)
            q = cell + stride
            if grid[q] != 35:
                if q == goal:
                    return depth
                grid[q] = 35
                append(q)
            q = cell - 1
            if grid[q] != 35:
                if q == goal:
                    return depth
                grid[q] = 35
                append(q)
            q = cell + 1
            if grid[q] != 35:
                if q == goal:
                    return depth
                grid[q] = 35
                append(q)
        front = nxt
    return -1


def bidirectional(grid, stride, start, goal):
    """Bidirectional BFS expanding the smaller frontier each level.

    Cells reached from the start are marked 1, from the goal 2;
    open cells ('.', 'S', 'E') are all bytes above 35, walls and
    marks are at most 35, so one comparison tests openness.
    """
    grid[start] = 1
    grid[goal] = 2
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            depth_a += 1
            total = depth_a + depth_b
            nxt = []
            append = nxt.append
            for cell in front_a:
                q = cell - stride
                v = grid[q]
                if v == 2:
                    return total
                if v > 35:
                    grid[q] = 1
                    append(q)
                q = cell + stride
                v = grid[q]
                if v == 2:
                    return total
                if v > 35:
                    grid[q] = 1
                    append(q)
                q = cell - 1
                v = grid[q]
                if v == 2:
                    return total
                if v > 35:
                    grid[q] = 1
                    append(q)
                q = cell + 1
                v = grid[q]
                if v == 2:
                    return total
                if v > 35:
                    grid[q] = 1
                    append(q)
            front_a = nxt
        else:
            depth_b += 1
            total = depth_a + depth_b
            nxt = []
            append = nxt.append
            for cell in front_b:
                q = cell - stride
                v = grid[q]
                if v == 1:
                    return total
                if v > 35:
                    grid[q] = 2
                    append(q)
                q = cell + stride
                v = grid[q]
                if v == 1:
                    return total
                if v > 35:
                    grid[q] = 2
                    append(q)
                q = cell - 1
                v = grid[q]
                if v == 1:
                    return total
                if v > 35:
                    grid[q] = 2
                    append(q)
                q = cell + 1
                v = grid[q]
                if v == 1:
                    return total
                if v > 35:
                    grid[q] = 2
                    append(q)
            front_b = nxt
    return -1


def solve(chunk):
    grid, stride, start, goal = prepare(chunk)
    rows = len(grid) // stride - 2
    cells = rows * (stride - 1)
    if chunk.count(35) * 10 < cells * 3:
        answer = astar(grid, stride, start, goal, max(2048, cells // 12))
        if answer is not None:
            return answer
        return bfs(grid, stride, start, goal)
    return bidirectional(grid, stride, start, goal)


def main():
    in_dir = os.environ.get('MAKEFUN_INPUT_DIR', '/input')
    out_dir = os.environ.get('MAKEFUN_OUTPUT_DIR', '/output')
    name = sorted(n for n in os.listdir(in_dir) if n.endswith('.in'))[0]
    with open(os.path.join(in_dir, name), 'rb') as fh:
        data = fh.read()
    answers = [str(solve(chunk))
               for chunk in data.rstrip(b'\n').split(b'\n\n') if chunk]
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, name[:-3] + '.out')
    with open(out_path, 'wb') as fh:
        fh.write(('\n'.join(answers) + '\n').encode())


if __name__ == '__main__':
    main()
