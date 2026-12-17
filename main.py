"""Fastest maze shortest-path solver (distance only, one answer per maze).

Hybrid strategy, chosen per maze by a short probe:
  * Bucket A*: A* with the Manhattan heuristic.  Edge cost 1 makes
    f = g + h change by 0 (step toward the exit) or +2 (step away), so
    two stacks -- current f and f+2 -- replace a heap.  Equal-f cells
    are popped depth-first and toward-exit neighbours are pushed last
    so they pop first; on open / low-wall / lattice / room grids this
    expands little more than the path itself.
  * If the probe shows f racing far past the Manhattan distance, the
    maze is corridor-like (perfect maze / serpentine): plain level BFS
    over a byte grid is cheapest per cell there.
  * If f grows moderately or expansions pass a cap (twisty, looped or
    possibly unreachable mazes), smaller-frontier bidirectional BFS
    wins, and it also finishes fast when one side is trapped in a
    small component.
  * A cap abort on a nearly wall-free maze means a barrier (wall line
    with/without a gap): probe the exit side briefly for a trapped
    component, otherwise plain BFS.

Grid encoding: the maze bytes are translated in C speed to a bytearray
where walls and row separators are '#', open cells are 0 (and the exit
is 1 for plain BFS).  Two sentinel rows of '#' are appended so moves
off the top/bottom edge land on '#' (negative indices wrap into the
last sentinel row) and the '#' separators block left/right wrap.
Visited cells are overwritten in place; no distance array is needed
for bucket A* (g = f - h on the bucket being popped) or for the
bidirectional search (only distance parity is stored, in the cell
state; see bidir()).
"""

import os

# '#' and '\n' -> '#', '.'/'S'/'E' -> 0
_TRANS = bytes.maketrans(b"#\n.SE", b"##\x00\x00\x00")
# same, but 'E' -> 1 (goal marker for plain BFS / exit probe)
_TRANS_GOAL = bytes.maketrans(b"#\n.SE", b"##\x00\x00\x01")


def _prep(maze, trans):
    w = maze.find(b"\n")
    stride = w + 1 if w >= 0 else len(maze) + 1
    s = maze.find(b"S")
    e = maze.find(b"E")
    g = bytearray(maze.translate(trans))
    g += b"#" * (2 * stride)
    return g, stride, s, e


def bfs(maze):
    """Level BFS from S; cheapest per cell on corridor-like mazes."""
    g, stride, s, e = _prep(maze, _TRANS_GOAL)
    g[s] = 35
    frontier = [s]
    dist = 0
    while frontier:
        dist += 1
        nxt = []
        app = nxt.append
        for i in frontier:
            n = i - 1
            v = g[n]
            if v == 0:
                g[n] = 35
                app(n)
            elif v == 1:
                return dist
            n = i + 1
            v = g[n]
            if v == 0:
                g[n] = 35
                app(n)
            elif v == 1:
                return dist
            n = i - stride
            v = g[n]
            if v == 0:
                g[n] = 35
                app(n)
            elif v == 1:
                return dist
            n = i + stride
            v = g[n]
            if v == 0:
                g[n] = 35
                app(n)
            elif v == 1:
                return dist
        frontier = nxt
    return -1


def exit_probe(maze, budget):
    """BFS from E with a cell budget.

    Returns -1 if E's component dies within the budget (unreachable),
    the distance if S is reached, or None if the budget runs out.
    """
    g, stride, s, e = _prep(maze, _TRANS)
    g[s] = 1
    g[e] = 35
    frontier = [e]
    dist = 0
    seen = 1
    while frontier:
        dist += 1
        nxt = []
        app = nxt.append
        for i in frontier:
            for n in (i - 1, i + 1, i - stride, i + stride):
                v = g[n]
                if v == 0:
                    g[n] = 35
                    app(n)
                elif v == 1:
                    return dist
        seen += len(nxt)
        if seen > budget:
            return None
        frontier = nxt
    return -1


def bidir(maze):
    """Smaller-frontier bidirectional BFS, parity states only.

    Cell states: 0 open, 35 wall, 2/4 visited from S at even/odd
    distance, 3/5 visited from E at even/odd distance.  When expanding
    the S side to level ds and touching an E cell of distance de' <= de,
    the candidate ds + de' is either ds + de or ds + de - 1 whenever
    it improves the best answer so far: if de' <= de - 2, the E search
    already passed through the S frontier cell next to the touched
    cell (or vice versa), producing an earlier touch at least as good.
    So the touched cell's distance parity (its state) pins the exact
    candidate, and no distance array is needed.
    """
    g, stride, s, e = _prep(maze, _TRANS)
    g[s] = 2
    g[e] = 3
    fs = [s]
    fe = [e]
    ds = 0
    de = 0
    best = 1 << 30
    while fs and fe:
        if len(fs) <= len(fe):
            ds += 1
            mark = 4 if ds & 1 else 2
            nxt = []
            app = nxt.append
            for i in fs:
                n = i - 1
                v = g[n]
                if v == 0:
                    g[n] = mark
                    app(n)
                elif v == 3 or v == 5:
                    cand = ds + de if (v == 3) == (de & 1 == 0) else ds + de - 1
                    if cand < best:
                        best = cand
                n = i + 1
                v = g[n]
                if v == 0:
                    g[n] = mark
                    app(n)
                elif v == 3 or v == 5:
                    cand = ds + de if (v == 3) == (de & 1 == 0) else ds + de - 1
                    if cand < best:
                        best = cand
                n = i - stride
                v = g[n]
                if v == 0:
                    g[n] = mark
                    app(n)
                elif v == 3 or v == 5:
                    cand = ds + de if (v == 3) == (de & 1 == 0) else ds + de - 1
                    if cand < best:
                        best = cand
                n = i + stride
                v = g[n]
                if v == 0:
                    g[n] = mark
                    app(n)
                elif v == 3 or v == 5:
                    cand = ds + de if (v == 3) == (de & 1 == 0) else ds + de - 1
                    if cand < best:
                        best = cand
            fs = nxt
        else:
            de += 1
            mark = 5 if de & 1 else 3
            nxt = []
            app = nxt.append
            for i in fe:
                n = i - 1
                v = g[n]
                if v == 0:
                    g[n] = mark
                    app(n)
                elif v == 2 or v == 4:
                    cand = ds + de if (v == 2) == (ds & 1 == 0) else ds + de - 1
                    if cand < best:
                        best = cand
                n = i + 1
                v = g[n]
                if v == 0:
                    g[n] = mark
                    app(n)
                elif v == 2 or v == 4:
                    cand = ds + de if (v == 2) == (ds & 1 == 0) else ds + de - 1
                    if cand < best:
                        best = cand
                n = i - stride
                v = g[n]
                if v == 0:
                    g[n] = mark
                    app(n)
                elif v == 2 or v == 4:
                    cand = ds + de if (v == 2) == (ds & 1 == 0) else ds + de - 1
                    if cand < best:
                        best = cand
                n = i + stride
                v = g[n]
                if v == 0:
                    g[n] = mark
                    app(n)
                elif v == 2 or v == 4:
                    cand = ds + de if (v == 2) == (ds & 1 == 0) else ds + de - 1
                    if cand < best:
                        best = cand
            fe = nxt
        if ds + de >= best:
            return best
    return best if best < (1 << 30) else -1


def bucket_astar(maze, cap):
    """Bucket A* probe.  Returns the answer (>= -1), or an abort code:
    -2 corridor-like (use bfs), -3 twisty/looped (use bidir),
    -4 expansion cap hit (caller decides).

    States in the grid: 0 unseen, 2 discovered for the f+2 bucket
    (a later toward-exit discovery may still improve it into the
    current bucket), 3 discovered for the current bucket (optimal f,
    cannot improve), 35 closed/wall.  Stack entries pack
    (cell, row, col) as cell<<22 | row<<11 | col (rows/cols < 2048).
    Away neighbours are pushed before toward neighbours so the
    toward moves pop first.
    """
    g, stride, s, e = _prep(maze, _TRANS)
    er, ec = divmod(e, stride)
    sr, sc = divmod(s, stride)
    d = abs(sr - er) + abs(sc - ec)
    f = d
    hs = (1 << 22) + 1
    vs = (stride << 22) + (1 << 11)
    g[s] = 3
    cur = [(s << 22) | (sr << 11) | sc]
    nxt = []
    capp = cur.append
    napp = nxt.append
    exp = 0
    while cur or nxt:
        if not cur:
            cur, nxt = nxt, []
            f += 2
            capp = cur.append
            napp = nxt.append
            continue
        code = cur.pop()
        i = code >> 22
        if g[i] == 35:
            continue
        if i == e:
            return f
        g[i] = 35
        exp += 1
        if exp & 511 == 0:
            if exp > cap:
                return -4
            if f - d > 1024:
                if exp >= 1024:
                    return -2
            elif exp >= 8192 and f - d > 192:
                return -3
        r = (code >> 11) & 2047
        c = code & 2047
        if c < ec:
            nb = i - 1
            if g[nb] == 0:
                g[nb] = 2
                napp(code - hs)
            if r < er:
                nb = i - stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code - vs)
                nb = i + stride
                v = g[nb]
                if v == 0 or v == 2:
                    g[nb] = 3
                    capp(code + vs)
            elif r > er:
                nb = i + stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code + vs)
                nb = i - stride
                v = g[nb]
                if v == 0 or v == 2:
                    g[nb] = 3
                    capp(code - vs)
            else:
                nb = i - stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code - vs)
                nb = i + stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code + vs)
            nb = i + 1
            v = g[nb]
            if v == 0 or v == 2:
                g[nb] = 3
                capp(code + hs)
        elif c > ec:
            nb = i + 1
            if g[nb] == 0:
                g[nb] = 2
                napp(code + hs)
            if r < er:
                nb = i - stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code - vs)
                nb = i + stride
                v = g[nb]
                if v == 0 or v == 2:
                    g[nb] = 3
                    capp(code + vs)
            elif r > er:
                nb = i + stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code + vs)
                nb = i - stride
                v = g[nb]
                if v == 0 or v == 2:
                    g[nb] = 3
                    capp(code - vs)
            else:
                nb = i - stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code - vs)
                nb = i + stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code + vs)
            nb = i - 1
            v = g[nb]
            if v == 0 or v == 2:
                g[nb] = 3
                capp(code - hs)
        else:
            nb = i - 1
            if g[nb] == 0:
                g[nb] = 2
                napp(code - hs)
            nb = i + 1
            if g[nb] == 0:
                g[nb] = 2
                napp(code + hs)
            if r < er:
                nb = i - stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code - vs)
                nb = i + stride
                v = g[nb]
                if v == 0 or v == 2:
                    g[nb] = 3
                    capp(code + vs)
            elif r > er:
                nb = i + stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code + vs)
                nb = i - stride
                v = g[nb]
                if v == 0 or v == 2:
                    g[nb] = 3
                    capp(code - vs)
            else:
                nb = i - stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code - vs)
                nb = i + stride
                if g[nb] == 0:
                    g[nb] = 2
                    napp(code + vs)
    return -1


def solve(maze):
    walls = -1
    if len(maze) < 7000:
        cap = 1 << 30
    else:
        w = maze.find(b"\n")
        stride = w + 1 if w >= 0 else len(maze) + 1
        sr, sc = divmod(maze.find(b"S"), stride)
        er, ec = divmod(maze.find(b"E"), stride)
        d = abs(sr - er) + abs(sc - ec)
        walls = maze.count(35)
        # Legitimate bucket-A* expansions grow with wall share; a
        # nearly wall-free maze that expands far past the Manhattan
        # distance is barrier-like, so abort it much earlier.
        if walls * 12 < len(maze):  # under ~8% walls
            cap = 6 * d
            if cap < 6000:
                cap = 6000
        elif walls * 3 >= len(maze):  # over ~33% walls
            cap = 18 * d
            if cap < 14000:
                cap = 14000
        else:
            cap = 28 * d
            if cap < 24000:
                cap = 24000
    ans = bucket_astar(maze, cap)
    if ans >= -1:
        return ans
    if ans == -2:
        return bfs(maze)
    if ans == -3:
        return bidir(maze)
    # Expansion cap: barrier-like if nearly wall-free.
    if walls >= 0 and walls * 12 < len(maze):
        probe = exit_probe(maze, 20000)
        if probe is not None:
            return probe
        return bfs(maze)
    return bidir(maze)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = []
    for maze in data.split(b"\n\n"):
        if maze.endswith(b"\n"):
            maze = maze[:-1]
        if maze:
            answers.append(str(solve(maze)))
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as fh:
        fh.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
