import os

# Translate maze bytes to cell codes: wall/newline -> 0, open/S/E -> 3.
TAB = bytes(0 if i in (35, 10) else 3 for i in range(256))


def bfs(maze, W, s, e):
    """Bidirectional BFS, expanding the smaller frontier a level at a time.

    The grid keeps its input layout (stride W = columns + 1, the newline
    column becoming wall) with a wall row padded above and below, so no
    neighbour index ever wraps or leaves the grid.  Cells are marked in
    place: 1 = reached from S, 2 = reached from E, 3 = open, 0 = wall.
    A meeting neighbour is always in the other side's current frontier
    (an expanded cell would already have claimed this one), so
    da + db is the exact shortest distance.

    If both frontiers stay tiny for hundreds of levels the maze is a
    corridor system (perfect maze / serpentine); then finish with plain
    one-sided BFS from the S frontier, treating E-side cells as open,
    which has less per-cell overhead than alternating sides.
    """
    if len(maze) >= 30000:
        g = list(b"\0" * W + maze.translate(TAB) + b"\0" * W)
    else:
        g = bytearray(b"\0" * W + maze.translate(TAB) + b"\0" * W)
    s += W
    e += W
    g[s] = 1
    g[e] = 2
    fa = [s]
    fb = [e]
    da = db = 0
    while fa and fb:
        if da + db >= 300 and len(fa) <= 6 and len(fb) <= 6:
            frontier = fa
            d = da
            while frontier:
                d += 1
                nf = []
                ap = nf.append
                for p in frontier:
                    q = p - 1
                    v = g[q]
                    if v == 3 or v == 2:
                        if q == e:
                            return d
                        g[q] = 1
                        ap(q)
                    q = p + 1
                    v = g[q]
                    if v == 3 or v == 2:
                        if q == e:
                            return d
                        g[q] = 1
                        ap(q)
                    q = p - W
                    v = g[q]
                    if v == 3 or v == 2:
                        if q == e:
                            return d
                        g[q] = 1
                        ap(q)
                    q = p + W
                    v = g[q]
                    if v == 3 or v == 2:
                        if q == e:
                            return d
                        g[q] = 1
                        ap(q)
                frontier = nf
            return -1
        if len(fa) <= len(fb):
            da += 1
            nf = []
            ap = nf.append
            for p in fa:
                q = p - 1
                v = g[q]
                if v == 3:
                    g[q] = 1
                    ap(q)
                elif v == 2:
                    return da + db
                q = p + 1
                v = g[q]
                if v == 3:
                    g[q] = 1
                    ap(q)
                elif v == 2:
                    return da + db
                q = p - W
                v = g[q]
                if v == 3:
                    g[q] = 1
                    ap(q)
                elif v == 2:
                    return da + db
                q = p + W
                v = g[q]
                if v == 3:
                    g[q] = 1
                    ap(q)
                elif v == 2:
                    return da + db
            fa = nf
        else:
            db += 1
            nf = []
            ap = nf.append
            for p in fb:
                q = p - 1
                v = g[q]
                if v == 3:
                    g[q] = 2
                    ap(q)
                elif v == 1:
                    return da + db
                q = p + 1
                v = g[q]
                if v == 3:
                    g[q] = 2
                    ap(q)
                elif v == 1:
                    return da + db
                q = p - W
                v = g[q]
                if v == 3:
                    g[q] = 2
                    ap(q)
                elif v == 1:
                    return da + db
                q = p + W
                v = g[q]
                if v == 3:
                    g[q] = 2
                    ap(q)
                elif v == 1:
                    return da + db
            fb = nf
    return -1


def astar(maze, W, s, e, er, ec, cap):
    """A* with Manhattan heuristic; None if expansions exceed cap.

    With unit moves and Manhattan distance, a child's f = g + h is
    either the parent's f (step towards E) or f + 2 (step away), so two
    LIFO buckets suffice -- no heap, no dict.  Popping the current
    bucket last-in-first-out dives depth-first along equal-f cells,
    which reaches E after expanding only a narrow band in open or
    lightly walled grids.  Entries pack (distance, position) into one
    int; positions and distances stay below 2**19 within the brief's
    size bounds.  The cap bounds the loss on mazes where the heuristic
    misleads (a wall line with one gap, E shut in): the caller then
    falls back to bidirectional BFS.
    """
    g = bytearray(b"\0" * W + maze.translate(TAB) + b"\0" * W)
    s += W
    e += W
    er += 1  # positions carry the padded wall row; columns do not shift
    dist = [1000000000] * len(g)
    dist[s] = 0
    cur = [s]
    nxt = []
    ca = cur.append
    na = nxt.append
    exp = 0
    while cur or nxt:
        if not cur:
            cur, nxt = nxt, []
            ca = cur.append
            na = nxt.append
        key = cur.pop()
        p = key & 524287
        d = key >> 19
        if g[p] == 1:
            continue
        g[p] = 1
        exp += 1
        if exp > cap:
            return None
        nd = d + 1
        r, c = divmod(p, W)
        base = nd << 19
        q = p - 1
        if g[q] == 3 and nd < dist[q]:
            if q == e:
                return nd
            dist[q] = nd
            if c > ec:
                ca(base | q)
            else:
                na(base | q)
        q = p + 1
        if g[q] == 3 and nd < dist[q]:
            if q == e:
                return nd
            dist[q] = nd
            if c < ec:
                ca(base | q)
            else:
                na(base | q)
        q = p - W
        if g[q] == 3 and nd < dist[q]:
            if q == e:
                return nd
            dist[q] = nd
            if r > er:
                ca(base | q)
            else:
                na(base | q)
        q = p + W
        if g[q] == 3 and nd < dist[q]:
            if q == e:
                return nd
            dist[q] = nd
            if r < er:
                ca(base | q)
            else:
                na(base | q)
    return -1


def solve(maze):
    nl = maze.find(10)
    W = nl + 1 if nl >= 0 else len(maze) + 1
    s = maze.find(83)
    e = maze.find(69)
    n = len(maze)
    if n < 2500:
        return bfs(maze, W, s, e)
    sr, sc = divmod(s, W)
    er, ec = divmod(e, W)
    m = abs(sr - er) + abs(sc - ec)
    walls = maze.count(35)
    if walls == 0:
        return m
    dens = walls / n
    cap = None
    if dens <= 0.33:
        # Open / random / lattice / rooms: A* expands a narrow band.
        # The cap grows with density, where the band widens.
        cap = int(m * (18 + 140 * dens))
    elif dens <= 0.46 and maze.count(b"#.#") * 5 > walls:
        # Looped perfect mazes keep the wall lattice (#.# pattern) and
        # A* still wins there; random walls at this density do not.
        cap = 40 * m
    if cap is not None and n < 500000:
        if cap < 6000:
            cap = 6000
        elif cap > n // 5:
            cap = n // 5
        ans = astar(maze, W, s, e, er, ec, cap)
        if ans is not None:
            return ans
    return bfs(maze, W, s, e)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = None
    for fn in os.listdir(in_dir):
        if fn.endswith(".in"):
            name = fn
            break
    with open(os.path.join(in_dir, name), "rb") as f:
        data = f.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = []
    if data:
        for maze in data.split(b"\n\n"):
            answers.append(str(solve(maze)))
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as f:
        f.write("\n".join(answers))
        if answers:
            f.write("\n")


if __name__ == "__main__":
    main()
