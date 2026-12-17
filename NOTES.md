# Design and benchmark notes

## Problem shape

Distance only — no path is output, so there is no tie-breaking to
match: any shortest-path algorithm (A*, bidirectional BFS) is legal.
A test file holds several mazes separated by one empty line; the
answer is one integer per maze. Mazes are up to ~400k cells, a test
~320k cells total, cap 1.9 s per test including interpreter start.
Ranking is least CPU among entries passing every hidden test, so the
metric is total CPU over maze types that pull in opposite directions:
open/low-wall grids reward heuristic guidance, perfect/serpentine
corridors reward cheap per-cell BFS, looped/twisty and trapped-side
mazes reward bidirectional search, and no-path mazes punish exploring
a huge component when the other side is tiny.

## Variants measured (local, Python 3.12, synthetic ~300k-cell mazes)

- Plain level BFS (byte grid, in-place visited marks): ~0.4 µs/cell,
  best on perfect/serpentine, terrible on open grids (explores all).
- Heap A* (Manhattan): guidance is right, heap cost kills it
  (the kit's reference numbers agree: 3.07 s vs 1.75 s plain BFS).
- Whole-grid bitset BFS over Python ints: ~73 µs per level at
  300k bits; loses everywhere except a full-wall no-path maze, and
  explodes on long corridors (levels = path length). Rejected.
- Bidirectional BFS, smaller frontier: best on looped/twisty and
  trapped-side mazes; overhead vs plain BFS on corridors.
- **Bucket A\***: with unit costs, `f = g + h` moves by 0 toward the
  exit or +2 away, so two stacks replace the heap. Equal-`f`
  depth-first popping with toward-exit neighbours pushed last (so
  they pop first) roughly halved expansions on random-wall grids vs
  arbitrary neighbour order. No distance array: `g = f - h` on the
  bucket being popped; a cell discovered into the `f+2` bucket can
  still be improved into the current bucket, a cell discovered into
  the current bucket cannot improve (same `h`, minimal `f`).

## Hybrid routing

Bucket A* runs as a probe with abort rules checked every 512
expansions; aborting re-runs a fresh solver (probe waste is bounded
and measured):

- `f - Manhattan > 1024` after ≥1024 expansions → corridor-like →
  plain BFS (perfect maze, serpentine).
- `f - Manhattan > 192` after ≥8192 expansions → twisty/looped →
  bidirectional BFS.
- Expansion cap (scaled by Manhattan distance and wall share:
  nearly wall-free mazes abort earliest, since legitimate bucket
  expansions there are tiny and a big expansion count means a
  barrier) → bidirectional BFS, or, if nearly wall-free, a
  20k-cell exit-side probe (catches a trapped exit component)
  then plain BFS.

The bidirectional search stores only distance parity in the cell
state (2/4 from S even/odd, 3/5 from E even/odd): a touch candidate
that improves the best answer is always `ds + de` or `ds + de - 1`
(otherwise an earlier touch at least as good already happened), so
parity pins it exactly and no distance array is allocated.

Grid encoding: maze bytes are translated at C speed to a `bytearray`
(walls and row separators `#`, open 0); two sentinel `#` rows are
appended so off-edge moves land on `#` (negative indices wrap into
the last sentinel row) and separators block left/right wrap. Only
`os` is imported; input is read once, output written once.

## Local results (best of 3, Python 3.12, per maze)

| maze (~300k cells unless noted) | hybrid | plain BFS |
|---|---|---|
| open 500×600 | 1.6 ms | 117 ms |
| random walls 15% | 9.5 ms | 100 ms |
| random walls 30% | 23 ms | 85 ms |
| random 37%, exit trapped | 19 ms | 73 ms |
| perfect maze 551×551 | 56 ms | 53 ms |
| looped maze (25% walls opened) | 14 ms | 79 ms |
| serpentine, path 100397 | 60 ms | 60 ms |
| pillar lattice | 1.7 ms | 87 ms |
| no path, full wall line | 76 ms | 58 ms |
| wall line with one gap | 134 ms | 116 ms |
| random 37% twisty, reachable | 56 ms | 49 ms |
| practice mazes (6, kit) | 39 ms total | 67 ms total |

Synthetic suite total: hybrid ~0.49 s vs plain BFS ~0.95 s and
bidirectional-only ~0.94 s. Known remaining losses are the barrier
mazes, where the bounded probe waste (~6–18 ms) is the price of
detecting them; every type stays far inside the 1.9 s/test cap.

## Correctness evidence

- All 3 public examples byte-identical (`ex1-brief`, `ex2-edges`,
  `p1-practice`), run as `python3 -P -s main.py` with
  `MAKEFUN_INPUT_DIR`/`MAKEFUN_OUTPUT_DIR`.
- 3,890 random mazes (1×N, N×1, 2×2 … 30×40; wall share 0–65%)
  checked against an independent deque-BFS oracle for each solver
  individually (hybrid, BFS, bidirectional, bucket A*, exit probe):
  0 mismatches.
- 60 medium/large random mazes (up to 120×140) cross-checked
  BFS vs bidirectional vs hybrid: 0 mismatches.
- Edge cases: `SE`, `S/E` vertical, `S#E`, wrap traps at row ends.
