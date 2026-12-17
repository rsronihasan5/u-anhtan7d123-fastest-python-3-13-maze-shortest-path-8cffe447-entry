# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun](https://img.shields.io/badge/make.fun-bounty-blue)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for the make.fun bounty
[Fastest Python 3.13 Maze Shortest-Path Solver](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447):
for every maze in the input file, write the number of moves in a
shortest path from `S` to `E`, or `-1` if `E` is unreachable.
Entries passing every hidden test are ranked by least total CPU time.

## How it works

`main.py` (Python 3.13, standard library only) reads the single file
in `$MAKEFUN_INPUT_DIR` (fallback `/input`) and writes one answer line
per maze to the matching `.out` file in `$MAKEFUN_OUTPUT_DIR`
(fallback `/output`). Per maze it picks a solver adaptively:

- **Bucket A\*** — A* with the Manhattan heuristic, but no heap: with
  unit edge costs `f = g + h` changes by 0 (step toward the exit) or
  +2 (step away), so two stacks hold the current-`f` and `f+2`
  frontiers. Equal-`f` cells pop depth-first and toward-exit
  neighbours are pushed last so they pop first. On open, low-wall,
  lattice and room grids this expands little more than the path.
- **Plain level BFS** over a translated byte grid — cheapest per cell
  on corridor-like mazes (perfect mazes, serpentines), detected when
  the A* probe's `f` races far past the Manhattan distance.
- **Smaller-frontier bidirectional BFS** storing only distance parity
  in the cell state — for twisty/looped mazes and for finishing fast
  when one side is trapped in a small component.
- A short **exit-side probe** after a cap abort on a nearly wall-free
  maze (barrier with/without a gap) before falling back to BFS.

See [NOTES.md](NOTES.md) for the design details and local benchmarks.

## License

MIT — see [LICENSE](LICENSE).
