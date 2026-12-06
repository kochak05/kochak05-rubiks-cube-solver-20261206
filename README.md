# Rubik's Cube Solver

A Rubik's Cube solver written from scratch, implementing
[Kociemba's two-phase algorithm](https://kociemba.org/math/twophase.htm)
in plain TypeScript with no dependencies. Built for the make.fun bounty
"Build the best Rubik's Cube solver, 6 December 2026" ($150 over 50 places).

## How it works

The cube is kept in Kociemba's cubie model (corner/edge permutation plus
orientation). The solver works in two phases:

- **Phase 1** brings the cube into the subgroup
  G1 = ⟨U, D, R2, F2, L2, B2⟩ — every corner and edge oriented and the four
  middle-slice edges back in the middle slice. It is tracked by three
  coordinates (corner twist 2187, edge flip 2048, middle-slice position 495)
  with two exact pruning tables (flip+slice, twist+slice) built by
  breadth-first search.
- **Phase 2** solves inside G1 using only the 10 subgroup moves, tracked by
  corner permutation (40320), U/D edge permutation (40320) and middle-edge
  permutation (24), again with exact BFS pruning tables.

Both phases are iterative-deepening A\* (IDA\*). Phase 1 enumerates many
solutions; each is a candidate whose phase-2 lower bound is known, and
phase 2 is run on the most promising candidates first, always keeping the
shortest total solution found. After the first solution, the search keeps
going under a node budget, so longer searches find shorter solutions —
the same idea as Cube Explorer's "keep searching" mode.

All tables are generated at startup from the move definitions in `main.ts`
(about 0.4 s); nothing is copied from any solver.

## Determinism

Every budget is a node count — the program never reads the wall clock and
uses no randomness — so two runs write byte-identical outputs.

## Usage

```
node main.ts
```

Reads `$MAKEFUN_INPUT_DIR/<id>/cube.txt` (default `/input`, ids `i001`..`i010`,
each a 54-letter facelet string) and writes
`$MAKEFUN_OUTPUT_DIR/<id>/solution.txt` (default `/output`), creating each
output directory. A solution is a whitespace-separated move string in the
half-turn metric (U, U2, U', R, …, B').

## Practice result

On the kit's practice set (10 cubes, scrambles of length 16–18):

| instance | moves | points |
|----------|------:|-------:|
| i001 | 20 | 712.0 |
| i002 | 20 | 592.0 |
| i003 | 20 | 650.0 |
| i004 | 21 | 555.6 |
| i005 | 19 | 767.3 |
| i006 | 20 | 592.0 |
| i007 | 21 | 664.4 |
| i008 | 18 | 755.6 |
| i009 | 19 | 698.6 |
| i010 | 20 | 650.0 |

Total score **663,744** (average 19.8 moves), above the house baseline
two-phase 1.0.0 (585,405 on the same practice set). Full run takes
~11.4 s on one CPU, well inside the 60-second wall.
