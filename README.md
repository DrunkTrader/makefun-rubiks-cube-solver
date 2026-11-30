# Rubik's cube solver (make.fun bounty)

`main.ts` solves each 3x3x3 instance with a Kociemba two-phase search run exhaustively under a shrinking length bound.
It tries six views of every cube (three axis rotations, each also inverted), keeps the shortest verified solution and
stops on a node budget, never the clock, so two runs write identical bytes. Pruning tables are built at startup:
phase-1 pair tables, phase-2 pair tables, and exact distances for every phase-1 state within 7 moves of the goal
(kept as small bit filters). No network, no files outside /input and /output.

Local run: `MAKEFUN_INPUT_DIR=in MAKEFUN_OUTPUT_DIR=out node main.ts`
