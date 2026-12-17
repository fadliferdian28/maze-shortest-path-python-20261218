# maze-shortest-path-python-20261218

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/fadliferdian28/maze-shortest-path-python-20261218/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/fadliferdian28/maze-shortest-path-python-20261218/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

A density-adaptive maze shortest-path solver: bucket-queue A* with a Manhattan heuristic on sparse mazes (with an expansion cap that falls back to BFS), smaller-frontier bidirectional BFS on dense mazes, over a wall-padded bytearray grid.

## Run it

```sh
python3 -P -s main.py
```

It reads the single `/input/<id>.in` file (mazes separated by one empty line) and writes one shortest-path length per maze to `/output/<id>.out`, or `-1` when the exit is unreachable. `MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` override the directories.

---

<sub>Entered on [make.fun](https://make.fun/?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
