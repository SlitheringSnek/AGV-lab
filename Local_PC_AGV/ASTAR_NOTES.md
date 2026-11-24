# A* path planning: notes for Task 3 (and the defence)

Code: `Local_PC_AGV/amsagv/amsagv/planning.py` (`find_path`, `generate_actions`).

## Learning material

- **Red Blob Games, "Introduction to the A\* Algorithm"**:
  https://www.redblobgames.com/pathfinding/a-star/introduction.html
  Interactive. Builds up from Breadth First Search → Dijkstra → Greedy Best-First → A*, with the same
  frontier/`came_from`/`cost_so_far` ideas we use (`open_list`, `prev`, `g`).
- **Our animation**: `Local_PC_AGV/astar_animation.html`. Open it in a browser and step through A* on
  a small A–F example: open/closed lists, a row being updated when a shorter way is found, and a row kept
  when the new way is longer. The online copy (private, owner only) is https://claude.ai/artifact/2ZMoCwvn9Xsj75NvxqR86Z.
- Original paper: P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination
  of Minimum Cost Paths", IEEE Trans. Systems Science and Cybernetics, 1968.

## 1. The problem

The track is a **directed, weighted graph** stored in `graph_gen.py`:

```
tag_map[tag] = (left_id, left_len, right_id, right_len [, straight_id, straight_len])
```

- Nodes are tags. Tags 1–20 are real NFC tags, 101+ are virtual tags at splits/merges (no NFC chip).
- An edge `tag → left_id` has weight `left_len` (metres along the line). `0` means no edge.
- Directed, because the AGV drives the line in one direction only.
- `tag_dets[tag] = (x, y)` gives the position of each tag, used for the heuristic.

Task: given `start_id` and `goal_id`, find the list of tags with the **shortest total length**.

## 2. The three numbers per node

| Symbol | Meaning | In our code |
|---|---|---|
| `g(n)` | real distance already driven from start to `n` along the line | `row[1]` |
| `h(n)` | **guess** of what is left: straight line from `n` to the goal | `h(tag_id)` |
| `f(n)` | `g(n) + h(n)`, estimated total length of a path through `n` | `row[2]` |
| `prev(n)` | the node we came from on the best known way to `n` | `row[3]`, `closed[n]` |

```
h(n) = sqrt((x_n − x_goal)² + (y_n − y_goal)²)
```

- **Open list**: nodes we have reached but whose distance may still get shorter (the "frontier").
- **Closed list**: nodes whose shortest distance is final.

## 3. Pseudocode

```
A_STAR(start, goal):
    open   ← { [start, g=0, f=h(start), prev=None] }
    closed ← {}                                   # node → prev

    while open is not empty:
        cur ← row in open with the smallest f      # sort by f, pop(0)
        remove cur from open
        closed[cur] ← cur.prev

        if cur == goal:
            return REBUILD_PATH(closed, goal)

        for each edge (cur → nxt) with length d:
            if nxt in closed: continue             # already final
            g_new ← cur.g + d
            if nxt not in open:
                add [nxt, g_new, g_new + h(nxt), cur] to open
            else if g_new < open[nxt].g:           # found a shorter way
                open[nxt].g    ← g_new
                open[nxt].f    ← g_new + h(nxt)     # h does not change
                open[nxt].prev ← cur
            # else: the new way is longer → keep the old row

    return []                                      # goal not reachable

REBUILD_PATH(closed, goal):
    path ← []
    n ← goal
    while n is not None:
        path.append(n);  n ← closed[n]
    return reverse(path)
```

The Python in `planning.py` is this pseudocode almost line for line
(`open_list.sort(key=lambda x: x[2])`, `open_list.pop(0)`, `closed[node] = prev`, …).

## 4. Worked example (same graph as the animation)

Points: A(0,2) B(2,4) C(2,0) D(4,2) E(6,4) F(8,2). Start A, goal F.
Edges (length): A–B 3.0, A–C 3.0, B–D 4.5, C–D 3.0, B–E 4.2, D–E 3.2, D–F 6.0, E–F 3.0.
h to F: A 8.00, B 6.32, C 6.32, D 4.00, E 2.83, F 0.

| # | Pop (smallest f) | What happens to the neighbours | Open after (node g / f / prev) |
|---|---|---|---|
| 0 | – | start | A 0 / 8.00 / – |
| 1 | A (f 8.00) | add B, add C | B 3.0 / 9.32 / A, C 3.0 / 9.32 / A |
| 2 | B (f 9.32, tie with C, B came first) | A closed → skip; add D; add E | C 3.0 / 9.32, E 7.2 / 10.03 / B, D 7.5 / 11.50 / B |
| 3 | C (f 9.32) | A skip; **D: 3.0 + 3.0 = 6.0 < 7.5 → UPDATE** g 7.5→6.0, f 11.50→10.00, prev B→C | D 6.0 / 10.00 / C, E 7.2 / 10.03 / B |
| 4 | D (f 10.00) | B, C skip; **E: 6.0 + 3.2 = 9.2 ≥ 7.2 → KEEP**; add F | E 7.2 / 10.03 / B, F 12.0 / 12.00 / D |
| 5 | E (f 10.03) | B, D skip; **F: 7.2 + 3.0 = 10.2 < 12.0 → UPDATE**, prev D→E | F 10.2 / 10.20 / E |
| 6 | F = goal | stop | – |

Walk back through prev: F ← E ← B ← A → path **A → B → E → F**, length 3.0 + 4.2 + 3.0 = **10.2**.

## 5. Why it gives the shortest path

- **Admissible heuristic**: `h(n)` never overestimates the real remaining distance, because no path along
  the line can be shorter than the straight line. → A* returns an optimal path.
- **Consistent (monotone) heuristic**: for every edge `a → b` with length `d`, `h(a) ≤ d + h(b)`
  (triangle inequality, and `d` ≥ straight line from a to b). → `f` never decreases along a path, so the
  first time a node is popped its `g` is already the shortest. That is why we may **skip closed nodes**
  and never reopen them.
- **Checked in code**: for all 63 × 63 = 3969 start/goal pairs on the lab map, A* gave the same length as
  a plain Dijkstra. (Six straight edges have length = straight line only because of rounding to 3 decimals.
  This does not break anything.)

## 6. A* vs Dijkstra vs Greedy

| Algorithm | Picks next node by | Shortest path? | Nodes explored |
|---|---|---|---|
| Dijkstra | smallest `g` (= A* with `h = 0`) | yes | many: grows in circles around the start |
| Greedy best-first | smallest `h` only | **no** guarantee | few |
| A* | smallest `g + h` | yes (with admissible h) | fewer than Dijkstra: pulled toward the goal |

The Red Blob page shows exactly these three side by side.

## 7. From path to actions (`generate_actions`)

For each step `a → b` in the path, find which slot of `tag_map[a]` holds `b`:

| slot | action |
|---|---|
| 0 | `'left'`: follow the left edge of the line, so we take the left branch at the next split |
| 2 | `'right'`: follow the right edge |
| 4 | `'straight'` |

Output per step: `(direction, next_tag, distance)`. Example 2 → 12:

```
path    = [2, 3, 112, 12]
actions = [('left', 3, 0.217), ('right', 112, 0.375), ('right', 12, 0.437)]
```

On the robot: real tags (1–20) are confirmed by the NFC reader, virtual tags (101+) must be detected by
the travelled distance (`line.distance`).

## 8. Complexity (if asked)

- Our version uses a Python list, sorts it every iteration and searches it linearly: roughly O(V² log V).
  With 63 nodes this takes well under a millisecond, so it does not matter.
- Standard improvement: a binary heap (`heapq`) for the open list plus a dict for `g`
  → O((V + E) log V).

## 9. Likely questions

- *Why Euclidean distance as h?* It is cheap, always ≤ the real line length (admissible and consistent),
  so the result is still optimal while fewer nodes are explored than with Dijkstra.
- *What if h overestimated?* A* could return a non-shortest path (it would become partly greedy).
- *What if h = 0?* A* becomes Dijkstra: still optimal, just explores more.
- *Why update a row in the open list?* A node can be reached first by a longer way. When a shorter way
  appears before the node is popped, we must lower its g/f and change prev, otherwise the final path could
  go the longer way (see steps 3 and 5 in the example).
- *Why never update closed nodes?* With a consistent h, a node's g is already minimal when it is popped.
- *What if there is no path?* The open list empties and `find_path` returns `[]`.
- *Ties in f?* Python's sort is stable, so the node added first is popped first. Any order still gives
  a shortest path.
