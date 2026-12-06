# ==============================================================================
# CEA-1 : Autonomous Medical-Supply Robot - Safe Routing & Search Evaluation
# Student : Hassan Hameed      Roll No : 231814
# Case 1  : BFS, DFS (unweighted, hops)   |   Case 2 : GBFS, A* (personalised costs)
# Mission : S (Charging Station) -> P (Pharmacy) -> D (Emergency Unit)
# ==============================================================================
import heapq
from collections import deque
import pandas as pd
import networkx as nx
import matplotlib.pyplot as plt

ROLL = "231814"                    # kept as a string so leading zeros are preserved

# ---------------- 1. Graph design --------------------------------------------
# node: (hospital location, state)   state 0 = accessible, 1 = blocked
NODES = {"S": ("Charging Station", 0), "P": ("Pharmacy", 0), "D": ("Emergency Unit", 0),
         "A": ("Admin Block", 0), "B": ("Blood Bank", 0), "C": ("CT-Scan Room", 1),
         "E": ("Elevator Hall", 0), "F": ("First-Aid Store", 0), "G": ("General Ward", 0),
         "H": ("Hazmat Store", 1), "I": ("ICU Corridor", 0), "J": ("Junction Hall", 0),
         "K": ("Kitchen", 1), "L": ("Lift Lobby", 0), "M": ("Maternity Wing", 0)}
STATE = {n: s for n, (_, s) in NODES.items()}

# Ordered directed edge list: index 0 -> E1, index 1 -> E2, ... (order fixes the costs)
EDGES = [("S", "A"), ("S", "B"), ("S", "C"), ("A", "E"), ("B", "F"), ("B", "G"),
         ("C", "P"), ("E", "F"), ("F", "G"), ("G", "P"),
         ("P", "H"), ("P", "I"), ("P", "J"), ("H", "D"), ("I", "K"), ("I", "L"),
         ("J", "L"), ("J", "M"), ("K", "D"), ("L", "D"), ("M", "L")]

# Personalised cost  c(Ei) = 1 + int(r[(i-1) mod 6])   (enumerate gives i-1 directly)
COST = {e: 1 + int(ROLL[i % len(ROLL)]) for i, e in enumerate(EDGES)}

# Adjacency list with neighbours in alphabetical order (reproducible results)
GRAPH = {n: sorted(v for u, v in EDGES if u == n) for n in NODES}


def neighbours(u):
    """Successors of u that are NOT blocked -> the robot can never enter an obstacle."""
    return [v for v in GRAPH[u] if STATE[v] == 0]


def heuristic(goal):
    """h_G(v) = min #edges v -> goal, obstacles IGNORED (BFS backwards from goal).
    h_G(goal) = 0 and h_G(v) = 0 if the goal is unreachable from v."""
    h, q = {goal: 0}, deque([goal])
    while q:
        v = q.popleft()
        for u, w in EDGES:                       # u -> v edge means u is one hop further
            if w == v and u not in h:
                h[u] = h[v] + 1
                q.append(u)
    return {n: h.get(n, 0) for n in NODES}


def path_cost(path):
    return sum(COST[(path[k], path[k + 1])] for k in range(len(path) - 1))


# ---------------- 2. Search algorithms ---------------------------------------
# All four return (path, expansion_order). Goal test is done when a node is EXPANDED.
def bfs(s, g):
    frontier, seen, order = deque([[s]]), {s}, []           # FIFO queue of paths
    while frontier:
        path = frontier.popleft(); u = path[-1]; order.append(u)
        if u == g: return path, order
        for v in neighbours(u):
            if v not in seen:
                seen.add(v); frontier.append(path + [v])
    return None, order


def dfs(s, g):
    stack, visited, order = [[s]], set(), []                # LIFO stack of paths
    while stack:
        path = stack.pop(); u = path[-1]
        if u in visited: continue
        visited.add(u); order.append(u)
        if u == g: return path, order
        for v in reversed(neighbours(u)):                   # reversed -> A..Z popped first
            if v not in visited: stack.append(path + [v])
    return None, order


def gbfs(s, g, h):
    frontier, seen, order = [(h[s], s, [s])], {s}, []       # priority (h, name)
    while frontier:
        _, u, path = heapq.heappop(frontier); order.append(u)
        if u == g: return path, order
        for v in neighbours(u):
            if v not in seen:
                seen.add(v); heapq.heappush(frontier, (h[v], v, path + [v]))
    return None, order


def astar(s, g, h):
    frontier, best, closed, order = [(h[s], 0, s, [s])], {s: 0}, set(), []
    while frontier:                                         # priority (f, g, name)
        f, gc, u, path = heapq.heappop(frontier)
        if u in closed: continue
        closed.add(u); order.append(u)
        if u == g: return path, order
        for v in neighbours(u):
            ng = gc + COST[(u, v)]                          # g(v) = g(u) + c(u, v)
            if v not in closed and ng < best.get(v, float("inf")):
                best[v] = ng
                heapq.heappush(frontier, (ng + h[v], ng, v, path + [v]))
    return None, order


# ---------------- 3. Edge costs and heuristic tables -------------------------
H = {"P": heuristic("P"), "D": heuristic("D")}
print(f"Roll number r = {ROLL}\n\nNode states:")
for n, (name, s) in NODES.items():
    print(f"  {n}  {name:<17} {'1 (blocked)' if s else '0 (clear)'}")

print("\nOrdered edge list:  c(Ei) = 1 + int(r[(i-1) mod 6])")
for i, (u, v) in enumerate(EDGES, 1):
    k = (i - 1) % len(ROLL)
    print(f"  E{i:<2} {u}->{v}   r[{k}] = {ROLL[k]}   c = 1 + {ROLL[k]} = {COST[(u, v)]}")

print("\nHeuristic tables (min hops to goal, obstacles ignored):")
print(pd.DataFrame(H).T.rename(index=lambda g: f"h_{g}(v)").to_string())

# ---------------- 4. Run every method on both phases -------------------------
METHODS = {"BFS": lambda s, g: bfs(s, g), "DFS": lambda s, g: dfs(s, g),
           "GBFS": lambda s, g: gbfs(s, g, H[g]), "A*": lambda s, g: astar(s, g, H[g])}
arrow = "->".join
results = {}
for m, run in METHODS.items():
    print(f"\n===== {m} =====")
    for s, g in (("S", "P"), ("P", "D")):
        path, order = run(s, g)
        results[m, g] = (path, order)
        print(f"  {s}->{g}  path: {arrow(path):<14} hops = {len(path) - 1}  "
              f"cost = {path_cost(path):<3} expanded ({len(order)}): {', '.join(order)}")

# ---------------- 5. Comparison table ----------------------------------------
GUARANTEE = {"BFS": "No (min-hop only)", "DFS": "No", "GBFS": "No", "A*": "Yes"}
rows = []
for m in METHODS:
    (p1, o1), (p2, o2) = results[m, "P"], results[m, "D"]
    h1, h2, c1, c2 = len(p1) - 1, len(p2) - 1, path_cost(p1), path_cost(p2)
    rows.append({"Method": m, "S->P path": arrow(p1), "P->D path": arrow(p2),
                 "Hops": f"{h1}+{h2}={h1 + h2}", "Cost": f"{c1}+{c2}={c1 + c2}",
                 "Expanded": f"{len(o1)}+{len(o2)}={len(o1) + len(o2)}",
                 "Min-cost guaranteed": GUARANTEE[m]})
table = pd.DataFrame(rows)
print("\n" + table.to_string(index=False))

# ---------------- 6. Verification: list every obstacle-free route ------------
def all_safe_paths(u, g, path=None):
    path = path or [u]
    if u == g: return [path]
    return [p for v in neighbours(u) if v not in path for p in all_safe_paths(v, g, path + [v])]

print("\nVerification (exhaustive list of obstacle-free routes):")
for s, g in (("S", "P"), ("P", "D")):
    for p in sorted(all_safe_paths(s, g), key=path_cost):
        print(f"  {arrow(p):<14} hops = {len(p) - 1}  cost = {path_cost(p)}")

# ---------------- 7. Maps: original (states, E-numbers) and cost-weighted ----
POS = {"S": (0, 0), "A": (1, 1.3), "B": (1, 0), "C": (1.5, -1.3), "E": (2, 1.3),
       "F": (2, 0.6), "G": (3, 0), "P": (4, 0), "H": (5, -1.5), "I": (5, 0),
       "J": (5, 1.3), "K": (6, -0.5), "L": (6, 0.5), "M": (6, 1.6), "D": (7, 0)}
G = nx.DiGraph(EDGES)
color = ["gold" if n in "SPD" else "tomato" if STATE[n] else "lightgreen" for n in G]
best = [e for g in "PD" for e in zip(results["A*", g][0], results["A*", g][0][1:])]
fig, ax = plt.subplots(2, 1, figsize=(13, 10))
for k, labels in enumerate([{e: f"E{i + 1}" for i, e in enumerate(EDGES)}, COST]):
    nx.draw_networkx(G, POS, ax=ax[k], node_color=color, node_size=800, arrowsize=18,
                     font_weight="bold", edge_color="grey")
    if k:  # highlight the A* route on the cost-weighted map
        nx.draw_networkx_edges(G, POS, best, ax=ax[k], edge_color="blue", width=3,
                               arrowsize=18, node_size=800)
    nx.draw_networkx_edge_labels(G, POS, labels, ax=ax[k], font_size=9)
    ax[k].axis("off")
ax[0].set_title("Original map  (green = clear 0, red = blocked 1, gold = S/P/D)")
ax[1].set_title(f"Cost-weighted map, roll {ROLL}  (blue = A* optimal route)")
plt.tight_layout(); plt.show()
