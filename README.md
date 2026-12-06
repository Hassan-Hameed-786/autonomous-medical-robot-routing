# Autonomous Medical-Supply Robot: Safe Routing with BFS, DFS, Greedy Best-First and A*

[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/Hassan-Hameed-786/autonomous-medical-robot-routing/blob/main/CEA1_Robot_Routing_231814.ipynb) ![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white) ![NetworkX](https://img.shields.io/badge/NetworkX-graphs-555555) ![Algorithms](https://img.shields.io/badge/Search-BFS%20%7C%20DFS%20%7C%20GBFS%20%7C%20A*-black)

A hospital robot starts at its **Charging Station (S)**, collects an emergency medicine kit from the **Pharmacy (P)** and delivers it to the **Emergency Unit (D)**. The corridors form a *directed* graph, and three locations (C = CT-Scan Room, H = Hazmat Store, K = Kitchen) are blocked, so the robot must never enter them. Four search algorithms plan the two phases **S → P** and **P → D** and are compared on hops, personalised cost, nodes expanded and optimality.

> **Result:** A* finds the cheapest safe delivery route **S → B → F → G → P → J → L → D** with total cost **26**, which is 27.8% cheaper than BFS and Greedy Best-First (36) and 42.2% cheaper than DFS (45).

Complex Engineering Activity 1 (CEA-1), **MT-486L Artificial Intelligence Lab**, Department of Mechatronics Engineering, Air University. Author: **Hassan Hameed (231814)**. Instructor: Engr. Osama Zulfiqar.

**Documents:** [Full project report (PDF)](docs/CEA1_Report_Hassan_Hameed_231814.pdf) · [Theoretical calculations (PDF)](docs/Theoretical_Calculations_Hassan_Hameed_231814.pdf) · [Program output](outputs/program_output.txt) · [Notebook](CEA1_Robot_Routing_231814.ipynb)

## Contents

- [The map](#the-map)
- [Personalised edge costs](#personalised-edge-costs)
- [Heuristic](#heuristic)
- [Algorithms](#algorithms)
- [Results](#results)
- [Verification](#verification)
- [Run it yourself](#run-it-yourself)
- [Google Colab screenshots](#google-colab-screenshots)
- [Repository structure](#repository-structure)
- [References](#references)

## The map

![Original directed map with node states and edge numbers](outputs/original_map.png)

| Node | Location | State |
|:-:|---|:-:|
| S | Charging Station (start) | 0 – clear |
| P | Pharmacy (pickup) | 0 – clear |
| D | Emergency Unit (destination) | 0 – clear |
| A | Admin Block | 0 – clear |
| B | Blood Bank | 0 – clear |
| C | CT-Scan Room | **1 – blocked** |
| E | Elevator Hall | 0 – clear |
| F | First-Aid Store | 0 – clear |
| G | General Ward | 0 – clear |
| H | Hazmat Store | **1 – blocked** |
| I | ICU Corridor | 0 – clear |
| J | Junction Hall | 0 – clear |
| K | Kitchen | **1 – blocked** |
| L | Lift Lobby | 0 – clear |
| M | Maternity Wing | 0 – clear |

The graph has 15 nodes and 21 one-way corridors (E1 to E21). The blocked nodes sit on tempting short cuts: S → C → P would cost only 5 and P → H → D only 6, so a planner that ignored obstacles would pick them. The code removes blocked nodes in a single `neighbours()` function, so no algorithm can ever reach them.

## Personalised edge costs

Each edge gets a cost from the roll number `r = "231814"`, using the digits cyclically:

```text
c(Ei) = 1 + int( r[ (i - 1) mod 6 ] )        ->   costs repeat 3, 4, 2, 9, 2, 5
```

| Edge | Corridor | Digit | Cost | | Edge | Corridor | Digit | Cost |
|:-:|:-:|:-:|:-:|---|:-:|:-:|:-:|:-:|
| E1 | S → A | 2 | **3** | | E12 | P → I | 4 | **5** |
| E2 | S → B | 3 | **4** | | E13 | P → J | 2 | **3** |
| E3 | S → C | 1 | **2** | | E14 | H → D | 3 | **4** |
| E4 | A → E | 8 | **9** | | E15 | I → K | 1 | **2** |
| E5 | B → F | 1 | **2** | | E16 | I → L | 8 | **9** |
| E6 | B → G | 4 | **5** | | E17 | J → L | 1 | **2** |
| E7 | C → P | 2 | **3** | | E18 | J → M | 4 | **5** |
| E8 | E → F | 3 | **4** | | E19 | K → D | 2 | **3** |
| E9 | F → G | 1 | **2** | | E20 | L → D | 3 | **4** |
| E10 | G → P | 8 | **9** | | E21 | M → L | 1 | **2** |
| E11 | P → H | 1 | **2** | | | | | | |

![Cost-weighted map with the A* route](outputs/cost_weighted_map_astar_route.png)

## Heuristic

`h_G(v)` is the minimum number of edges from `v` to the goal `G` with obstacles ignored, computed by a breadth-first search backwards from the goal. Every edge costs at least 1, so `h_G(v)` never overestimates the true remaining cost: the heuristic is **admissible** (and consistent), which is what makes A* optimal.

| v | S | P | D | A | B | C | E | F | G | H | I | J | K | L | M |
|---|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|
| h_P(v) | 2 | 0 | 0 | 4 | 2 | 1 | 3 | 2 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| h_D(v) | 4 | 2 | 0 | 6 | 4 | 3 | 5 | 4 | 3 | 1 | 2 | 2 | 1 | 1 | 2 |

## Algorithms

| Method | Frontier | Expands next | Tie-breaking | Uses edge costs? |
|---|---|---|---|---|
| BFS | FIFO queue | shallowest node | alphabetical | no |
| DFS | LIFO stack | most recently added node | alphabetical (pushed in reverse) | no |
| Greedy Best-First | min-heap | smallest h(v) | alphabetical | no |
| A* | min-heap | smallest f(v) = g(v) + h(v) | lower g, then alphabetical | yes, via g(v) |

The search functions are based on the graph-search functions of [aima-python](https://github.com/aimacode/aima-python) ([`search.py`](https://github.com/aimacode/aima-python/blob/master/aima/search.py)) and were rewritten for this problem: plain adjacency lists instead of `Problem`/`Node` classes, an obstacle filter, alphabetical tie-breaking, goal test on expansion so that expanded counts are comparable, and the personalised cost and heuristic.

## Results

| Method | S → P route | P → D route | Hops | Cost | Nodes expanded | Minimum cost guaranteed |
|---|---|---|:-:|:-:|:-:|:-:|
| BFS | S → B → G → P | P → I → L → D | 3 + 3 = 6 | 18 + 18 = 36 | 7 + 6 = 13 | no (minimum hops only) |
| DFS | S → A → E → F → G → P | P → I → L → D | 5 + 3 = 8 | 27 + 18 = 45 | 6 + 4 = 10 | no |
| GBFS | S → B → G → P | P → I → L → D | 3 + 3 = 6 | 18 + 18 = 36 | 4 + 4 = 8 | no |
| **A*** | S → B → F → G → P | P → J → L → D | 4 + 3 = 7 | 17 + 9 = **26** | 7 + 5 = 12 | **yes** |

![Total cost, hops and nodes expanded](outputs/comparison_chart.png)

**What the numbers show**

- **BFS** always finds the fewest hops (3 + 3), but fewest hops is not cheapest: S → B → G → P costs 18, while the 4-hop S → B → F → G → P costs 17.
- **DFS** dives down the alphabetically first branch (A) and returns the longest and most expensive route (cost 45).
- **Greedy Best-First** expands the fewest nodes (8) but follows `h` alone and pays for the expensive corridors B → G (5) and I → L (9).
- **A*** adds the real cost `g` to `h`, corrects its route to G through F (g = 8 instead of 9) and is the only method that guarantees the minimum cost: **26**.

The complete printed output of the Colab run is in [`outputs/program_output.txt`](outputs/program_output.txt).

## Verification

Every obstacle-free route of each phase was enumerated (by hand and by `all_safe_paths`) to confirm that BFS returns the minimum hops and A* the minimum cost:

| Phase | Route | Hops | Cost |
|---|---|:-:|:-:|
| S → P | S → B → F → G → P | 4 | 17 ⭐ A* |
| S → P | S → B → G → P | 3 | 18 |
| S → P | S → A → E → F → G → P | 5 | 27 |
| P → D | P → J → L → D | 3 | 9 ⭐ A* |
| P → D | P → J → M → L → D | 4 | 14 |
| P → D | P → I → L → D | 3 | 18 |

## Run it yourself

**Google Colab (no installation):** click [![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/Hassan-Hameed-786/autonomous-medical-robot-routing/blob/main/CEA1_Robot_Routing_231814.ipynb) and choose *Runtime → Run all*.

**Locally:**

```bash
git clone https://github.com/Hassan-Hameed-786/autonomous-medical-robot-routing.git
cd autonomous-medical-robot-routing
pip install -r requirements.txt
python cea1_robot_routing.py
```

The program prints the node states, the 21 edge costs, both heuristic tables, every method's path, hops, cost and expansion order, the comparison table and the verification list, and then draws both maps.

To try another roll number, change `ROLL` at the top of the code: all costs, routes and tables update.

## Google Colab screenshots

![The notebook in Google Colab](screenshots/colab_notebook.png)

<details>
<summary>Every notebook cell with its output (click to expand)</summary>


**Cell [1]: Imports and roll number**

![Cell 1](screenshots/colab_cell_1.png)

**Cell [2]: Graph design**

![Cell 2](screenshots/colab_cell_2.png)

**Cell [3]: Search algorithms**

![Cell 3](screenshots/colab_cell_3.png)

**Cell [4]: Edge costs and heuristic tables**

![Cell 4](screenshots/colab_cell_4.png)

**Cell [5]: Every method on both phases**

![Cell 5](screenshots/colab_cell_5.png)

**Cell [6]: Comparison table**

![Cell 6](screenshots/colab_cell_6.png)

**Cell [7]: Verification**

![Cell 7](screenshots/colab_cell_7.png)

**Cell [8]: Maps**

![Cell 8](screenshots/colab_cell_8.png)

</details>

![Maps drawn by the notebook](outputs/colab_maps_output.png)

## Repository structure

```text
cea1_robot_routing.py                  complete program (Python 3)
CEA1_Robot_Routing_231814.ipynb        Google Colab notebook, saved with the outputs of the run
requirements.txt                       networkx, matplotlib, pandas
outputs/program_output.txt             full printed output of the Colab run
outputs/*.png                          maps, A* route and comparison chart
screenshots/                           Google Colab screenshots of every cell
docs/                                  project report (PDF) and theoretical calculations (PDF)
```

## References

1. S. Russell and P. Norvig, *Artificial Intelligence: A Modern Approach*, 4th ed., Pearson, 2021.
2. aimacode, [aima-python](https://github.com/aimacode/aima-python), Python implementations of the AIMA algorithms.
3. P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Trans. Systems Science and Cybernetics*, 4(2), 100–107, 1968.
4. [NetworkX](https://networkx.org) and [Matplotlib](https://matplotlib.org) for the maps.
