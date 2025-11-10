# Assignment 1 Report - EV Pathfinder

**Course:** CEN352 - Artificial Intelligence  
**Student:** Muhamed Tereziu  
**Topic:** Search and Problem-Solving Agent (BFS vs A*)  
---

## 1. Introduction
This project focuses on implementing and comparing two search algorithms - **Breadth-First Search (BFS)** and **A\*** - in a custom, real-world problem domain named **EV Pathfinder**.  
The scenario models an **electric vehicle (EV)** that must travel between multiple cities while managing limited battery capacity and charging time.  
The purpose is to analyze how uninformed and informed search strategies behave under **resource constraints** such as battery range and charging rates.

---

## 2. Problem Domain

### 2.1 Description
The EV Pathfinder problem simulates a network of cities labeled **A to F**, connected by roads of various distances.  
The EV must travel from **A (start)** to **F (goal)** while ensuring it never fully depletes its battery.  
It can recharge only when necessary, and every leg of the journey must end with a **minimum of 10 km of reserve range**.

### 2.2 Constraints
- **Maximum battery capacity:** defined by the user (default 300 km).  
- **Starting battery charge:** user input (e.g., 140 km).  
- **Travel speed:** 1 km per minute.  
- **Charging rate:** 2 km per minute.  
- **Safety reserve:** 10 km of battery left after every leg.  

### 2.3 Objective
Find the **shortest total travel time** (in minutes), considering both **driving** and **charging** time, while satisfying the 10 km reserve rule.

---

## 3. Algorithms Implemented

### 3.1 Breadth-First Search (BFS)
BFS is an **uninformed search** strategy that explores all nodes level by level.  
It returns the **path with the fewest segments** from A to F, but it does not consider road distances or battery usage.

**Characteristics:**
- Uses a queue (FIFO).  
- Complete (guaranteed to find a solution if one exists).  
- Not optimal for variable distances.  
- Time and space complexity: O(V + E).

### 3.2 A* Search (Simplified Dijkstra)
A* (with a zero heuristic, effectively Dijkstra’s Algorithm) is an **informed search** method.  
It expands paths in order of their **lowest total cost**, where cost = travel time + charging time.

At each step:
1. If the next road is longer than the usable range, it’s skipped.  
2. If the current battery is insufficient, the EV **charges only enough** to reach the next city with **10 km left**.  
3. The algorithm keeps track of total time spent and expands the lowest-time path first.

**Characteristics:**
- Complete and optimal (for non-negative edge costs).  
- Time complexity: O(E log V) due to the priority queue.  
- More memory-intensive than BFS, but yields faster overall trip times.

---

## 4. Evaluation and Comparison

| Criterion            | BFS                                    | A*                                 |
|----------------------|----------------------------------------|------------------------------------|
| **Type**             | Uninformed                             | Informed                           |
| **Completeness**     | Complete                               | Complete                           |
| **Optimality**       | Not optimal                            |  Optimal                           |
| **Performance**      | Simple but inefficient for real travel | Faster and more realistic planning |

### Example Output
```
Battery max range (km) [300]:
Starting battery (km) [220]: 

bfs : A-B 58.0 km , 162.0 km left
bfs : B-D 62.0 km , 100.0 km left
bfs : charged for 25.0min , 150.0 km available
bfs : D-F 140.0 km , 10.0 km left
bfs : total 285.0 min
a* : A-C 95.0 km , 125.0 km left
a* : C-E 76.0 km , 49.0 km left
a* : charged for 14.5min , 78.0 km available
a* : E-F 68.0 km , 10.0 km left
a* : total 253.5 min
```

When road distances vary, **A\*** typically achieves a lower total time by prioritizing shorter travel + charge combinations.

---

## 5. Discussion and Analysis

The EV Pathfinder domain is **non-trivial** and models real-world reasoning about travel under constraints.  
It demonstrates how AI search can adapt to problems involving both **pathfinding** and **resource management**.

### Observations
- BFS guarantees a valid route but wastes time exploring all options equally.  
- A* intelligently minimizes the total trip time.  
- Charging decisions significantly affect the final result.  
- The fixed 10 km reserve constraint adds realism, simulating safety planning in electric vehicles.

### Key Insights
- **BFS** is suitable for structure testing or small graphs.  
- **A\***  is practical for real EV routing and logistics optimization.  
- Future improvements could include adding **charging station constraints**, **dynamic speeds**, or **energy cost factors**.

---

## 6. Code Quality and Implementation

The Python code is modular and readable. Each function handles a clear task:
- `build_graph()`: collects road distances from user input.  
- `bfs()`: finds a simple path using breadth-first search.  
- `astar_minutes()`: computes the optimal path using A*.  
- `simulate()`: runs the EV through the path, handling charge logic.  
- `print_compact()`: prints readable results step-by-step.

The code runs without errors and produces consistent, reproducible outputs.

---

## 7. Conclusion

The **EV Pathfinder** project successfully meets the goals of the assignment:
- A unique and realistic **custom problem domain**.  
- Two search algorithms: **BFS (uninformed)** and **A\* (informed)**.  
- Comparative evaluation based on completeness, complexity, and optimality.  
- Clear analysis of algorithm trade-offs and real-world applications.

**Result:**  
A* achieves the best route in minimum time, while BFS provides a baseline for exploration completeness.

---

## 8. References
- Lecture Notes: ARTIFICIAL INTELLIGENCE - Lesson 3 – Local Search & Heuristics
- Python Standard Library: `heapq`, `collections.deque`.  


---
