# EV Pathfinder — v2.0

## What's New
- Added **A\*** EV-aware pathfinding (charges just enough to reach next city + 10 km left).  
- Added **Matplotlib animation** for visualizing **BFS** and **A\*** exploration.  
- Integrated `animate_ev.py` directly in `main.py` — runs automatically if selected.  
- User can choose to **visualize the algorithm** after running the main simulation.  
- Works with the same graph and battery parameters from `main.py` (no re-prompting).  

---

## How to Run

### Run the simulation
```bash
python main.py
```

You’ll be prompted for:
- Road distances (press Enter to use defaults)
- Battery range and starting charge

After BFS and A\* results, it will ask:
```
Do you want to visualize the algorithm? (y/n):
```

### View the animation
If you enter **y**, you’ll see a Matplotlib window showing:
- Frontier nodes (currently in queue)
- Explored nodes
- Final shortest path

Then choose:
```
Algorithm [bfs/a*] (default bfs):
```
to see either BFS or A\* exploration in real time.

---

## Requirements
Install dependencies once:
```bash
python pip install -r requirements.txt
```

(`requirements.txt` only needs `matplotlib>=3.5`)

---
