# animate_ev.py
# Animation for BFS and A*.
# - If called with arguments from main.py, it uses those values.

import math, heapq
from collections import deque
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# Nice fixed layout
COORDS = {
    "A": (0.0, 0.0),
    "B": (1.2, 2.0),
    "C": (3.0, 0.8),
    "D": (2.0, 3.2),
    "E": (4.2, 2.4),
    "F": (5.2, 0.0),
}

# ---------- helpers to build graph if not provided ----------
def build_graph_interactive():
    defaults = {
        ("A","B"): 58, ("A","C"): 95,
        ("B","D"): 62, ("B","C"): 48,
        ("C","E"): 76, ("D","E"): 55,
        ("D","F"): 140, ("E","F"): 68
    }
    print("\n=== Distances (km) — Enter to keep default ===")
    edges = {}
    for (u,v), km in defaults.items():
        s = input(f"{u}-{v} [{km}]: ").strip()
        if s == "":
            edges[(u,v)] = km
        else:
            try:
                x = float(s)
                if x <= 0: raise ValueError
                edges[(u,v)] = x
            except:
                print("  invalid, kept default")
                edges[(u,v)] = km

    g = {}
    for (u,v), d in edges.items():
        g.setdefault(u, {})[v] = float(d)
        g.setdefault(v, {})[u] = float(d)
    return g

# ---------- BFS: yields exploration steps ----------
def bfs_steps(graph, start, goal):
    q = deque([start])
    parent = {start: None}
    frontier = set([start])
    explored = set()

    yield {"frontier": set(frontier), "explored": set(explored), "path": None, "info": f"BFS start at {start}"}

    while q:
        u = q.popleft()
        frontier.discard(u)
        explored.add(u)
        yield {"frontier": set(frontier), "explored": set(explored), "path": None, "info": f"visit {u}"}

        if u == goal:
            break

        for v in graph.get(u, {}):
            if v not in parent:
                parent[v] = u
                q.append(v)
                frontier.add(v)
                yield {"frontier": set(frontier), "explored": set(explored), "path": None, "info": f"enqueue {v}"}

    if goal in parent:
        path = []
        cur = goal
        while cur is not None:
            path.append(cur)
            cur = parent[cur]
        path.reverse()
        yield {"frontier": set(frontier), "explored": set(explored), "path": path, "info": f"path: {'->'.join(path)}"}
    else:
        yield {"frontier": set(frontier), "explored": set(explored), "path": [], "info": "no path"}

# ---------- A* (EV aware): yields exploration steps ----------
# State includes battery. Reserve is fixed 10 km.
def astar_ev_steps(graph, start, goal, max_range, start_km, travel_km_min=1.0, charge_km_min=2.0):
    reserve = 10.0
    usable  = max_range - reserve
    eps = 1e-9

    def h(_):  # keep heuristic 0 for clarity (Dijkstra behavior)
        return 0.0

    start_state = (start, int(round(start_km)))
    pq = [(h(start), 0.0, start_state)]
    came = {start_state: None}
    gval = {start_state: 0.0}

    # For node-level visualization (we may have multiple battery states per node)
    frontier_nodes = set([start])
    explored_nodes = set()

    yield {"frontier": set(frontier_nodes), "explored": set(explored_nodes), "path": None,
           "info": f"A* start {start} (b={int(round(start_km))})"}

    while pq:
        f, g_so_far, (u, b_int) = heapq.heappop(pq)
        b = float(b_int)

        # Mark node popped (even if other states exist)
        if u not in explored_nodes:
            explored_nodes.add(u)
        if u in frontier_nodes:
            frontier_nodes.discard(u)

        yield {"frontier": set(frontier_nodes), "explored": set(explored_nodes), "path": None,
               "info": f"pop {u} (time={g_so_far:.1f}, bat={b_int})"}

        if u == goal:
            # reconstruct node path (ignore battery in traceback for clarity)
            path = [u]
            cur = (u, b_int)
            while came[cur] is not None:
                cur = came[cur]
                path.append(cur[0])
            path.reverse()
            yield {"frontier": set(frontier_nodes), "explored": set(explored_nodes), "path": path,
                   "info": f"path: {'->'.join(path)} (time={g_so_far:.1f})"}
            return

        for v, d in graph.get(u, {}).items():
            if d > usable + eps:
                # Skip: impossible to finish with reserve
                continue

            target = d + reserve
            need = max(0.0, target - b)
            t_charge = need / charge_km_min
            t_drive  = d / travel_km_min
            step_cost = t_charge + t_drive

            # arrival battery
            new_b = reserve if need > eps else (b - d)
            if new_b + eps < reserve:
                continue

            nxt = (v, int(round(new_b)))
            new_g = g_so_far + step_cost
            if nxt not in gval or new_g < gval[nxt]:
                gval[nxt] = new_g
                came[nxt] = (u, b_int)
                heapq.heappush(pq, (new_g + h(v), new_g, nxt))
                frontier_nodes.add(v)
                info = f"relax {u}->{v} (d={d:.0f}, charge={t_charge:.1f}, drive={t_drive:.1f}, g={new_g:.1f}, b={int(round(new_b))})"
                yield {"frontier": set(frontier_nodes), "explored": set(explored_nodes), "path": None, "info": info}

    yield {"frontier": set(frontier_nodes), "explored": set(explored_nodes), "path": [], "info": "no path"}

# ---------- drawing ----------
def draw_base(ax, graph):
    # edges with distance labels
    for u in graph:
        for v, d in graph[u].items():
            if u < v:
                x1,y1 = COORDS[u]; x2,y2 = COORDS[v]
                ax.plot([x1,x2],[y1,y2], color="#c8c8c8", linewidth=1.6, zorder=1)
                mx,my = (x1+x2)/2, (y1+y2)/2
                ax.text(mx, my+0.08, f"{int(d)}", color="#666", fontsize=8, ha="center", va="center")

    # nodes base
    for n,(x,y) in COORDS.items():
        ax.scatter([x],[y], s=300, color="#ececec", edgecolors="#666", zorder=3)
        ax.text(x, y, n, ha="center", va="center", fontsize=12, zorder=4)

    ax.set_aspect("equal")
    ax.axis("off")

def update_frame(ax, graph, step, title):
    ax.clear()
    draw_base(ax, graph)

    frontier = step.get("frontier", set())
    explored = step.get("explored", set())
    path = step.get("path", None)

    # explored = orange, frontier = blue
    for n,(x,y) in COORDS.items():
        if n in explored:
            ax.scatter([x],[y], s=300, color="#ffcc80", edgecolors="#8a5a00", zorder=5)
        elif n in frontier:
            ax.scatter([x],[y], s=300, color="#b3d1ff", edgecolors="#235fa4", zorder=5)
        ax.text(x, y, n, ha="center", va="center", fontsize=12, zorder=6)

    # final path = green edges + nodes
    if path and len(path) >= 2:
        for i in range(len(path)-1):
            u, v = path[i], path[i+1]
            x1,y1 = COORDS[u]; x2,y2 = COORDS[v]
            ax.plot([x1,x2],[y1,y2], color="#2e7d32", linewidth=3.0, zorder=7)
        for n in path:
            x,y = COORDS[n]
            ax.scatter([x],[y], s=360, color="#81c784", edgecolors="#1b5e20", zorder=8)
            ax.text(x, y, n, ha="center", va="center", fontsize=12, zorder=9)

    ax.set_title(title, fontsize=13, pad=10)
    ax.text(0.02, 0.02, step.get("info",""), transform=ax.transAxes, fontsize=10, color="#333")

# ---------- main entry ----------
def main(graph=None, max_range=None, start_km=None, travel_km_min=1.0, charge_km_min=2.0):
    """
    If called from main.py, pass:
        main(graph=g, max_range=max_range, start_km=start_km,
             travel_km_min=TRAVEL, charge_km_min=CHARGE)
    Otherwise it will prompt for inputs.
    """
    start = "A"; goal = "F"

    if graph is None:
        print("EV Pathfinder — animation (standalone)")
        graph = build_graph_interactive()
        # battery prompts only if not provided
        s1 = input("\nBattery max range (km) [300]: ").strip()
        s2 = input("Starting battery (km) [220]: ").strip()
        try: max_range = float(s1) if s1 else 300.0
        except: max_range = 300.0
        try: start_km = float(s2) if s2 else 220.0
        except: start_km = 220.0

    algo = input("\nAlgorithm [bfs/a*] (default bfs): ").strip().lower() or "bfs"

    if algo == "a*":
        # Needs EV params; if any missing, fall back to sensible defaults
        if max_range is None: max_range = 300.0
        if start_km is None: start_km = 220.0
        steps = list(astar_ev_steps(graph, start, goal, max_range, start_km,
                                    travel_km_min, charge_km_min))
        title = f"A* (EV-aware, 10 km reserve)"
    else:
        steps = list(bfs_steps(graph, start, goal))
        title = "BFS (fewest hops)"

    fig, ax = plt.subplots(figsize=(7.6, 4.4))
    fig.canvas.manager.set_window_title(f"EV Pathfinder — {title}")

    def anim(i):
        update_frame(ax, graph, steps[i], title)

    ani = FuncAnimation(fig, anim, frames=len(steps), interval=700, repeat=False)
    plt.show()
