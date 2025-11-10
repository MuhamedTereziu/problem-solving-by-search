# EV Pathfinder
# Travel = 1 km/min, Charge = 2 km/min
# BFS = fewest hops 
# A* minimum total minutes
# Rule: keep a flat 10 km reserve; charge only enough to start each leg with (distance + 10)

import heapq
from collections import deque
import animate_ev  # v2.0 including animation module
def build_graph():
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

def bfs(graph, start, goal):
    q = deque([start])
    parent = {start: None}
    while q:
        u = q.popleft()
        if u == goal: break
        for v in graph.get(u, {}):
            if v not in parent:
                parent[v] = u
                q.append(v)
    if goal not in parent: return None
    path, cur = [], goal
    while cur is not None:
        path.append(cur); cur = parent[cur]
    path.reverse()
    return path

def simulate(graph, path, max_range, start_km, travel_km_min=1.0, charge_km_min=2.0):
    if not path or len(path) < 2:
        return float("inf"), [], []

    reserve = 10.0                  # always keep 10 km
    usable  = max_range - reserve   # longest allowed hop

    total_min = 0.0
    bat = float(start_km)
    drive_msgs, charge_msgs = [], []

    for i in range(len(path)-1):
        u, v = path[i], path[i+1]
        d = graph[u][v]

        if d > usable:
            drive_msgs.append((u, v, f"{u}-{v} {d:.1f} km is longer than usable {usable:.1f} km -> impossible"))
            return float('inf'), drive_msgs, charge_msgs

        target = d + reserve        # start this leg with exactly this much
        if bat < target:
            need = target - bat
            t_charge = need / charge_km_min
            bat = target
            total_min += t_charge
            charge_msgs.append((u, f"charged for {t_charge:.1f}min , {bat:.1f} km available"))

        t_drive = d / travel_km_min
        bat -= d
        total_min += t_drive
        drive_msgs.append((u, v, f"{u}-{v} {d:.1f} km , {bat:.1f} km left"))

        if bat < reserve - 1e-9:
            drive_msgs.append((u, v, f"arrived below reserve! {bat:.1f} km"))
            return float("inf"), drive_msgs, charge_msgs

    return total_min, drive_msgs, charge_msgs

def astar_minutes(graph, start, goal, max_range, start_km,
                  travel_km_min=1.0, charge_km_min=2.0):
    reserve = 10.0
    usable  = max_range - reserve

    def h(_): return 0.0  

    start_state = (start, int(round(start_km)))
    pq = [(h(start), 0.0, start_state)] 
    came = {start_state: None}
    gval = {start_state: 0.0}

    while pq:
        _, g_so_far, (u, b_int) = heapq.heappop(pq)
        if u == goal:
            path, cur = [u], (u, b_int)
            while came[cur] is not None:
                cur = came[cur]; path.append(cur[0])
            path.reverse()
            return g_so_far, path

        b = float(b_int)
        for v, d in graph.get(u, {}).items():
            if d > usable:
                continue
            target = d + reserve
            need = max(0.0, target - b)
            t_charge = need / charge_km_min
            t_drive  = d / travel_km_min
            step = t_charge + t_drive

            new_b = reserve if need > 0 else (b - d)
            if new_b < reserve:
                continue

            nxt = (v, int(round(new_b)))
            new_g = g_so_far + step
            if nxt not in gval or new_g < gval[nxt]:
                gval[nxt] = new_g
                came[nxt] = (u, b_int)
                heapq.heappush(pq, (new_g + h(v), new_g, nxt))

    return float("inf"), None

def print_compact(title, path, drive_msgs, charge_msgs, total_min):
    mode = title.lower()
    if not path:
        print(f"{mode} : no path"); return
    charges_at = {}
    for u, msg in charge_msgs:
        charges_at.setdefault(u, []).append(msg)
    for (u, v, msg) in drive_msgs:
        for cmsg in charges_at.get(u, []):
            print(f"{mode} : {cmsg}")
        print(f"{mode} : {msg}")
    print(f"{mode} : total {total_min:.1f} min")

def main():
    print("EV Pathfinder")
    g = build_graph()

    TRAVEL = 1.0   # km/min
    CHARGE = 2.0   # km/min

    s1 = input("\nBattery max range (km) [300]: ").strip()
    s2 = input("Starting battery (km) [220]: ").strip()
    try: max_range = float(s1) if s1 else 300.0
    except: max_range = 300.0
    try: start_km = float(s2) if s2 else 220.0
    except: start_km = 220.0
    if start_km > max_range: start_km = max_range

    bfs_path_ = bfs(g, "A", "F")
    bfs_total, bfs_drive, bfs_charge = simulate(g, bfs_path_, max_range, start_km, TRAVEL, CHARGE)

    a_total, a_path = astar_minutes(g, "A", "F", max_range, start_km, TRAVEL, CHARGE)
    a_drive, a_charge = [], []
    if a_path:
        a_total, a_drive, a_charge = simulate(g, a_path, max_range, start_km, TRAVEL, CHARGE)

    print()
    print_compact("bfs", bfs_path_, bfs_drive, bfs_charge, bfs_total)
    print_compact("a*",  a_path,     a_drive,  a_charge,  a_total)
    return {
        "graph": g,
        "max_range": max_range,
        "start_km": start_km,
        "TRAVEL": TRAVEL,
        "CHARGE": CHARGE,
    }

if __name__ == "__main__":
    state = main()
    choice = input("\nDo you want to visualize the algorithm? (y/n): ").strip().lower()
    if choice == "y":
        animate_ev.main(
            graph=state["graph"],
            max_range=state["max_range"],
            start_km=state["start_km"],
            travel_km_min=state["TRAVEL"],
            charge_km_min=state["CHARGE"],
        )