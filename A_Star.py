import heapq          
import math          
import time           
import pandas as pd
import numpy as np
from functions import load_graph
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from dataclasses import dataclass, field
from typing import Optional


VEHICLE = {
    "name": "Hyundai Ioniq 5 (AWD)",
    "battery_capacity_kwh": 77.4,          
    "max_range_km": 480,           
    "consumption_wh_per_km": {             
        "highway": 185,                   
        "national": 160,                   
        "urban": 140,                  
    },
    "min_battery_pct": 1,           
    "target_charge_pct": 80,           
    "max_charging_power_kw": 220,          
}

# how many kWh equals 1 % of battery
KWH_PER_PCT = VEHICLE["battery_capacity_kwh"] / 100  


def battery_consumed_pct(distance_km: float, road_type: str) -> float:
    
    wh_per_km = VEHICLE["consumption_wh_per_km"].get(road_type, 160)
    energy_kwh = (distance_km * wh_per_km) / 1000
    return (energy_kwh / VEHICLE["battery_capacity_kwh"]) * 100


def charging_time_hours(current_pct: float,
                        charger_power_kw: float,
                        target_pct: float = None) -> float:
   
    if target_pct is None:
        target_pct = VEHICLE["target_charge_pct"]   # default: charge to 80 %

    energy_needed_kwh = (target_pct - current_pct) * KWH_PER_PCT
    if energy_needed_kwh <= 0:
        return 0.0

    actual_power_kw = min(charger_power_kw, VEHICLE["max_charging_power_kw"])
    return energy_needed_kwh / actual_power_kw


def can_reach(battery_pct: float, distance_km: float, road_type: str) -> bool:
   
    consumed = battery_consumed_pct(distance_km, road_type)
    remaining = battery_pct - consumed
    return remaining >= VEHICLE["min_battery_pct"]



def euclidean_dist_km(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    
    KM_PER_DEGREE = 111.32
    dlat = lat2 - lat1
    dlon = (lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    return math.sqrt(dlat**2 + dlon**2) * KM_PER_DEGREE


def heuristic(node_id: int, goal_id: int, nodes: dict) -> float:
   
    n = nodes[node_id]
    g = nodes[goal_id]
    dist = euclidean_dist_km(n["lat"], n["lon"], g["lat"], g["lon"])
    avg_speed = 100  # km/h — average across highway/national/urban
    return dist / avg_speed


@dataclass  # std
class SearchNode:
    
    node_id: int
    battery_pct: float
    g_cost: float               # hours spent so far
    path: list = field(default_factory=list)
    events: list = field(default_factory=list)

    def __lt__(self, other):
        return self.g_cost < other.g_cost

    def __eq__(self, other):
        return (self.node_id == other.node_id and
                round(self.battery_pct, 1) == round(other.battery_pct, 1))

    def __hash__(self):
        return hash((self.node_id, round(self.battery_pct, 1)))



def edge_cost(distance_km: float, speed_kmh: float) -> float:
   
    return distance_km / speed_kmh


def charging_cost(current_pct: float, charger_power_kw: float,
                  charger_type: str) -> tuple[float, float]:
   
    target = VEHICLE["target_charge_pct"]
    t = charging_time_hours(current_pct, charger_power_kw, target)

    # Soft-constraint penalty multipliers
    penalty = {"fast": 1.0, "medium": 1.2, "slow": 1.8}.get(charger_type, 1.5)
    cost = t * penalty

    return cost, target   # cost in hours, new battery %


def astar(start_id: int, goal_id: int,
          nodes: dict, adj: dict,
          start_battery_pct: float = 50.0) -> Optional[dict]:
   

    MIN_BAT = VEHICLE["min_battery_pct"]
    CHARGE_THRESHOLD = 30   # charge if battery drops below this % at a charger

    start_node = SearchNode(
        node_id=start_id,
        battery_pct=start_battery_pct,
        g_cost=0.0,
        path=[start_id],
        events=[{
            "node_id": start_id,
            "event": "start",
            "battery": start_battery_pct,
            "cum_km": 0.0,
        }],
    )

    h0 = heuristic(start_id, goal_id, nodes)
    f0 = start_node.g_cost + h0

    heap = [(f0, start_node)]

    # visited[(node_id, bat_rounded)] = best g_cost seen
    visited = {}

    nodes_expanded = 0
    cumulative_km = {id(start_node): 0.0}   # track km per SearchNode instance

    while heap:
        f_current, current = heapq.heappop(heap)

    # Always pops the node with the lowest f_cost  the most promising state to explore next this is what makes A* optimal

        state_key = (current.node_id, round(current.battery_pct, 1))

        # Skip if we already processed this state with a cheaper g
        if state_key in visited and visited[state_key] <= current.g_cost:
            continue

        visited[state_key] = current.g_cost
        nodes_expanded += 1

        cur_km = cumulative_km.get(id(current), 0.0)
        
        #  Goal test
        if current.node_id == goal_id:
            return build_result(
                algorithm="A*",
                current=current,
                nodes=nodes,
                nodes_expanded=nodes_expanded,
                total_km=cur_km,
            )

        # Expand neighbours 
        for edge in adj.get(current.node_id, []):
            nb_id = edge["to"]
            dist = edge["distance_km"]
            road = edge["road_type"]
            speed = edge["speed_kmh"]

            #  HARD CONSTRAINT: battery check 
            if not can_reach(current.battery_pct, dist, road):
                continue    

            #  Drive to neighbor 
            bat_consumed = battery_consumed_pct(dist, road)
            bat_after_drive = current.battery_pct - bat_consumed
            drive_time = edge_cost(dist, speed)
            new_g = current.g_cost + drive_time
            new_km = cur_km + dist

            new_events = current.events + [{
                "node_id": nb_id,
                "event": "waypoint",
                "battery": bat_after_drive,
                "cum_km": new_km,
            }]

            #  Charging 
            nb_info = nodes.get(nb_id, {})
            bat_after_charge = bat_after_drive
            charge_event_added = False

            """
              Assume no charging by default
               battery stays the same
               no extra time added  
               
               """

            if (nb_info.get("node_type") == "charger"
                    and nb_info.get("power_kw", 0) > 0
                    and bat_after_drive < CHARGE_THRESHOLD
                    and nb_id != goal_id):

                charger_pw = nb_info["power_kw"]
                charger_tp = nb_info.get("charger_type", "slow")

                new_events[-1]["event"] = "arrive_charger"

                c_cost, bat_after_charge = charging_cost(
                    bat_after_drive, charger_pw, charger_tp)
                new_g += c_cost

                # depart 
                new_events.append({
                    "node_id": nb_id,
                    "event": "depart_charger",
                    "battery": bat_after_charge,
                    "cum_km": new_km,
                })
                charge_event_added = True

            #  Build next SearchNode 
            next_state = SearchNode(
                node_id=nb_id,
                battery_pct=bat_after_charge,
                g_cost=new_g,
                path=current.path + [nb_id],
                events=new_events,
            )

            state_key_next = (nb_id, round(bat_after_charge, 1))
            if (state_key_next not in visited or
                    visited[state_key_next] > new_g):

                f_next = new_g + heuristic(nb_id, goal_id, nodes)
                heapq.heappush(heap, (f_next, next_state))
                cumulative_km[id(next_state)] = new_km

    return None   # if no path found



def build_result(algorithm: str, current: SearchNode, nodes: dict,
                 nodes_expanded: int, total_km: float) -> dict:

    total_hours = current.g_cost
    charge_stops = sum(
        1 for e in current.events if e["event"] == "arrive_charger")

    return {
        "algorithm": algorithm,
        "status": "SUCCESS",
        "path": current.path,
        "total_km": round(total_km, 1),
        "total_hours": total_hours,
        "charge_stops": charge_stops,
        "nodes_expanded": nodes_expanded,
        "events": current.events,
        "nodes": nodes,
    }


def print_result(result: dict, computation_ms: float):

    if result is None:
        print("  STATUS : FAILURE ! no valid path found\n")
        return

    alg = result["algorithm"]
    km = result["total_km"]
    th = result["total_hours"]
    h_int = int(th)
    m_int = int((th - h_int) * 60)
    stops = result["charge_stops"]
    nexp = result["nodes_expanded"]
    nd = result["nodes"]

    print("-" * 60)
    print(f"            Running: {alg}")
    print("-" * 60)
    print(f"\n  STATUS         : {result['status']}")
    print(
        f"  PATH           : {' → '.join(nd.get(n, {}).get('name', str(n)) for n in result['path'])}")
    print(f"  Total distance : {km} km")
    print(f"  Total time     : {h_int}h {m_int}min")
    print(f"  Charge stops   : {stops}")
    print(f"  Nodes expanded : {nexp}")
    print(f"  Computation    : {computation_ms:.2f} ms")
    print()
    print(f"  {'NODE':<40}{'EVENT':<22}{'BATTERY%':<10}{'KM'}")
    print("  " + "-" * 75)
    for e in result["events"]:
        nid = e["node_id"]
        name = nd.get(nid, {}).get("name", str(nid))
        label = f"{nid} ({name[:30]}){" "*3}" if len(name) > 3 else str(nid)
        print(f"  {label:<40}{e['event']:<22}"
              f"{e['battery']:>5.1f}%    {e['cum_km']:.0f}")
    print()





#   BATTERY PROFILE VISUALISATION

def plot_battery_profile(result: dict, title: str = "Battery Profile"):
    """
    Draws the Battery Profile graph required by the project spec.

    X-axis : cumulative distance (km)
    Y-axis : battery percentage (%)

    Green  shaded region : safe zone (above MIN_BATTERY_PCT)
    Red    dashed line   : hard minimum (10 %)
    Orange dashed line   : target charge level (80 %)
    Blue   circles       : charging events (arrive + depart)
    """
    if result is None:
        print("No result to plot.")
        return

    events = result["events"]
    xs = [e["cum_km"] for e in events]
    ys = [e["battery"] for e in events]
    labels = [e["event"] for e in events]

    fig, ax = plt.subplots(figsize=(12, 5))
    fig.patch.set_facecolor("#0f1117")
    ax.set_facecolor("#1a1d27")

    ax.axhspan(0,  10,  alpha=0.15, color="red",
               label="Danger zone (< 10 %)")
    ax.axhspan(10, 80,  alpha=0.08, color="green",  label="Safe zone")
    ax.axhspan(80, 100, alpha=0.08, color="orange", label="Full zone (> 80 %)")

    ax.axhline(y=VEHICLE["min_battery_pct"],    color="#ff4444",
               linestyle="--", lw=1.5, label="Min battery (10 %)")
    ax.axhline(y=VEHICLE["target_charge_pct"],  color="#ffaa33",
               linestyle="--", lw=1.5, label="Charge target (80 %)")

    ax.plot(xs, ys, color="#4fc3f7", lw=2.5, zorder=3)
    ax.fill_between(xs, ys, alpha=0.15, color="#4fc3f7")

    for x, y, lbl in zip(xs, ys, labels):
        if "charger" in lbl:
            color = "#00e676" if "depart" in lbl else "#ff5252"
            marker = "^" if "depart" in lbl else "v"
            ax.scatter(x, y, color=color, s=100, zorder=5, marker=marker)
            ax.annotate(f" {'⚡ +charge' if 'depart' in lbl else '⚡ stop'}",
                        (x, y), color=color, fontsize=7, va="bottom")
        elif lbl == "start":
            ax.scatter(x, y, color="#ffffff", s=120, zorder=5, marker="o")
        elif lbl == "destination":
            ax.scatter(x, y, color="#ffd700", s=150, zorder=5, marker="★")

    ax.set_xlim(0, max(xs) * 1.05)
    ax.set_ylim(0, 105)
    ax.set_xlabel("Distance (km)", color="white", fontsize=12)
    ax.set_ylabel("Battery (%)",   color="white", fontsize=12)
    ax.set_title(title,            color="white", fontsize=14, pad=14)
    ax.tick_params(colors="white")
    for spine in ax.spines.values():
        spine.set_edgecolor("#444")
    ax.legend(loc="upper right", fontsize=8,
              facecolor="#1a1d27", labelcolor="white", framealpha=0.7)
    ax.grid(alpha=0.15, color="white")

    plt.tight_layout()
    plt.savefig("battery_profile.png", dpi=150, bbox_inches="tight",
                facecolor=fig.get_facecolor())
    plt.show()
    print("  → Saved: battery_profile.png")

#  MAIN

def main():
    print("\n" + "="*60)
    print("  EV ROAD TRIP PLANNER ")
    print(f"  Vehicle: {VEHICLE['name']}")
    print("="*60 + "\n")

    nodes, adj = load_graph(
        nodes_path="Data/nodes.csv",
        edges_path="Data/edges.csv",
    )

    START_NODE = 52
    GOAL_NODE = 44
    START_BATTERY = 40.0

    print(
        f"  Trip : {nodes[START_NODE]['name']}  →  {nodes[GOAL_NODE]['name']}")
    print(f"  Start battery : {START_BATTERY} %\n")

    t0 = time.perf_counter()
    result_astar = astar(START_NODE, GOAL_NODE, nodes, adj, START_BATTERY)
    astar_ms = (time.perf_counter() - t0) * 1000

    print_result(result_astar, astar_ms)

    if result_astar:
        plot_battery_profile(
            result_astar,
            title=f"Battery Profile — A*  |  "
            f"{nodes[START_NODE]['name']} → {nodes[GOAL_NODE]['name']}"
        )


if __name__ == "__main__":
    main()
