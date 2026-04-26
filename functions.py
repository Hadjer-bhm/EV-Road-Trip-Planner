import json
#The path here means the location of the file in our case i mean nodes.csv or location.csv 
def load_nodes(path):
    nodes = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = [p.strip() for p in line.split(",")]
            if parts[0] == "node_id":
                continue
            nid   = int(parts[0])
            power = None if parts[6] in ("null","") else float(parts[6])
            nodes[nid] = {
                "node_id":      nid,
                "name":         parts[1],
                "lat":          float(parts[2]),
                "lon":          float(parts[3]),
                "node_type":    parts[4],
                "charger_type": None if parts[5] in ("null","") else parts[5],
                "power_kw":     power,
            }
    return nodes



# The same thing for eadges.csv 

def load_edges(path):
    adj = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = [p.strip() for p in line.split(",")]
            if parts[0] == "edge_id":
                continue
            fn = int(parts[1]); tn = int(parts[2])
            adj.setdefault(fn, []).append({
                "to":          tn,
                "distance_km": float(parts[3]),
                "road_type":   parts[4],
                "speed_kmh":   float(parts[5]),
            })
    return adj


# car details too 

def load_vehicle(path):
    with open(path) as f:
        return json.load(f)

# Now you have every thing loaded as a dict so u can access what you want easly just key - value logic 
# Those functions btw will be cells in the note book cuz we will all use them 

# Add this at the bottom of functions.py
if __name__ == "__main__":
    nodes = load_nodes(r"C:\Users\CompuTime\Desktop\ev-route-planner\Data\tunisia_charging_stations.csv")
    edges = load_edges(r"C:\Users\CompuTime\Desktop\ev-route-planner\Data\edges.csv")
    
    print("Nodes:")
    for nid, node in nodes.items():
        print(f"  {nid}: {node}")
    
    print("\nEdges:")
    for from_node, connections in edges.items():
        print(f"  {from_node}: {connections}")
