import json
import pandas as pd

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





def load_graph(nodes_path: str, edges_path: str) -> tuple[dict, dict]:

    nodes_df = pd.read_csv(nodes_path, skipinitialspace=True)
    nodes_df.columns = nodes_df.columns.str.strip()           # remove spaces
    nodes_df["node_id"] = pd.to_numeric(nodes_df["node_id"], errors="coerce")
    nodes_df = nodes_df.dropna(subset=["node_id"])
    nodes_df["node_id"] = nodes_df["node_id"].astype(int)

    nodes = {}
    for _, row in nodes_df.iterrows():
        nid = int(row["node_id"])
        nodes[nid] = {
            "name"        : str(row["name"]).strip(),#remove white space
            "lat"         : float(row["lat"]),
            "lon"         : float(row["lon"]),
            "node_type"   : str(row.get("node_type", "city")).strip(),
            # charger_type / power_kw are NaN for city nodes
            "charger_type": str(row.get("charger_type", "")).strip()
                            if pd.notna(row.get("charger_type")) else None,
            "power_kw"    : float(row["power_kw"])
                            if pd.notna(row.get("power_kw")) else 0.0,
        }

    # ── 2b. Edges ─────────────────────────────────────────────────────────────
    edges_df = pd.read_csv(edges_path, skipinitialspace=True, comment="#")
    edges_df.columns = edges_df.columns.str.strip()
    # drop the example/header row that snuck in as data
    edges_df = edges_df[edges_df["edge_id"].astype(str).str.strip() != "edge_id"]
    edges_df["edge_id"]     = pd.to_numeric(edges_df["edge_id"],     errors="coerce")
    edges_df["from_node"]   = pd.to_numeric(edges_df["from_node"],   errors="coerce")
    edges_df["to_node"]     = pd.to_numeric(edges_df["to_node"],     errors="coerce")
    edges_df["distance_km"] = pd.to_numeric(edges_df["distance_km"], errors="coerce")
    edges_df["speed_kmh"]   = pd.to_numeric(edges_df["speed_kmh"],   errors="coerce")
    edges_df = edges_df.dropna(subset=["from_node", "to_node", "distance_km"])
    edges_df = edges_df.drop_duplicates(subset=["from_node", "to_node"])

    adj = {nid: [] for nid in nodes}
    for _, row in edges_df.iterrows():
        f   = int(row["from_node"])
        t   = int(row["to_node"])
        d   = float(row["distance_km"])
        rt  = str(row.get("road_type", "national")).strip()
        spd = float(row.get("speed_kmh", 90))
        if f in adj:
            adj[f].append({"to": t, "distance_km": d,
                           "road_type": rt, "speed_kmh": spd})

    return nodes, adj
