import time
import math 

class Problem:
    def __init__(self, nodes_df, edges_df, vehicle, start_name, goal_name, initial_battery_kwh=None):
        self.vehicle = vehicle
        self.capacity = vehicle['battery_capacity_kwh']
        self.consumption = vehicle['consumption_kwh_per_km']
        self.max_charge  = vehicle['max_charge_percent'] * self.capacity
        self.min_charge  = vehicle['min_charge_percent'] * self.capacity

        self.nodes = {row['node_id']: row for _, row in nodes_df.iterrows()}
        self.name_to_id = {row['name']: row['node_id'] for _, row in nodes_df.iterrows()}
        self.id_to_name = {row['node_id']: row['name'] for _, row in nodes_df.iterrows()}

        self.adj = {nid: [] for nid in self.nodes}
        for _, row in edges_df.iterrows():
            self.adj[row['from_node']].append({
                'to': row['to_node'],
                'dist': row['distance_km'],
                'speed': row['speed_kmh'],
                'time': row['distance_km'] / row['speed_kmh']
            })

        self.start_id = self.name_to_id[start_name]
        self.goal_id  = self.name_to_id[goal_name]
        self.initial_battery = initial_battery_kwh if initial_battery_kwh else self.capacity

    def is_goal(self, node_id):
        return node_id == self.goal_id

    def can_traverse(self, battery_kwh, distance_km):
        energy_needed = distance_km * self.consumption
        return battery_kwh - energy_needed >= self.min_charge

    def battery_after_drive(self, battery_kwh, distance_km):
        return battery_kwh - distance_km * self.consumption

    def charging_time(self, node_id, battery_kwh):
        node = self.nodes[node_id]
        if not node['has_charger']:
            return 0, battery_kwh
        charge_needed = self.max_charge - battery_kwh
        if charge_needed <= 0:
            return 0, battery_kwh
        power = node['charge_power_kw']
        if power <= 0:
            return 0, battery_kwh
        hours = charge_needed / power
        return hours, self.max_charge

    def straight_line_distance(self, node_id):
        n = self.nodes[node_id]
        g = self.nodes[self.goal_id]
        lat_diff = (n['lat'] - g['lat']) * 111.0
        lon_diff = (n['lon'] - g['lon']) * 111.0 * math.cos(math.radians(n['lat']))
        return math.sqrt(lat_diff**2 + lon_diff**2)


class SearchNode:
    def __init__(self, city_id, battery_kwh, g=0, h=0, parent=None,
                 charged_here=False, distance_so_far=0):
        self.city_id = city_id
        self.battery_kwh = battery_kwh
        self.g = g
        self.h = h
        self.f = g + h
        self.parent = parent
        self.charged_here = charged_here
        self.distance_so_far = distance_so_far

    def __lt__(self, other):
        return self.f < other.f

    def path(self):
        nodes, n = [], self
        while n:
            nodes.append((n.city_id, round(n.battery_kwh, 3), n.charged_here))
            n = n.parent
        return list(reversed(nodes))

print('✅ Problem and SearchNode classes defined')



def expand_node(problem, current, heuristic_fn, charge_on_arrival=True):
    successors = []
    battery = current.battery_kwh
    charged = False

    if charge_on_arrival and problem.nodes[current.city_id]['has_charger'] and current.parent is not None:
        ch_time, new_bat = problem.charging_time(current.city_id, battery)
        if ch_time > 0:
            battery = new_bat
            charged = True
        current.battery_kwh = battery
        current.charged_here = charged
        current.g += ch_time if charged else 0
        current.f = current.g + current.h

    for edge in problem.adj[current.city_id]:
        to_id = edge['to']
        dist = edge['dist']
        drive_t = edge['time']

        if not problem.can_traverse(battery, dist):
            continue

        new_battery = problem.battery_after_drive(battery, dist)
        new_g = current.g + drive_t
        new_h = heuristic_fn(problem, to_id, new_battery)
        new_dist = current.distance_so_far + dist

        child = SearchNode(to_id, new_battery, new_g, new_h, current, False, new_dist)
        successors.append(child)
    return successors


def greedy(problem, heuristic_fn):
    start = SearchNode(problem.start_id, problem.initial_battery, 0,
                      heuristic_fn(problem, problem.start_id, problem.initial_battery))
    open_set = [start]
    visited = set()
    nodes_expanded = 0
    t0 = time.time()

    while open_set:
        current = min(open_set, key=lambda n: n.h)
        open_set.remove(current)
        state_key = (current.city_id, round(current.battery_kwh, 1))

        if state_key in visited:
            continue
        visited.add(state_key)
        nodes_expanded += 1

        if problem.is_goal(current.city_id):
            return {
                'status': 'success',
                'path': current.path(),
                'total_time_h': current.g,
                'total_dist_km': current.distance_so_far,
                'nodes_expanded': nodes_expanded,
                'exec_time_s': time.time() - t0,
                'failure_reason': None
            }

        children = expand_node(problem, current, heuristic_fn, charge_on_arrival=False)
        if not children:
            return {
                'status': 'failure',
                'path': current.path(),
                'total_time_h': current.g,
                'total_dist_km': current.distance_so_far,
                'nodes_expanded': nodes_expanded,
                'exec_time_s': time.time() - t0,
                'failure_reason': f'Battery depleted at {problem.id_to_name[current.city_id]}'
            }
        open_set.extend(children)

    return {
        'status': 'failure',
        'path': [],
        'total_time_h': None,
        'total_dist_km': None,
        'nodes_expanded': nodes_expanded,
        'exec_time_s': time.time() - t0,
        'failure_reason': 'Dead end'
    }
    
