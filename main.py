from collections import deque
import heapq


class FlightGraph:
    def __init__(self):
        self.adj = {}

    def add_route(self, src: str, dst: str, cost: float, bidirectional: bool = False):
        self.adj.setdefault(src, []).append((dst, cost))
        self.adj.setdefault(dst, [])
        if bidirectional:
            self.adj[dst].append((src, cost))

    def fewest_stops_bfs(self, start: str, goal: str):
        if start not in self.adj or goal not in self.adj:
            return None, None
        if start == goal:
            return [start], 0

        queue = deque([(start, [start], 0.0)])
        visited = {start}

        while queue:
            current, path, total_cost = queue.popleft()

            for neighbor, cost in self.adj.get(current, []):
                if neighbor not in visited:
                    visited.add(neighbor)
                    new_path = path + [neighbor]
                    new_cost = total_cost + cost
                    if neighbor == goal:
                        stops = len(new_path) - 2
                        return new_path, stops, new_cost
                    queue.append((neighbor, new_path, new_cost))

        return None, None, None

    def cheapest_route_dijkstra(self, start: str, goal: str):
        if start not in self.adj or goal not in self.adj:
            return None, None, None

        min_heap = [(0.0, start, [start])]
        best_cost = {start: 0.0}

        while min_heap:
            current_cost, current, path = heapq.heappop(min_heap)

            if current == goal:
                stops = len(path) - 2
                return path, stops, current_cost

            if current_cost > best_cost.get(current, float("inf")):
                continue

            for neighbor, weight in self.adj.get(current, []):
                new_cost = current_cost + weight
                if new_cost < best_cost.get(neighbor, float("inf")):
                    best_cost[neighbor] = new_cost
                    heapq.heappush(min_heap, (new_cost, neighbor, path + [neighbor]))

        return None, None, None


def build_sample_network() -> FlightGraph:
    graph = FlightGraph()
    routes = [
        ("CAI", "DXB", 320.0),
        ("CAI", "IST", 190.0),
        ("IST", "DOH", 210.0),
        ("DOH", "DXB", 110.0),
        ("IST", "LHR", 260.0),
        ("DXB", "SIN", 450.0),
        ("CAI", "RUH", 160.0),
        ("RUH", "DXB", 140.0),
        ("LHR", "JFK", 520.0),
        ("DXB", "JFK", 890.0),
    ]
    for src, dst, cost in routes:
        graph.add_route(src, dst, cost)
    return graph


if __name__ == "__main__":
    flight_net = build_sample_network()

    print("Available airports:", ", ".join(sorted(flight_net.adj.keys())))
    origin = input("Enter origin airport code (e.g., CAI): ").strip().upper()
    destination = input("Enter destination airport code (e.g., DXB): ").strip().upper()

    bfs_path, bfs_stops, bfs_cost = flight_net.fewest_stops_bfs(origin, destination)
    print("\n--- Fewest Stops (BFS) ---")
    if bfs_path:
        print("Route :", " -> ".join(bfs_path))
        print("Stops :", bfs_stops)
        print(f"Cost  : ${bfs_cost:.2f}")
    else:
        print("No route found.")

    dij_path, dij_stops, dij_cost = flight_net.cheapest_route_dijkstra(origin, destination)
    print("\n--- Cheapest Route (Dijkstra) ---")
    if dij_path:
        print("Route :", " -> ".join(dij_path))
        print("Stops :", dij_stops)
        print(f"Cost  : ${dij_cost:.2f}")
    else:
        print("No route found.")