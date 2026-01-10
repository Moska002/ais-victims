#include <ais-victims/roadmap.hpp>

Vertex::Vertex(double x, double y) : coord({x, y}) {}

Vertex::Vertex(clipper::PointD coord) : coord(coord) {}

void
Vertex::add_edge(Vertex& v) {
    this->edges.push_back(&v); 
    v.edges.push_back(this);
}

bool
Vertex::is_connected_with(const Vertex& q) const {
    // Iterate through all edges (pointers) to see if any point to q
    for (const auto* neighbor_ptr : edges) {
        // Compare the memory addresses of the neighbor and q
        if (neighbor_ptr == &q) {
            return true;
        }
    }
    return false;
}   

Vertex&
Roadmap::get_nearests(const Vertex& v) {
    return *( get_k_nearests(v, 1)[0] );
}

//Find k nearest vertices to v
std::deque<Vertex*>
Roadmap::get_k_nearests(const Vertex& v, int k) {
    // Distance list to store pairs of (distance, vertex pointer)
    std::deque<std::pair<double, Vertex*>> dist_list;

    // Iterate through all nodes and calculate distance to v
    for (Vertex& other : nodes) {
        if (other.coord.x == v.coord.x && other.coord.y == v.coord.y) continue;
        double d = distance(v.coord, other.coord);
        dist_list.emplace_back(d, &other);
    }
    // Sort the list by distance (increseasing order)
    std::sort(dist_list.begin(), dist_list.end(),
              [](auto& a, auto& b){ return a.first < b.first; });
    // Take the first k elements
    std::deque<Vertex*> res;
    for (int i = 0; i < std::min(k, (int)dist_list.size()); i++) {
        res.push_back(dist_list[i].second);
    }

    return res;
}

std::tuple<clipper::PathD, double>
Roadmap::dijkstra(const clipper::PointD& start, const clipper::PointD& goal) const {
    // Dijkstra's algorithm implementation
    std::unordered_map<const Vertex*, double> dist;
    std::unordered_map<const Vertex*, const Vertex*> prev;
    auto cmp = [&dist](const Vertex* left, const Vertex* right) { return dist[left] > dist[right]; };
    std::priority_queue<const Vertex*, std::vector<const Vertex*>, decltype(cmp)> pq(cmp);

    const Vertex* start_vertex = nullptr;
    const Vertex* goal_vertex = nullptr;

    for (const auto& v : nodes) {
        if (v.coord.x == start.x && v.coord.y == start.y) {
            start_vertex = &v;
        }
        if (v.coord.x == goal.x && v.coord.y == goal.y) {
            goal_vertex = &v;
        }
        dist[&v] = std::numeric_limits<double>::infinity();
        prev[&v] = nullptr;
    }

    if (!start_vertex || !goal_vertex) {
        throw std::runtime_error("Start or goal vertex not found in the graph.");
    }

    dist[start_vertex] = 0.0;
    pq.push(start_vertex);

    while (!pq.empty()) {
        const Vertex* u = pq.top();
        pq.pop();

        if (u == goal_vertex) break;

        for (const Vertex* neighbor : u->get_neighbors()) {
            double alt = dist[u] + distance(u->coord, neighbor->coord);
            if (alt < dist[neighbor]) {
                dist[neighbor] = alt;
                prev[neighbor] = u;
                pq.push(neighbor);
            }
        }
    }

    // Reconstruct path
    clipper::PathD path;
    double total_cost = 0.0;
    for (const Vertex* at = goal_vertex; at != nullptr; at = prev[at]) {
        path.push_back(at->coord);
    }
    std::reverse(path.begin(), path.end());
    total_cost = dist[goal_vertex];

    return {path, total_cost};
}