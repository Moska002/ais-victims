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