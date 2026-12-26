#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include "../core/DynamicArray.hpp"
#include "../core/Exceptions.hpp"
#include "../graph/DirectedGraph.hpp"
#include "../graph/GraphAlgorithms.hpp"
#include "../graph/GraphGenerator.hpp"
#include "../graph/GraphTypes.hpp"

enum class RouteAlgorithm {
    Dijkstra,
    BellmanFord,
    AStar,
    WidestPath
};

inline const char* algorithmToName(RouteAlgorithm algo) {
    switch (algo) {
        case RouteAlgorithm::Dijkstra:    return "Dijkstra";
        case RouteAlgorithm::BellmanFord: return "Bellman-Ford";
        case RouteAlgorithm::AStar:       return "A*";
        case RouteAlgorithm::WidestPath:  return "Widest Path";
    }
    return "Unknown";
}

inline const char* topologyToName(GraphTopology topo) {
    switch (topo) {
        case GraphTopology::Grid:            return "Grid";
        case GraphTopology::RandomGeometric: return "RandomGeometric";
        case GraphTopology::Clustered:       return "Clustered";
    }
    return "Unknown";
}

namespace RoadNetwork {

template <typename V, typename W, typename Hash>
PathResult<V, W> runAlgorithm(const DirectedGraph<V, W, Hash>& graph,
                              RouteAlgorithm algo,
                              const V& start,
                              const V& goal) {
    switch (algo) {
        case RouteAlgorithm::Dijkstra:
            return GraphAlgorithms::dijkstra(graph, start, goal);
        case RouteAlgorithm::BellmanFord:
            return GraphAlgorithms::bellmanFord(graph, start, goal);
        case RouteAlgorithm::AStar:
            return GraphAlgorithms::aStar(graph, start, goal);
        case RouteAlgorithm::WidestPath:
            return GraphAlgorithms::widestPath(graph, start, goal);
    }
    throw InvalidArgumentException("Unknown route algorithm");
}

// выбор крайних точек карты (ближайшие к левому верхнему и правому нижнему углам)
template <typename W>
bool pickCornerEndpoints(const DirectedGraph<int, W>& graph, int& outStart, int& outGoal) {
    DynamicArray<int> verts = graph.getVertices();
    if (verts.empty()) {
        return false;
    }

    double minX = std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double maxY = std::numeric_limits<double>::lowest();

    for (size_t i = 0; i < verts.size(); ++i) {
        Point2D p = graph.getCoords(verts[i]);
        if (p.x < minX) minX = p.x;
        if (p.y < minY) minY = p.y;
        if (p.x > maxX) maxX = p.x;
        if (p.y > maxY) maxY = p.y;
    }

    Point2D topLeft(minX, minY);
    Point2D bottomRight(maxX, maxY);

    int bestStart = verts[0];
    int bestGoal = verts[0];
    double bestStartDist = std::numeric_limits<double>::max();
    double bestGoalDist = std::numeric_limits<double>::max();

    for (size_t i = 0; i < verts.size(); ++i) {
        Point2D p = graph.getCoords(verts[i]);
        double ds = p.distanceTo(topLeft);
        double dg = p.distanceTo(bottomRight);
        if (ds < bestStartDist) {
            bestStartDist = ds;
            bestStart = verts[i];
        }
        if (dg < bestGoalDist) {
            bestGoalDist = dg;
            bestGoal = verts[i];
        }
    }

    if (bestStart == bestGoal && verts.size() > 1) {
        bestGoal = (verts[0] == bestStart) ? verts[1] : verts[0];
    }

    outStart = bestStart;
    outGoal = bestGoal;
    return true;
}

// демо-карта для навигации (веса >= евклидова расстояния)
inline DirectedGraph<int, double> createDemoNavigationMap() {
    DirectedGraph<int, double> g;

    g.addVertex(0, Point2D(80.0, 260.0), "Center");
    g.addVertex(1, Point2D(260.0, 110.0), "North");
    g.addVertex(2, Point2D(290.0, 390.0), "South");
    g.addVertex(3, Point2D(470.0, 230.0), "Hub");
    g.addVertex(4, Point2D(660.0, 120.0), "Port");
    g.addVertex(5, Point2D(680.0, 380.0), "Depot");
    g.addVertex(6, Point2D(860.0, 250.0), "Terminal");

    auto addScaled = [&](int u, int v, double mult, bool bidirectional) {
        double w = std::round(g.getCoords(u).distanceTo(g.getCoords(v)) * mult);
        if (bidirectional) {
            g.addBidirectionalEdge(u, v, w);
        } else {
            g.addEdge(u, v, w);
        }
    };

    addScaled(0, 1, 1.10, true);
    addScaled(0, 2, 1.25, true);
    addScaled(0, 3, 1.45, false);
    addScaled(1, 3, 1.15, true);
    addScaled(1, 4, 1.30, true);
    addScaled(2, 3, 1.05, false);
    addScaled(2, 5, 1.20, true);
    addScaled(3, 4, 1.10, true);
    addScaled(3, 5, 1.15, true);
    addScaled(4, 6, 1.10, true);
    addScaled(5, 6, 1.05, true);
    addScaled(4, 5, 1.20, false);

    return g;
}

// демо-карта для грузовой логистики (веса — пропускная способность в тоннах)
inline DirectedGraph<int, double> createDemoCargoMap() {
    DirectedGraph<int, double> g;

    g.addVertex(0, Point2D(100.0, 250.0), "Factory");
    g.addVertex(1, Point2D(360.0, 250.0), "OldBridge");
    g.addVertex(2, Point2D(320.0, 100.0), "NorthRing");
    g.addVertex(3, Point2D(620.0, 110.0), "EastGate");
    g.addVertex(4, Point2D(360.0, 410.0), "SouthRoad");
    g.addVertex(5, Point2D(640.0, 400.0), "Crossroad");
    g.addVertex(6, Point2D(840.0, 250.0), "Warehouse");

    // прямой путь короткий, но через старый мост только 10 т
    g.addEdge(0, 1, 12.0);
    g.addEdge(1, 6, 10.0);

    // северный объезд выдерживает 35 т
    g.addEdge(0, 2, 40.0);
    g.addEdge(2, 3, 35.0);
    g.addEdge(3, 6, 38.0);

    // южный объезд выдерживает 20 т
    g.addEdge(0, 4, 25.0);
    g.addEdge(4, 5, 20.0);
    g.addEdge(5, 6, 30.0);
    g.addEdge(2, 1, 15.0);
    g.addEdge(1, 5, 18.0);

    return g;
}

// демо-карта со скидками/субсидиями (отрицательные веса для Беллмана-Форда)
inline DirectedGraph<int, double> createDemoSubsidyMap(bool withNegativeCycle = false) {
    DirectedGraph<int, double> g;

    g.addVertex(0, Point2D(100.0, 240.0), "Start");
    g.addVertex(1, Point2D(320.0, 120.0), "ZoneA");
    g.addVertex(2, Point2D(340.0, 360.0), "ZoneB");
    g.addVertex(3, Point2D(580.0, 240.0), "ZoneC");
    g.addVertex(4, Point2D(820.0, 240.0), "Finish");

    g.addEdge(0, 1, 10.0);
    g.addEdge(0, 2, 6.0);
    g.addEdge(1, 3, -4.0);
    g.addEdge(2, 1, 2.0);
    g.addEdge(2, 3, 7.0);
    g.addEdge(3, 4, 5.0);

    if (withNegativeCycle) {
        g.addEdge(3, 2, -5.0);
    }

    return g;
}

}
