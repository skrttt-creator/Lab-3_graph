#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <utility>
#include "../core/DynamicArray.hpp"
#include "../core/Exceptions.hpp"
#include "../structures/HashDictionary.hpp"
#include "../structures/PriorityQueue.hpp"
#include "DirectedGraph.hpp"
#include "GraphTypes.hpp"

namespace GraphAlgorithms {

template <typename V, typename Hash>
DynamicArray<V> reconstructPath(const V& start,
                                const V& goal,
                                const HashDictionary<V, V, Hash>& parent) {
    DynamicArray<V> path;
    V current = goal;
    size_t maxSteps = parent.getCount() + 1;
    size_t steps = 0;

    path.pushBack(current);
    while (!(current == start)) {
        const V* prev = parent.tryGet(current);
        if (!prev || steps >= maxSteps) {
            return DynamicArray<V>();
        }
        current = *prev;
        path.pushBack(current);
        ++steps;
    }

    size_t n = path.size();
    for (size_t i = 0; i < n / 2; ++i) {
        std::swap(path[i], path[n - 1 - i]);
    }
    return path;
}

template <typename V, typename W, typename Hash>
W euclideanHeuristic(const DirectedGraph<V, W, Hash>& graph, const V& u, const V& goal) {
    double d = graph.getCoords(u).distanceTo(graph.getCoords(goal));
    return WeightTraits<W>::fromDouble(d);
}

// алгоритм Дейкстры
template <typename V, typename W, typename Hash>
PathResult<V, W> dijkstra(const DirectedGraph<V, W, Hash>& graph,
                          const V& start,
                          const V& goal) {
    if (!graph.containsVertex(start) || !graph.containsVertex(goal)) {
        throw KeyNotFoundException("Start or goal vertex not found in graph");
    }

    auto t0 = std::chrono::steady_clock::now();
    PathResult<V, W> result;

    if (start == goal) {
        result.found = true;
        result.totalWeight = WeightTraits<W>::zero();
        result.path.pushBack(start);
        result.visitedOrder.pushBack(start);
        result.visitedCount = 1;
        auto t1 = std::chrono::steady_clock::now();
        result.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        return result;
    }

    HashDictionary<V, W, Hash> dist;
    HashDictionary<V, V, Hash> parent;
    HashDictionary<V, bool, Hash> settled;
    PriorityQueue<V, W, std::less<W>> pq;

    dist.add(start, WeightTraits<W>::zero());
    pq.Enqueue(start, WeightTraits<W>::zero());

    while (!pq.empty()) {
        V u = pq.Dequeue();
        if (settled.containsKey(u)) {
            continue;
        }
        settled.add(u, true);
        result.visitedOrder.pushBack(u);
        ++result.visitedCount;

        if (u == goal) {
            result.found = true;
            result.totalWeight = dist.get(goal);
            result.path = reconstructPath(start, goal, parent);
            break;
        }

        W curDist = dist.get(u);
        const auto& edges = graph.getOutgoingEdges(u);
        for (size_t i = 0; i < edges.size(); ++i) {
            const auto& edge = edges[i];
            if (WeightTraits<W>::isNegative(edge.weight)) {
                throw InvalidArgumentException("Dijkstra does not support negative edge weights");
            }
            if (settled.containsKey(edge.to)) {
                continue;
            }
            W candidate = curDist + edge.weight;
            W* prevDist = dist.tryGet(edge.to);
            if (!prevDist || candidate < *prevDist) {
                dist.add(edge.to, candidate);
                parent.add(edge.to, u);
                pq.Enqueue(edge.to, candidate);
                ++result.relaxedEdges;
            }
        }
    }

    auto t1 = std::chrono::steady_clock::now();
    result.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
}

// алгоритм Беллмана-Форда
template <typename V, typename W, typename Hash>
PathResult<V, W> bellmanFord(const DirectedGraph<V, W, Hash>& graph,
                             const V& start,
                             const V& goal) {
    if (!graph.containsVertex(start) || !graph.containsVertex(goal)) {
        throw KeyNotFoundException("Start or goal vertex not found in graph");
    }

    auto t0 = std::chrono::steady_clock::now();
    PathResult<V, W> result;

    size_t vCount = graph.getVertexCount();
    DynamicArray<FullEdge<V, W>> edges = graph.getAllEdges();

    HashDictionary<V, W, Hash> dist;
    HashDictionary<V, V, Hash> parent;

    dist.add(start, WeightTraits<W>::zero());
    result.visitedOrder.pushBack(start);

    for (size_t iter = 0; iter + 1 < vCount; ++iter) {
        bool updated = false;
        for (size_t i = 0; i < edges.size(); ++i) {
            const auto& e = edges[i];
            W* du = dist.tryGet(e.from);
            if (!du) {
                continue;
            }
            W candidate = *du + e.weight;
            W* dv = dist.tryGet(e.to);
            if (!dv || candidate < *dv) {
                if (!dv) {
                    result.visitedOrder.pushBack(e.to);
                }
                dist.add(e.to, candidate);
                parent.add(e.to, e.from);
                ++result.relaxedEdges;
                updated = true;
            }
        }
        if (!updated) {
            break;
        }
    }

    // проверка достижимого цикла отрицательного веса
    for (size_t i = 0; i < edges.size(); ++i) {
        const auto& e = edges[i];
        W* du = dist.tryGet(e.from);
        if (!du) {
            continue;
        }
        W* dv = dist.tryGet(e.to);
        if (dv && (*du + e.weight) < *dv) {
            result.hasNegativeCycle = true;
            result.found = false;
            result.visitedCount = result.visitedOrder.size();
            auto t1 = std::chrono::steady_clock::now();
            result.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
            return result;
        }
    }

    result.visitedCount = result.visitedOrder.size();
    W* goalDist = dist.tryGet(goal);
    if (goalDist) {
        result.found = true;
        result.totalWeight = *goalDist;
        result.path = reconstructPath(start, goal, parent);
    }

    auto t1 = std::chrono::steady_clock::now();
    result.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
}

// алгоритм A* с пользовательской эвристикой
template <typename V, typename W, typename Hash, typename Heuristic>
PathResult<V, W> aStar(const DirectedGraph<V, W, Hash>& graph,
                       const V& start,
                       const V& goal,
                       Heuristic heuristic) {
    if (!graph.containsVertex(start) || !graph.containsVertex(goal)) {
        throw KeyNotFoundException("Start or goal vertex not found in graph");
    }

    auto t0 = std::chrono::steady_clock::now();
    PathResult<V, W> result;

    if (start == goal) {
        result.found = true;
        result.totalWeight = WeightTraits<W>::zero();
        result.path.pushBack(start);
        result.visitedOrder.pushBack(start);
        result.visitedCount = 1;
        auto t1 = std::chrono::steady_clock::now();
        result.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        return result;
    }

    HashDictionary<V, W, Hash> gScore;
    HashDictionary<V, V, Hash> parent;
    HashDictionary<V, bool, Hash> closed;
    PriorityQueue<V, W, std::less<W>> openSet;

    W hStart = heuristic(graph, start, goal);
    if (WeightTraits<W>::isNegative(hStart)) {
        throw InvalidArgumentException("A* heuristic must be non-negative");
    }

    gScore.add(start, WeightTraits<W>::zero());
    openSet.Enqueue(start, hStart);

    while (!openSet.empty()) {
        V u = openSet.Dequeue();
        if (closed.containsKey(u)) {
            continue;
        }
        closed.add(u, true);
        result.visitedOrder.pushBack(u);
        ++result.visitedCount;

        if (u == goal) {
            result.found = true;
            result.totalWeight = gScore.get(goal);
            result.path = reconstructPath(start, goal, parent);
            break;
        }

        W curG = gScore.get(u);
        const auto& edges = graph.getOutgoingEdges(u);
        for (size_t i = 0; i < edges.size(); ++i) {
            const auto& edge = edges[i];
            if (WeightTraits<W>::isNegative(edge.weight)) {
                throw InvalidArgumentException("A* does not support negative edge weights");
            }
            if (closed.containsKey(edge.to)) {
                continue;
            }
            W tentativeG = curG + edge.weight;
            W* prevG = gScore.tryGet(edge.to);
            if (!prevG || tentativeG < *prevG) {
                W h = heuristic(graph, edge.to, goal);
                if (WeightTraits<W>::isNegative(h)) {
                    throw InvalidArgumentException("A* heuristic must be non-negative");
                }
                gScore.add(edge.to, tentativeG);
                parent.add(edge.to, u);
                openSet.Enqueue(edge.to, tentativeG + h);
                ++result.relaxedEdges;
            }
        }
    }

    auto t1 = std::chrono::steady_clock::now();
    result.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
}

template <typename V, typename W, typename Hash>
PathResult<V, W> aStar(const DirectedGraph<V, W, Hash>& graph,
                       const V& start,
                       const V& goal) {
    return aStar(graph, start, goal, euclideanHeuristic<V, W, Hash>);
}

// поиск пути с наибольшей пропускной способностью (widest path)
template <typename V, typename W, typename Hash>
PathResult<V, W> widestPath(const DirectedGraph<V, W, Hash>& graph,
                            const V& start,
                            const V& goal) {
    if (!graph.containsVertex(start) || !graph.containsVertex(goal)) {
        throw KeyNotFoundException("Start or goal vertex not found in graph");
    }

    auto t0 = std::chrono::steady_clock::now();
    PathResult<V, W> result;

    if (start == goal) {
        result.found = true;
        result.totalWeight = WeightTraits<W>::zero();
        result.path.pushBack(start);
        result.visitedOrder.pushBack(start);
        result.visitedCount = 1;
        auto t1 = std::chrono::steady_clock::now();
        result.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        return result;
    }

    HashDictionary<V, W, Hash> bestCap;
    HashDictionary<V, V, Hash> parent;
    HashDictionary<V, bool, Hash> settled;
    PriorityQueue<V, W, std::greater<W>> pq;

    settled.add(start, true);
    result.visitedOrder.pushBack(start);
    result.visitedCount = 1;

    const auto& startEdges = graph.getOutgoingEdges(start);
    for (size_t i = 0; i < startEdges.size(); ++i) {
        const auto& edge = startEdges[i];
        if (WeightTraits<W>::isNegative(edge.weight)) {
            throw InvalidArgumentException("Widest path requires non-negative edge capacities");
        }
        if (edge.to == start) {
            continue;
        }
        W* prevCap = bestCap.tryGet(edge.to);
        if (!prevCap || *prevCap < edge.weight) {
            bestCap.add(edge.to, edge.weight);
            parent.add(edge.to, start);
            pq.Enqueue(edge.to, edge.weight);
            ++result.relaxedEdges;
        }
    }

    while (!pq.empty()) {
        V u = pq.Dequeue();
        if (settled.containsKey(u)) {
            continue;
        }
        settled.add(u, true);
        result.visitedOrder.pushBack(u);
        ++result.visitedCount;

        if (u == goal) {
            result.found = true;
            result.totalWeight = bestCap.get(goal);
            result.path = reconstructPath(start, goal, parent);
            break;
        }

        W curCap = bestCap.get(u);
        const auto& edges = graph.getOutgoingEdges(u);
        for (size_t i = 0; i < edges.size(); ++i) {
            const auto& edge = edges[i];
            if (WeightTraits<W>::isNegative(edge.weight)) {
                throw InvalidArgumentException("Widest path requires non-negative edge capacities");
            }
            if (settled.containsKey(edge.to)) {
                continue;
            }
            W bottleneck = (curCap < edge.weight) ? curCap : edge.weight;
            W* prevCap = bestCap.tryGet(edge.to);
            if (!prevCap || *prevCap < bottleneck) {
                bestCap.add(edge.to, bottleneck);
                parent.add(edge.to, u);
                pq.Enqueue(edge.to, bottleneck);
                ++result.relaxedEdges;
            }
        }
    }

    auto t1 = std::chrono::steady_clock::now();
    result.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
}

}
