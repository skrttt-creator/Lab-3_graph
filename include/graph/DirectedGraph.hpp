#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include "../core/DynamicArray.hpp"
#include "../core/Exceptions.hpp"
#include "../structures/HashDictionary.hpp"
#include "GraphTypes.hpp"

template <typename V, typename W = double, typename Hash = DefaultHash<V>>
    requires ValidHashKey<V, Hash> && GraphWeight<W>
class DirectedGraph {
private:
    struct VertexNode {
        Point2D coords;
        std::string label;
        DynamicArray<Edge<V, W>> outgoing;

        VertexNode() = default;
        VertexNode(Point2D c, std::string lbl)
            : coords(c), label(std::move(lbl)), outgoing() {}

        bool operator==(const VertexNode& other) const {
            return coords == other.coords && label == other.label && outgoing == other.outgoing;
        }
    };

    HashDictionary<V, VertexNode, Hash> adjacency;
    size_t edgeCount;

public:
    DirectedGraph() : adjacency(), edgeCount(0) {}

    void addVertex(const V& id, Point2D coords = Point2D{}, const std::string& label = "") {
        if (adjacency.containsKey(id)) {
            throw InvalidArgumentException("Vertex already exists in DirectedGraph");
        }
        adjacency.add(id, VertexNode(coords, label));
    }

    bool tryAddVertex(const V& id, Point2D coords = Point2D{}, const std::string& label = "") {
        if (adjacency.containsKey(id)) {
            return false;
        }
        adjacency.add(id, VertexNode(coords, label));
        return true;
    }

    void removeVertex(const V& id) {
        VertexNode* target = adjacency.tryGet(id);
        if (!target) {
            throw KeyNotFoundException("Vertex not found in DirectedGraph");
        }

        edgeCount -= target->outgoing.size();
        adjacency.remove(id);

        // удаляем входящие дуги к этой вершине у остальных узлов
        DynamicArray<V> remaining = getVertices();
        for (size_t i = 0; i < remaining.size(); ++i) {
            VertexNode* node = adjacency.tryGet(remaining[i]);
            if (!node) {
                continue;
            }
            bool changed = false;
            for (size_t j = 0; j < node->outgoing.size(); ++j) {
                if (node->outgoing[j].to == id) {
                    changed = true;
                    break;
                }
            }
            if (changed) {
                DynamicArray<Edge<V, W>> filtered;
                filtered.reserve(node->outgoing.size());
                for (size_t j = 0; j < node->outgoing.size(); ++j) {
                    if (!(node->outgoing[j].to == id)) {
                        filtered.pushBack(node->outgoing[j]);
                    } else {
                        --edgeCount;
                    }
                }
                node->outgoing = std::move(filtered);
            }
        }
    }

    bool containsVertex(const V& id) const {
        return adjacency.containsKey(id);
    }

    void addEdge(const V& from, const V& to, const W& weight) {
        VertexNode* src = adjacency.tryGet(from);
        if (!src || !adjacency.containsKey(to)) {
            throw KeyNotFoundException("Endpoint vertex not found in DirectedGraph");
        }

        for (size_t i = 0; i < src->outgoing.size(); ++i) {
            if (src->outgoing[i].to == to) {
                src->outgoing[i].weight = weight;
                return;
            }
        }

        src->outgoing.pushBack(Edge<V, W>(to, weight));
        ++edgeCount;
    }

    void addBidirectionalEdge(const V& u, const V& v, const W& weight) {
        addEdge(u, v, weight);
        addEdge(v, u, weight);
    }

    bool removeEdge(const V& from, const V& to) {
        VertexNode* src = adjacency.tryGet(from);
        if (!src || !adjacency.containsKey(to)) {
            throw KeyNotFoundException("Endpoint vertex not found in DirectedGraph");
        }

        bool found = false;
        for (size_t i = 0; i < src->outgoing.size(); ++i) {
            if (src->outgoing[i].to == to) {
                found = true;
                break;
            }
        }
        if (!found) {
            return false;
        }

        DynamicArray<Edge<V, W>> filtered;
        filtered.reserve(src->outgoing.size() - 1);
        for (size_t i = 0; i < src->outgoing.size(); ++i) {
            if (!(src->outgoing[i].to == to)) {
                filtered.pushBack(src->outgoing[i]);
            }
        }
        src->outgoing = std::move(filtered);
        --edgeCount;
        return true;
    }

    bool hasEdge(const V& from, const V& to) const {
        const VertexNode* src = adjacency.tryGet(from);
        if (!src) {
            return false;
        }
        for (size_t i = 0; i < src->outgoing.size(); ++i) {
            if (src->outgoing[i].to == to) {
                return true;
            }
        }
        return false;
    }

    const W& getEdgeWeight(const V& from, const V& to) const {
        const VertexNode* src = adjacency.tryGet(from);
        if (!src) {
            throw KeyNotFoundException("Source vertex not found in DirectedGraph");
        }
        for (size_t i = 0; i < src->outgoing.size(); ++i) {
            if (src->outgoing[i].to == to) {
                return src->outgoing[i].weight;
            }
        }
        throw KeyNotFoundException("Edge not found in DirectedGraph");
    }

    const DynamicArray<Edge<V, W>>& getOutgoingEdges(const V& id) const {
        const VertexNode* node = adjacency.tryGet(id);
        if (!node) {
            throw KeyNotFoundException("Vertex not found in DirectedGraph");
        }
        return node->outgoing;
    }

    Point2D getCoords(const V& id) const {
        const VertexNode* node = adjacency.tryGet(id);
        if (!node) {
            throw KeyNotFoundException("Vertex not found in DirectedGraph");
        }
        return node->coords;
    }

    void setCoords(const V& id, Point2D coords) {
        VertexNode* node = adjacency.tryGet(id);
        if (!node) {
            throw KeyNotFoundException("Vertex not found in DirectedGraph");
        }
        node->coords = coords;
    }

    const std::string& getLabel(const V& id) const {
        const VertexNode* node = adjacency.tryGet(id);
        if (!node) {
            throw KeyNotFoundException("Vertex not found in DirectedGraph");
        }
        return node->label;
    }

    void setLabel(const V& id, const std::string& label) {
        VertexNode* node = adjacency.tryGet(id);
        if (!node) {
            throw KeyNotFoundException("Vertex not found in DirectedGraph");
        }
        node->label = label;
    }

    DynamicArray<V> getVertices() const {
        DynamicArray<V> result;
        result.reserve(adjacency.getCount());
        auto it = adjacency.getIterator();
        while (it->hasNext()) {
            it->next();
            result.pushBack(it->getCurrentItem().key);
        }
        return result;
    }

    DynamicArray<FullEdge<V, W>> getAllEdges() const {
        DynamicArray<FullEdge<V, W>> result;
        result.reserve(edgeCount);
        auto it = adjacency.getIterator();
        while (it->hasNext()) {
            it->next();
            const auto& kv = it->getCurrentItem();
            const auto& out = kv.value.outgoing;
            for (size_t i = 0; i < out.size(); ++i) {
                result.pushBack(FullEdge<V, W>(kv.key, out[i].to, out[i].weight));
            }
        }
        return result;
    }

    size_t getVertexCount() const noexcept {
        return adjacency.getCount();
    }

    size_t getEdgeCount() const noexcept {
        return edgeCount;
    }

    bool isEmpty() const noexcept {
        return adjacency.isEmpty();
    }

    void clear() {
        adjacency.clear();
        edgeCount = 0;
    }
};
