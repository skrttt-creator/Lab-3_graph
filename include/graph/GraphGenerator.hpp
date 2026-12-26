#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <string>
#include <type_traits>
#include "../core/DynamicArray.hpp"
#include "../core/Exceptions.hpp"
#include "DirectedGraph.hpp"
#include "GraphTypes.hpp"

enum class GraphTopology {
    Grid,
    RandomGeometric,
    Clustered
};

struct GridParams {
    size_t rows = 15;
    size_t cols = 15;
    double cellSize = 40.0;
    double obstacleProb = 0.15;
    double oneWayProb = 0.15;
    double weightNoise = 0.3;
    bool allowDiagonals = false;
    uint32_t seed = 42;
};

struct RandomGeoParams {
    size_t vertexCount = 200;
    double areaSize = 1000.0;
    double connectRadius = 0.0; // 0 = автоподбор радиуса
    size_t maxNeighbors = 8;
    double oneWayProb = 0.2;
    double weightNoise = 0.35;
    uint32_t seed = 42;
};

struct ClusteredParams {
    size_t clusterCount = 5;
    size_t nodesPerCluster = 25;
    double areaSize = 1000.0;
    double clusterSpread = 0.0; // 0 = автоподбор разброса
    size_t highwaysPerCluster = 2;
    double oneWayProb = 0.15;
    double weightNoise = 0.3;
    uint32_t seed = 42;
};

namespace GraphGenerator {

template <typename W>
W makeAdmissibleWeight(double euclidDist, double factor) {
    double raw = euclidDist * factor;
    if constexpr (std::is_integral_v<W>) {
        return static_cast<W>(std::ceil(raw));
    } else {
        return WeightTraits<W>::fromDouble(raw);
    }
}

template <typename W>
void addRoadSegment(DirectedGraph<int, W>& graph,
                    int u,
                    int v,
                    double dist,
                    double oneWayProb,
                    double minFactor,
                    double maxFactor,
                    std::mt19937& rng) {
    std::uniform_real_distribution<double> probDist(0.0, 1.0);
    std::uniform_real_distribution<double> factorDist(minFactor, maxFactor);

    W w1 = makeAdmissibleWeight<W>(dist, factorDist(rng));
    if (probDist(rng) < oneWayProb) {
        if (probDist(rng) < 0.5) {
            graph.addEdge(u, v, w1);
        } else {
            graph.addEdge(v, u, w1);
        }
    } else {
        W w2 = makeAdmissibleWeight<W>(dist, factorDist(rng));
        graph.addEdge(u, v, w1);
        graph.addEdge(v, u, w2);
    }
}

// городская сетка с кварталами-препятствиями
template <typename W = double>
DirectedGraph<int, W> generateGrid(const GridParams& params) {
    if (params.rows == 0 || params.cols == 0 || params.cellSize <= 0.0) {
        throw InvalidArgumentException("Invalid grid dimensions or cell size");
    }
    if (params.obstacleProb < 0.0 || params.obstacleProb >= 1.0) {
        throw InvalidArgumentException("obstacleProb must be in [0, 1)");
    }
    if (params.oneWayProb < 0.0 || params.oneWayProb > 1.0 || params.weightNoise < 0.0) {
        throw InvalidArgumentException("Invalid probability or weight noise");
    }

    DirectedGraph<int, W> graph;
    std::mt19937 rng(params.seed);
    std::uniform_real_distribution<double> prob(0.0, 1.0);

    size_t totalCells = params.rows * params.cols;
    DynamicArray<int> cellToId(totalCells);
    for (size_t i = 0; i < totalCells; ++i) {
        cellToId[i] = -1;
    }

    int nextId = 0;
    for (size_t r = 0; r < params.rows; ++r) {
        for (size_t c = 0; c < params.cols; ++c) {
            bool isCorner = (r == 0 && c == 0) ||
                            (r + 1 == params.rows && c + 1 == params.cols);
            if (!isCorner && prob(rng) < params.obstacleProb) {
                continue;
            }
            int id = nextId++;
            cellToId[r * params.cols + c] = id;
            Point2D pos(static_cast<double>(c) * params.cellSize,
                        static_cast<double>(r) * params.cellSize);
            std::string label = "R" + std::to_string(r) + "C" + std::to_string(c);
            graph.addVertex(id, pos, label);
        }
    }

    double maxFactor = 1.0 + params.weightNoise;
    for (size_t r = 0; r < params.rows; ++r) {
        for (size_t c = 0; c < params.cols; ++c) {
            int u = cellToId[r * params.cols + c];
            if (u < 0) {
                continue;
            }
            if (c + 1 < params.cols) {
                int right = cellToId[r * params.cols + (c + 1)];
                if (right >= 0) {
                    addRoadSegment(graph, u, right, params.cellSize,
                                   params.oneWayProb, 1.0, maxFactor, rng);
                }
            }
            if (r + 1 < params.rows) {
                int down = cellToId[(r + 1) * params.cols + c];
                if (down >= 0) {
                    addRoadSegment(graph, u, down, params.cellSize,
                                   params.oneWayProb, 1.0, maxFactor, rng);
                }
            }
            if (params.allowDiagonals && r + 1 < params.rows) {
                double diag = params.cellSize * std::sqrt(2.0);
                if (c + 1 < params.cols) {
                    int dr = cellToId[(r + 1) * params.cols + (c + 1)];
                    if (dr >= 0) {
                        addRoadSegment(graph, u, dr, diag,
                                       params.oneWayProb, 1.0, maxFactor, rng);
                    }
                }
                if (c > 0) {
                    int dl = cellToId[(r + 1) * params.cols + (c - 1)];
                    if (dl >= 0) {
                        addRoadSegment(graph, u, dl, diag,
                                       params.oneWayProb, 1.0, maxFactor, rng);
                    }
                }
            }
        }
    }

    return graph;
}

// случайный геометрический граф на плоскости
template <typename W = double>
DirectedGraph<int, W> generateRandomGeometric(const RandomGeoParams& params) {
    if (params.vertexCount == 0 || params.areaSize <= 0.0) {
        throw InvalidArgumentException("Invalid vertex count or area size");
    }
    if (params.oneWayProb < 0.0 || params.oneWayProb > 1.0 || params.weightNoise < 0.0) {
        throw InvalidArgumentException("Invalid probability or weight noise");
    }

    DirectedGraph<int, W> graph;
    std::mt19937 rng(params.seed);
    std::uniform_real_distribution<double> coordDist(0.0, params.areaSize);

    DynamicArray<Point2D> coords;
    coords.reserve(params.vertexCount);

    for (size_t i = 0; i < params.vertexCount; ++i) {
        Point2D p(coordDist(rng), coordDist(rng));
        coords.pushBack(p);
        graph.addVertex(static_cast<int>(i), p, "N" + std::to_string(i));
    }

    if (params.vertexCount < 2) {
        return graph;
    }

    double radius = params.connectRadius;
    if (radius <= 0.0) {
        double targetDeg = static_cast<double>(std::max<size_t>(4, params.maxNeighbors));
        radius = params.areaSize * std::sqrt(targetDeg / (3.1415926535 * static_cast<double>(params.vertexCount)));
        radius = std::clamp(radius, params.areaSize * 0.02, params.areaSize * 0.5);
    }

    // пространственная сетка для быстрого поиска соседей в радиусе
    size_t gridDim = static_cast<size_t>(std::ceil(params.areaSize / radius));
    if (gridDim < 1) {
        gridDim = 1;
    }
    if (gridDim > 128) {
        gridDim = 128;
    }
    double binSize = params.areaSize / static_cast<double>(gridDim);

    DynamicArray<DynamicArray<int>> bins(gridDim * gridDim);
    for (size_t i = 0; i < params.vertexCount; ++i) {
        size_t bx = std::min(gridDim - 1, static_cast<size_t>(coords[i].x / binSize));
        size_t by = std::min(gridDim - 1, static_cast<size_t>(coords[i].y / binSize));
        bins[by * gridDim + bx].pushBack(static_cast<int>(i));
    }

    DynamicArray<size_t> deg(params.vertexCount);
    double maxFactor = 1.0 + params.weightNoise;

    for (size_t i = 0; i < params.vertexCount; ++i) {
        size_t bx = std::min(gridDim - 1, static_cast<size_t>(coords[i].x / binSize));
        size_t by = std::min(gridDim - 1, static_cast<size_t>(coords[i].y / binSize));

        size_t x0 = (bx > 0) ? bx - 1 : 0;
        size_t x1 = std::min(gridDim - 1, bx + 1);
        size_t y0 = (by > 0) ? by - 1 : 0;
        size_t y1 = std::min(gridDim - 1, by + 1);

        for (size_t ny = y0; ny <= y1; ++ny) {
            for (size_t nx = x0; nx <= x1; ++nx) {
                const auto& cell = bins[ny * gridDim + nx];
                for (size_t k = 0; k < cell.size(); ++k) {
                    int j = cell[k];
                    if (j <= static_cast<int>(i)) {
                        continue;
                    }
                    if (params.maxNeighbors > 0 &&
                        (deg[i] >= params.maxNeighbors || deg[static_cast<size_t>(j)] >= params.maxNeighbors)) {
                        continue;
                    }
                    double d = coords[i].distanceTo(coords[static_cast<size_t>(j)]);
                    if (d <= radius && d > 0.0) {
                        addRoadSegment(graph, static_cast<int>(i), j, d,
                                       params.oneWayProb, 1.0, maxFactor, rng);
                        ++deg[i];
                        ++deg[static_cast<size_t>(j)];
                    }
                }
            }
        }
    }

    return graph;
}

// кластерная сеть: города и соединяющие магистрали
template <typename W = double>
DirectedGraph<int, W> generateClustered(const ClusteredParams& params) {
    if (params.clusterCount == 0 || params.nodesPerCluster == 0 || params.areaSize <= 0.0) {
        throw InvalidArgumentException("Invalid cluster parameters");
    }
    if (params.oneWayProb < 0.0 || params.oneWayProb > 1.0 || params.weightNoise < 0.0) {
        throw InvalidArgumentException("Invalid probability or weight noise");
    }

    DirectedGraph<int, W> graph;
    std::mt19937 rng(params.seed);

    double spread = params.clusterSpread;
    if (spread <= 0.0) {
        spread = params.areaSize / (std::sqrt(static_cast<double>(params.clusterCount)) * 3.2);
    }

    DynamicArray<Point2D> centers;
    centers.reserve(params.clusterCount);
    double margin = std::min(params.areaSize * 0.15, spread);
    std::uniform_real_distribution<double> centerDist(margin, params.areaSize - margin);

    for (size_t c = 0; c < params.clusterCount; ++c) {
        Point2D best(centerDist(rng), centerDist(rng));
        double bestMinDist = -1.0;
        for (int attempt = 0; attempt < 15 && c > 0; ++attempt) {
            Point2D cand(centerDist(rng), centerDist(rng));
            double minDist = params.areaSize * 2.0;
            for (size_t prev = 0; prev < centers.size(); ++prev) {
                minDist = std::min(minDist, cand.distanceTo(centers[prev]));
            }
            if (minDist > bestMinDist) {
                bestMinDist = minDist;
                best = cand;
            }
        }
        centers.pushBack(best);
    }

    std::uniform_real_distribution<double> angleDist(0.0, 2.0 * 3.1415926535);
    std::uniform_real_distribution<double> radDist(0.0, 1.0);

    DynamicArray<Point2D> coords;
    coords.reserve(params.clusterCount * params.nodesPerCluster);
    int nextId = 0;

    for (size_t c = 0; c < params.clusterCount; ++c) {
        for (size_t k = 0; k < params.nodesPerCluster; ++k) {
            double r = spread * std::sqrt(radDist(rng));
            double a = angleDist(rng);
            double x = std::clamp(centers[c].x + r * std::cos(a), 0.0, params.areaSize);
            double y = std::clamp(centers[c].y + r * std::sin(a), 0.0, params.areaSize);
            Point2D p(x, y);
            coords.pushBack(p);
            std::string label = "C" + std::to_string(c) + "_" + std::to_string(k);
            graph.addVertex(nextId++, p, label);
        }
    }

    double localRadius = spread * 2.2 / std::sqrt(static_cast<double>(std::max<size_t>(2, params.nodesPerCluster)));
    double maxLocalFactor = 1.15 + params.weightNoise;

    // локальные дороги внутри каждого кластера
    for (size_t c = 0; c < params.clusterCount; ++c) {
        size_t base = c * params.nodesPerCluster;
        for (size_t i = 0; i < params.nodesPerCluster; ++i) {
            int u = static_cast<int>(base + i);
            int nearest = -1;
            double nearestDist = params.areaSize * 3.0;
            size_t added = 0;

            for (size_t j = i + 1; j < params.nodesPerCluster; ++j) {
                int v = static_cast<int>(base + j);
                double d = coords[base + i].distanceTo(coords[base + j]);
                if (d < nearestDist) {
                    nearestDist = d;
                    nearest = v;
                }
                if (d <= localRadius && added < 4) {
                    addRoadSegment(graph, u, v, d, params.oneWayProb, 1.1, maxLocalFactor, rng);
                    ++added;
                }
            }

            if (added == 0 && nearest >= 0) {
                addRoadSegment(graph, u, nearest, nearestDist, 0.0, 1.1, maxLocalFactor, rng);
            }
        }
    }

    // магистрали между соседними кластерами
    std::uniform_int_distribution<size_t> nodePick(0, params.nodesPerCluster - 1);
    for (size_t c = 0; c < params.clusterCount; ++c) {
        DynamicArray<size_t> order;
        for (size_t other = 0; other < params.clusterCount; ++other) {
            if (other != c) {
                order.pushBack(other);
            }
        }
        // сортируем кластеры по удалённости
        for (size_t i = 0; i < order.size(); ++i) {
            for (size_t j = i + 1; j < order.size(); ++j) {
                if (centers[c].distanceTo(centers[order[j]]) <
                    centers[c].distanceTo(centers[order[i]])) {
                    std::swap(order[i], order[j]);
                }
            }
        }

        size_t links = std::min(params.highwaysPerCluster, order.size());
        for (size_t l = 0; l < links; ++l) {
            size_t targetCluster = order[l];
            int u = static_cast<int>(c * params.nodesPerCluster + nodePick(rng));
            int v = static_cast<int>(targetCluster * params.nodesPerCluster + nodePick(rng));
            double d = coords[static_cast<size_t>(u)].distanceTo(coords[static_cast<size_t>(v)]);
            addRoadSegment(graph, u, v, d, 0.0, 1.0, 1.05, rng);
        }
    }

    return graph;
}

}
