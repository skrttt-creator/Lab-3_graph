#pragma once

#include <cstddef>
#include <string>
#include "../app/RoadNetwork.hpp"
#include "../core/DynamicArray.hpp"
#include "../graph/DirectedGraph.hpp"

struct AlgorithmComparisonRow {
    RouteAlgorithm algorithm = RouteAlgorithm::Dijkstra;
    bool ran = false;
    bool found = false;
    bool hasNegativeCycle = false;
    double totalWeight = 0.0;
    double timeMs = 0.0;
    size_t visitedCount = 0;
    size_t relaxedEdges = 0;
    std::string error;
};

struct BenchmarkRow {
    std::string topology;
    size_t vertices = 0;
    size_t edges = 0;
    std::string algorithm;
    double timeMs = 0.0;
    size_t visitedCount = 0;
    size_t relaxedEdges = 0;
    bool found = false;
    double totalWeight = 0.0;
};

DynamicArray<AlgorithmComparisonRow> compareAlgorithmsOnGraph(
    const DirectedGraph<int, double>& graph,
    int start,
    int goal,
    bool includeBellmanFord = true,
    int repeats = 1);

DynamicArray<BenchmarkRow> runBenchmarkSuite(bool verbose = true, bool includeLarge = true);

bool exportBenchmarksToCsv(const DynamicArray<BenchmarkRow>& rows,
                           const std::string& filepath = "data/benchmarks.csv");

bool runAndExportBenchmarks(const std::string& filepath = "data/benchmarks.csv",
                            bool verbose = true,
                            bool includeLarge = true);
