#include "testing/Benchmarks.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include "core/Exceptions.hpp"
#include "graph/GraphAlgorithms.hpp"
#include "graph/GraphGenerator.hpp"

namespace {

AlgorithmComparisonRow measureSingle(const DirectedGraph<int, double>& graph,
                                     RouteAlgorithm algo,
                                     int start,
                                     int goal,
                                     int repeats) {
    AlgorithmComparisonRow row;
    row.algorithm = algo;
    if (repeats < 1) {
        repeats = 1;
    }

    try {
        double totalMs = 0.0;
        PathResult<int, double> lastRes;
        for (int r = 0; r < repeats; ++r) {
            lastRes = RoadNetwork::runAlgorithm(graph, algo, start, goal);
            totalMs += lastRes.elapsedMs;
        }
        row.ran = true;
        row.found = lastRes.found;
        row.hasNegativeCycle = lastRes.hasNegativeCycle;
        row.totalWeight = lastRes.totalWeight;
        row.timeMs = totalMs / static_cast<double>(repeats);
        row.visitedCount = lastRes.visitedCount;
        row.relaxedEdges = lastRes.relaxedEdges;
    } catch (const std::exception& ex) {
        row.ran = false;
        row.error = ex.what();
    }

    return row;
}

void appendGraphBenchmark(DynamicArray<BenchmarkRow>& out,
                          GraphTopology topo,
                          const DirectedGraph<int, double>& graph,
                          bool verbose) {
    int start = 0;
    int goal = 0;
    if (!RoadNetwork::pickCornerEndpoints(graph, start, goal)) {
        return;
    }

    size_t vCount = graph.getVertexCount();
    size_t eCount = graph.getEdgeCount();

    // Беллман-Форд имеет сложность O(V*E), ограничиваем порог чтобы замеры не зависали
    bool runBF = (vCount <= 1500);
    int fastRepeats = (vCount <= 1000) ? 5 : 3;

    RouteAlgorithm algos[4] = {
        RouteAlgorithm::Dijkstra,
        RouteAlgorithm::AStar,
        RouteAlgorithm::WidestPath,
        RouteAlgorithm::BellmanFord
    };

    for (int i = 0; i < 4; ++i) {
        RouteAlgorithm algo = algos[i];
        if (algo == RouteAlgorithm::BellmanFord && !runBF) {
            continue;
        }
        int reps = (algo == RouteAlgorithm::BellmanFord) ? 1 : fastRepeats;
        auto cmp = measureSingle(graph, algo, start, goal, reps);
        if (!cmp.ran) {
            continue;
        }

        BenchmarkRow row;
        row.topology = topologyToName(topo);
        row.vertices = vCount;
        row.edges = eCount;
        row.algorithm = algorithmToName(algo);
        row.timeMs = cmp.timeMs;
        row.visitedCount = cmp.visitedCount;
        row.relaxedEdges = cmp.relaxedEdges;
        row.found = cmp.found;
        row.totalWeight = cmp.totalWeight;
        out.pushBack(row);

        if (verbose) {
            std::cout << std::left << std::setw(16) << row.topology
                      << " V=" << std::setw(5) << row.vertices
                      << " E=" << std::setw(6) << row.edges
                      << " " << std::setw(13) << row.algorithm
                      << " time=" << std::fixed << std::setprecision(3) << std::setw(8) << row.timeMs << " ms"
                      << " visited=" << row.visitedCount << "\n";
        }
    }
}

}

DynamicArray<AlgorithmComparisonRow> compareAlgorithmsOnGraph(
    const DirectedGraph<int, double>& graph,
    int start,
    int goal,
    bool includeBellmanFord,
    int repeats) {
    DynamicArray<AlgorithmComparisonRow> rows;
    rows.pushBack(measureSingle(graph, RouteAlgorithm::Dijkstra, start, goal, repeats));
    rows.pushBack(measureSingle(graph, RouteAlgorithm::AStar, start, goal, repeats));
    rows.pushBack(measureSingle(graph, RouteAlgorithm::WidestPath, start, goal, repeats));
    if (includeBellmanFord) {
        rows.pushBack(measureSingle(graph, RouteAlgorithm::BellmanFord, start, goal, 1));
    }
    return rows;
}

DynamicArray<BenchmarkRow> runBenchmarkSuite(bool verbose, bool includeLarge) {
    DynamicArray<BenchmarkRow> rows;

    // сетка с препятствиями
    const size_t gridSidesAll[] = {10, 15, 20, 25, 30, 40, 55, 75, 95};
    size_t gridCount = includeLarge ? 9 : 6;
    for (size_t i = 0; i < gridCount; ++i) {
        GridParams gp;
        gp.rows = gridSidesAll[i];
        gp.cols = gridSidesAll[i];
        gp.cellSize = 25.0;
        gp.obstacleProb = 0.12;
        gp.oneWayProb = 0.10;
        gp.weightNoise = 0.25;
        gp.seed = static_cast<uint32_t>(100 + i);
        auto graph = GraphGenerator::generateGrid<double>(gp);
        appendGraphBenchmark(rows, GraphTopology::Grid, graph, verbose);
    }

    // случайный геометрический граф
    const size_t geoSizesAll[] = {100, 250, 500, 800, 1200, 2000, 3500, 5000};
    size_t geoCount = includeLarge ? 8 : 5;
    for (size_t i = 0; i < geoCount; ++i) {
        RandomGeoParams rp;
        rp.vertexCount = geoSizesAll[i];
        rp.areaSize = 1000.0;
        rp.maxNeighbors = 8;
        rp.oneWayProb = 0.15;
        rp.weightNoise = 0.30;
        rp.seed = static_cast<uint32_t>(200 + i);
        auto graph = GraphGenerator::generateRandomGeometric<double>(rp);
        appendGraphBenchmark(rows, GraphTopology::RandomGeometric, graph, verbose);
    }

    // кластерная сеть
    const size_t clusterCounts[] = {4, 5, 6, 8, 10, 12, 16};
    const size_t clusterNodes[]  = {25, 50, 80, 100, 120, 200, 250};
    size_t clustCount = includeLarge ? 7 : 5;
    for (size_t i = 0; i < clustCount; ++i) {
        ClusteredParams cp;
        cp.clusterCount = clusterCounts[i];
        cp.nodesPerCluster = clusterNodes[i];
        cp.areaSize = 1000.0;
        cp.highwaysPerCluster = 2;
        cp.oneWayProb = 0.10;
        cp.weightNoise = 0.25;
        cp.seed = static_cast<uint32_t>(300 + i);
        auto graph = GraphGenerator::generateClustered<double>(cp);
        appendGraphBenchmark(rows, GraphTopology::Clustered, graph, verbose);
    }

    return rows;
}

bool exportBenchmarksToCsv(const DynamicArray<BenchmarkRow>& rows,
                           const std::string& filepath) {
    std::filesystem::path p(filepath);
    if (p.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(p.parent_path(), ec);
    }

    std::ofstream out(filepath);
    if (!out.is_open()) {
        return false;
    }

    out << "topology,vertices,edges,algorithm,time_ms,visited,relaxed,found,total_weight\n";
    out << std::fixed << std::setprecision(4);

    for (size_t i = 0; i < rows.size(); ++i) {
        const auto& r = rows[i];
        out << r.topology << ","
            << r.vertices << ","
            << r.edges << ","
            << r.algorithm << ","
            << r.timeMs << ","
            << r.visitedCount << ","
            << r.relaxedEdges << ","
            << (r.found ? 1 : 0) << ","
            << r.totalWeight << "\n";
    }

    return true;
}

bool runAndExportBenchmarks(const std::string& filepath,
                            bool verbose,
                            bool includeLarge) {
    auto rows = runBenchmarkSuite(verbose, includeLarge);
    bool ok = exportBenchmarksToCsv(rows, filepath);
    if (verbose) {
        if (ok) {
            std::cout << "\nBenchmarks saved to " << filepath << " (" << rows.size() << " rows).\n";
        } else {
            std::cout << "\nFailed to save benchmarks to " << filepath << "\n";
        }
    }
    return ok;
}
