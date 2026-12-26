#include "testing/Tests.hpp"

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include "app/RoadNetwork.hpp"
#include "core/Exceptions.hpp"
#include "core/Sequence.hpp"
#include "graph/DirectedGraph.hpp"
#include "graph/GraphAlgorithms.hpp"
#include "graph/GraphGenerator.hpp"
#include "graph/GraphTypes.hpp"
#include "structures/PriorityQueue.hpp"

namespace {

struct TestContext {
    TestSummary summary;
    bool verbose;

    void check(bool condition, const std::string& name) {
        if (condition) {
            ++summary.passed;
            if (verbose) {
                std::cout << "[PASS] " << name << "\n";
            }
        } else {
            ++summary.failed;
            std::cout << "[FAIL] " << name << "\n";
        }
    }

    template <typename ExceptionType, typename Func>
    void checkThrows(Func&& fn, const std::string& name) {
        try {
            fn();
            check(false, name + " (no exception thrown)");
        } catch (const ExceptionType&) {
            check(true, name);
        } catch (...) {
            check(false, name + " (wrong exception type)");
        }
    }
};

bool approxEqual(double a, double b, double eps = 1e-6) {
    return std::fabs(a - b) <= eps;
}

// тесты Sequence и PriorityQueue (M-3.4)
void testSequenceAndPriorityQueue(TestContext& tc) {
    ArraySequence<int> seq;
    tc.check(seq.GetLength() == 0, "ArraySequence initially empty");
    tc.checkThrows<EmptyCollectionException>([&]() { seq.GetFirst(); }, "ArraySequence::GetFirst empty throws");

    seq.Append(20);
    seq.Prepend(10);
    seq.InsertAt(2, 30);
    seq.InsertAt(1, 15);
    tc.check(seq.GetLength() == 4 && seq.GetFirst() == 10 && seq.GetLast() == 30 && seq.Get(1) == 15,
             "ArraySequence append/prepend/insertAt/get");

    auto sub = seq.GetSubsequence(1, 2);
    tc.check(sub->GetLength() == 2 && sub->Get(0) == 15 && sub->Get(1) == 20,
             "ArraySequence GetSubsequence");

    seq.Remove(15);
    tc.check(seq.GetLength() == 3 && seq.Get(1) == 20, "ArraySequence Remove");
    tc.checkThrows<KeyNotFoundException>([&]() { seq.Remove(999); }, "ArraySequence Remove missing throws");
    tc.checkThrows<IndexOutOfRangeException>([&]() { seq.Get(10); }, "ArraySequence Get out of range throws");

    // min-heap PriorityQueue
    PriorityQueue<std::string, int, std::less<int>> minPq;
    tc.check(minPq.empty() && minPq.GetLength() == 0, "PriorityQueue initially empty");
    tc.checkThrows<EmptyCollectionException>([&]() { minPq.Dequeue(); }, "PriorityQueue Dequeue empty throws");

    minPq.Enqueue("low", 30);
    minPq.Enqueue("high", 5);
    minPq.Enqueue("mid", 15);
    minPq.Enqueue("top", 1);

    tc.check(minPq.PeekFirst() == "top" && minPq.PeekFirstPriority() == 1, "PriorityQueue PeekFirst");
    tc.check(minPq.Peek(0) == "top" && minPq.GetLength() == 4, "PriorityQueue Peek and length");
    tc.check(minPq.Dequeue() == "top", "PriorityQueue Dequeue 1");
    tc.check(minPq.Dequeue() == "high", "PriorityQueue Dequeue 2");
    tc.check(minPq.Dequeue() == "mid", "PriorityQueue Dequeue 3");
    tc.check(minPq.Dequeue() == "low", "PriorityQueue Dequeue 4");
    tc.check(minPq.empty(), "PriorityQueue empty after draining");

    // max-heap PriorityQueue
    PriorityQueue<int, double, std::greater<double>> maxPq;
    maxPq.Enqueue(1, 10.5);
    maxPq.Enqueue(2, 42.0);
    maxPq.Enqueue(3, 25.0);
    tc.check(maxPq.Dequeue() == 2 && maxPq.Dequeue() == 3 && maxPq.Dequeue() == 1,
             "PriorityQueue max-heap order");

    // проверка контракта наследования от Sequence
    PriorityQueue<int, int> basePq;
    Sequence<int>* seqView = &basePq;
    seqView->Append(100);
    seqView->Prepend(200);
    tc.check(seqView->GetLength() == 2, "PriorityQueue Append/Prepend via Sequence delegate to Enqueue");
    tc.checkThrows<InvalidOperationException>([&]() { seqView->InsertAt(0, 5); },
                                              "PriorityQueue InsertAt throws invalid operation");
    tc.checkThrows<InvalidOperationException>([&]() { seqView->Remove(100); },
                                              "PriorityQueue Remove throws invalid operation");
}

// тесты ориентированного графа (M-1.1)
void testDirectedGraph(TestContext& tc) {
    DirectedGraph<int, double> g;
    tc.check(g.isEmpty() && g.getVertexCount() == 0 && g.getEdgeCount() == 0, "DirectedGraph initially empty");

    g.addVertex(0, Point2D(0.0, 0.0), "A");
    g.addVertex(1, Point2D(3.0, 4.0), "B");
    g.addVertex(2, Point2D(6.0, 0.0), "C");

    tc.checkThrows<InvalidArgumentException>([&]() { g.addVertex(0); },
                                             "DirectedGraph duplicate vertex throws");
    tc.check(!g.tryAddVertex(1), "DirectedGraph tryAddVertex returns false on duplicate");

    g.addEdge(0, 1, 5.0);
    g.addEdge(1, 2, 7.0);
    g.addEdge(2, 0, 9.0);
    g.addEdge(0, 1, 6.0); // обновление веса существующей дуги
    tc.check(g.getEdgeCount() == 3 && approxEqual(g.getEdgeWeight(0, 1), 6.0),
             "DirectedGraph addEdge and update weight");

    tc.check(g.hasEdge(0, 1) && !g.hasEdge(1, 0), "DirectedGraph orientation preserved");
    tc.checkThrows<KeyNotFoundException>([&]() { g.addEdge(0, 99, 1.0); },
                                         "DirectedGraph addEdge missing vertex throws");
    tc.checkThrows<KeyNotFoundException>([&]() { g.getEdgeWeight(1, 0); },
                                         "DirectedGraph getEdgeWeight missing edge throws");

    // удаление вершины должно удалить все входящие и исходящие дуги
    g.removeVertex(1);
    tc.check(!g.containsVertex(1) && g.getVertexCount() == 2 && g.getEdgeCount() == 1,
             "DirectedGraph removeVertex cleans incoming and outgoing edges");
    tc.check(!g.hasEdge(0, 1) && g.hasEdge(2, 0), "DirectedGraph remaining edge intact");

    tc.check(g.removeEdge(2, 0) && !g.removeEdge(2, 0) && g.getEdgeCount() == 0,
             "DirectedGraph removeEdge");
}

// тесты поиска кратчайших путей и кросс-валидация
void testShortestPaths(TestContext& tc) {
    DirectedGraph<int, double> g;
    g.addVertex(0, Point2D(0.0, 0.0));
    g.addVertex(1, Point2D(2.0, 0.0));
    g.addVertex(2, Point2D(2.0, 3.0));
    g.addVertex(3, Point2D(5.0, 3.0));
    g.addVertex(4, Point2D(10.0, 10.0)); // изолированная вершина

    g.addEdge(0, 1, 2.0);
    g.addEdge(1, 2, 3.0);
    g.addEdge(2, 3, 3.0);
    g.addEdge(0, 3, 20.0);
    g.addEdge(1, 3, 5.0);

    auto rD = GraphAlgorithms::dijkstra(g, 0, 3);
    auto rBF = GraphAlgorithms::bellmanFord(g, 0, 3);
    auto rA = GraphAlgorithms::aStar(g, 0, 3);

    tc.check(rD.found && approxEqual(rD.totalWeight, 7.0) && rD.path.size() == 3,
             "Dijkstra exact shortest path");
    tc.check(rBF.found && approxEqual(rBF.totalWeight, 7.0) && !rBF.hasNegativeCycle,
             "Bellman-Ford exact shortest path");
    tc.check(rA.found && approxEqual(rA.totalWeight, 7.0),
             "A* exact shortest path");

    // start == goal
    auto sameD = GraphAlgorithms::dijkstra(g, 2, 2);
    auto sameA = GraphAlgorithms::aStar(g, 2, 2);
    tc.check(sameD.found && approxEqual(sameD.totalWeight, 0.0) && sameD.path.size() == 1,
             "Dijkstra start == goal");
    tc.check(sameA.found && approxEqual(sameA.totalWeight, 0.0) && sameA.path.size() == 1,
             "A* start == goal");

    // недостижимая вершина
    auto unreachD = GraphAlgorithms::dijkstra(g, 0, 4);
    auto unreachBF = GraphAlgorithms::bellmanFord(g, 0, 4);
    auto unreachA = GraphAlgorithms::aStar(g, 0, 4);
    tc.check(!unreachD.found && !unreachBF.found && !unreachA.found,
             "All shortest path algorithms report unreachable goal");

    // несуществующая вершина
    tc.checkThrows<KeyNotFoundException>([&]() { GraphAlgorithms::dijkstra(g, 0, 77); },
                                         "Dijkstra missing vertex throws");
    tc.checkThrows<KeyNotFoundException>([&]() { GraphAlgorithms::aStar(g, 77, 0); },
                                         "A* missing vertex throws");

    // кросс-валидация на сгенерированных графах всех 3 топологий
    GridParams gp;
    gp.rows = 12;
    gp.cols = 12;
    gp.obstacleProb = 0.15;
    gp.seed = 101;
    auto grid = GraphGenerator::generateGrid<double>(gp);

    int s = 0, t = 0;
    RoadNetwork::pickCornerEndpoints(grid, s, t);
    auto gd = GraphAlgorithms::dijkstra(grid, s, t);
    auto gbf = GraphAlgorithms::bellmanFord(grid, s, t);
    auto ga = GraphAlgorithms::aStar(grid, s, t);
    tc.check(gd.found == gbf.found && gd.found == ga.found &&
             (!gd.found || (approxEqual(gd.totalWeight, gbf.totalWeight) &&
                            approxEqual(gd.totalWeight, ga.totalWeight))),
             "Cross-validation Dijkstra == Bellman-Ford == A* on Grid");

    RandomGeoParams rp;
    rp.vertexCount = 120;
    rp.seed = 202;
    auto rgeo = GraphGenerator::generateRandomGeometric<double>(rp);
    RoadNetwork::pickCornerEndpoints(rgeo, s, t);
    auto rd = GraphAlgorithms::dijkstra(rgeo, s, t);
    auto rbf2 = GraphAlgorithms::bellmanFord(rgeo, s, t);
    auto ra = GraphAlgorithms::aStar(rgeo, s, t);
    tc.check(rd.found == rbf2.found && rd.found == ra.found &&
             (!rd.found || (approxEqual(rd.totalWeight, rbf2.totalWeight) &&
                            approxEqual(rd.totalWeight, ra.totalWeight))),
             "Cross-validation Dijkstra == Bellman-Ford == A* on RandomGeometric");

    ClusteredParams cp;
    cp.clusterCount = 4;
    cp.nodesPerCluster = 20;
    cp.seed = 303;
    auto clust = GraphGenerator::generateClustered<double>(cp);
    RoadNetwork::pickCornerEndpoints(clust, s, t);
    auto cd = GraphAlgorithms::dijkstra(clust, s, t);
    auto cbf = GraphAlgorithms::bellmanFord(clust, s, t);
    auto ca = GraphAlgorithms::aStar(clust, s, t);
    tc.check(cd.found == cbf.found && cd.found == ca.found &&
             (!cd.found || (approxEqual(cd.totalWeight, cbf.totalWeight) &&
                            approxEqual(cd.totalWeight, ca.totalWeight))),
             "Cross-validation Dijkstra == Bellman-Ford == A* on Clustered");
}

// тесты отрицательных весов и отрицательных циклов
void testNegativeWeights(TestContext& tc) {
    auto gValid = RoadNetwork::createDemoSubsidyMap(false);
    auto bfOk = GraphAlgorithms::bellmanFord(gValid, 0, 4);
    tc.check(bfOk.found && !bfOk.hasNegativeCycle && approxEqual(bfOk.totalWeight, 9.0),
             "Bellman-Ford handles negative edge weights without cycle");

    tc.checkThrows<InvalidArgumentException>([&]() { GraphAlgorithms::dijkstra(gValid, 0, 4); },
                                             "Dijkstra rejects negative edge weight");
    tc.checkThrows<InvalidArgumentException>([&]() { GraphAlgorithms::aStar(gValid, 0, 4); },
                                             "A* rejects negative edge weight");

    auto gCycle = RoadNetwork::createDemoSubsidyMap(true);
    auto bfCycle = GraphAlgorithms::bellmanFord(gCycle, 0, 4);
    tc.check(bfCycle.hasNegativeCycle && !bfCycle.found,
             "Bellman-Ford detects reachable negative cycle");
}

// тесты пути с максимальной пропускной способностью (M-2.9.1)
void testWidestPath(TestContext& tc) {
    auto cargo = RoadNetwork::createDemoCargoMap();
    auto res = GraphAlgorithms::widestPath(cargo, 0, 6);
    tc.check(res.found && approxEqual(res.totalWeight, 35.0) && res.path.size() == 4,
             "WidestPath selects northern highway with bottleneck 35");

    cargo.addVertex(99, Point2D(0.0, 0.0), "Isolated");
    auto unreach = GraphAlgorithms::widestPath(cargo, 0, 99);
    tc.check(!unreach.found, "WidestPath unreachable returns found=false");

    auto same = GraphAlgorithms::widestPath(cargo, 0, 0);
    tc.check(same.found && approxEqual(same.totalWeight, 0.0), "WidestPath start == goal");

    cargo.addEdge(0, 99, -5.0);
    tc.checkThrows<InvalidArgumentException>([&]() { GraphAlgorithms::widestPath(cargo, 0, 6); },
                                             "WidestPath rejects negative capacity");
}

// тесты обобщённости типов (int и пользовательский Duration + строковые ключи)
void testGenericTypes(TestContext& tc) {
    DirectedGraph<int, int> intGraph;
    intGraph.addVertex(0, Point2D(0.0, 0.0));
    intGraph.addVertex(1, Point2D(3.0, 0.0));
    intGraph.addVertex(2, Point2D(3.0, 4.0));
    intGraph.addEdge(0, 1, 4);
    intGraph.addEdge(1, 2, 5);
    intGraph.addEdge(0, 2, 12);

    auto intD = GraphAlgorithms::dijkstra(intGraph, 0, 2);
    auto intA = GraphAlgorithms::aStar(intGraph, 0, 2);
    auto intW = GraphAlgorithms::widestPath(intGraph, 0, 2);
    tc.check(intD.found && intD.totalWeight == 9 && intA.found && intA.totalWeight == 9,
             "Generic int weights with Dijkstra and A*");
    tc.check(intW.found && intW.totalWeight == 12, "Generic int weights with WidestPath");

    DirectedGraph<std::string, Duration> timeGraph;
    timeGraph.addVertex("Moscow", Point2D(0.0, 0.0));
    timeGraph.addVertex("Tver", Point2D(160.0, 50.0));
    timeGraph.addVertex("SPb", Point2D(630.0, 200.0));

    timeGraph.addEdge("Moscow", "Tver", Duration::fromMinutes(120.0));
    timeGraph.addEdge("Tver", "SPb", Duration::fromMinutes(300.0));
    timeGraph.addEdge("Moscow", "SPb", Duration::fromMinutes(500.0));

    auto timeD = GraphAlgorithms::dijkstra(timeGraph, std::string("Moscow"), std::string("SPb"));
    auto timeBF = GraphAlgorithms::bellmanFord(timeGraph, std::string("Moscow"), std::string("SPb"));

    // допустимая эвристика времени: расстояние / макс. скорость (10 ед./сек)
    auto timeHeuristic = [](const DirectedGraph<std::string, Duration>& gr,
                            const std::string& u,
                            const std::string& goal) {
        return Duration(gr.getCoords(u).distanceTo(gr.getCoords(goal)) / 10.0);
    };
    auto timeA = GraphAlgorithms::aStar(timeGraph, std::string("Moscow"), std::string("SPb"), timeHeuristic);

    tc.check(timeD.found && timeD.totalWeight == Duration::fromMinutes(420.0),
             "Generic Duration weight with string vertices (Dijkstra)");
    tc.check(timeBF.found && timeBF.totalWeight == timeD.totalWeight &&
             timeA.found && timeA.totalWeight == timeD.totalWeight,
             "Generic Duration weight cross-validation (Bellman-Ford and A*)");
}

// тесты генераторов графов (M-3.1)
void testGenerators(TestContext& tc) {
    GridParams badGrid;
    badGrid.rows = 0;
    tc.checkThrows<InvalidArgumentException>([&]() { GraphGenerator::generateGrid<double>(badGrid); },
                                             "Grid generator rejects zero rows");

    RandomGeoParams badGeo;
    badGeo.vertexCount = 0;
    tc.checkThrows<InvalidArgumentException>([&]() { GraphGenerator::generateRandomGeometric<double>(badGeo); },
                                             "RandomGeometric generator rejects zero vertices");

    ClusteredParams badClust;
    badClust.clusterCount = 0;
    tc.checkThrows<InvalidArgumentException>([&]() { GraphGenerator::generateClustered<double>(badClust); },
                                             "Clustered generator rejects zero clusters");

    GridParams gp;
    gp.rows = 10;
    gp.cols = 10;
    gp.obstacleProb = 0.0;
    auto fullGrid = GraphGenerator::generateGrid<double>(gp);
    tc.check(fullGrid.getVertexCount() == 100 && fullGrid.getEdgeCount() > 0,
             "Grid generator builds expected 10x10 graph");

    // проверка допустимости весов (weight >= euclidDist)
    bool admissible = true;
    auto allEdges = fullGrid.getAllEdges();
    for (size_t i = 0; i < allEdges.size(); ++i) {
        double d = fullGrid.getCoords(allEdges[i].from).distanceTo(fullGrid.getCoords(allEdges[i].to));
        if (allEdges[i].weight + 1e-9 < d) {
            admissible = false;
            break;
        }
    }
    tc.check(admissible, "Generated edge weights satisfy A* admissibility");
}

}

TestSummary runAllTests(bool verbose) {
    TestContext tc{{0, 0}, verbose};

    testSequenceAndPriorityQueue(tc);
    testDirectedGraph(tc);
    testShortestPaths(tc);
    testNegativeWeights(tc);
    testWidestPath(tc);
    testGenericTypes(tc);
    testGenerators(tc);

    std::cout << "\nTests finished: " << tc.summary.passed << " passed, "
              << tc.summary.failed << " failed.\n";
    return tc.summary;
}
