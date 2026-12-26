#include "ui/MenuUI.hpp"

#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include "app/RoadNetwork.hpp"
#include "core/Exceptions.hpp"
#include "graph/DirectedGraph.hpp"
#include "graph/GraphGenerator.hpp"
#include "testing/Benchmarks.hpp"
#include "testing/Tests.hpp"

namespace {

void clearInput() {
    std::cin.clear();
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
}

template <typename T>
bool readValue(const std::string& prompt, T& out) {
    std::cout << prompt;
    if (!(std::cin >> out)) {
        clearInput();
        std::cout << "Ошибка ввода.\n";
        return false;
    }
    return true;
}

void printGraphInfo(const DirectedGraph<int, double>& g) {
    std::cout << "Вершин: " << g.getVertexCount()
              << ", дуг: " << g.getEdgeCount() << "\n";
    if (g.getVertexCount() == 0) {
        return;
    }
    if (g.getVertexCount() > 30) {
        std::cout << "(граф большой, показаны первые 20 вершин)\n";
    }
    auto verts = g.getVertices();
    size_t limit = verts.size() < 20 ? verts.size() : 20;
    for (size_t i = 0; i < limit; ++i) {
        int id = verts[i];
        Point2D p = g.getCoords(id);
        const auto& lbl = g.getLabel(id);
        std::cout << "  [" << id << "]";
        if (!lbl.empty()) {
            std::cout << " " << lbl;
        }
        std::cout << " (" << p.x << ", " << p.y << ") -> ";
        const auto& out = g.getOutgoingEdges(id);
        for (size_t j = 0; j < out.size(); ++j) {
            if (j > 0) std::cout << ", ";
            std::cout << out[j].to << "(" << out[j].weight << ")";
        }
        std::cout << "\n";
    }
}

void printPathResult(RouteAlgorithm algo, const PathResult<int, double>& res) {
    std::cout << "\nАлгоритм: " << algorithmToName(algo) << "\n";
    if (res.hasNegativeCycle) {
        std::cout << "Результат: обнаружен достижимый цикл отрицательного веса.\n";
    } else if (!res.found) {
        std::cout << "Результат: путь не найден.\n";
    } else {
        std::cout << "Итоговый вес: " << std::fixed << std::setprecision(3) << res.totalWeight << "\n";
        std::cout << "Путь (" << res.path.size() << " узлов): ";
        for (size_t i = 0; i < res.path.size(); ++i) {
            if (i > 0) std::cout << " -> ";
            std::cout << res.path[i];
        }
        std::cout << "\n";
    }
    std::cout << "Время: " << std::fixed << std::setprecision(4) << res.elapsedMs << " мс"
              << ", просмотрено вершин: " << res.visitedCount
              << ", релаксаций: " << res.relaxedEdges << "\n";
}

void editGraphMenu(DirectedGraph<int, double>& g) {
    while (true) {
        std::cout << "\n-- Редактирование графа --\n"
                  << "1. Добавить вершину\n"
                  << "2. Удалить вершину\n"
                  << "3. Добавить направленную дугу\n"
                  << "4. Добавить двустороннюю дорогу\n"
                  << "5. Удалить дугу\n"
                  << "6. Показать граф\n"
                  << "7. Очистить граф\n"
                  << "0. Назад\n";
        int cmd = -1;
        if (!readValue("Выбор: ", cmd)) continue;
        if (cmd == 0) break;

        try {
            if (cmd == 1) {
                int id = 0;
                double x = 0.0, y = 0.0;
                std::string label;
                if (!readValue("ID вершины: ", id)) continue;
                if (!readValue("Координата X: ", x)) continue;
                if (!readValue("Координата Y: ", y)) continue;
                std::cout << "Метка (одно слово или '-'): ";
                std::cin >> label;
                if (label == "-") label.clear();
                g.addVertex(id, Point2D(x, y), label);
                std::cout << "Вершина добавлена.\n";
            } else if (cmd == 2) {
                int id = 0;
                if (!readValue("ID вершины: ", id)) continue;
                g.removeVertex(id);
                std::cout << "Вершина удалена.\n";
            } else if (cmd == 3 || cmd == 4) {
                int u = 0, v = 0;
                double w = 0.0;
                if (!readValue("Откуда (ID): ", u)) continue;
                if (!readValue("Куда (ID): ", v)) continue;
                if (!readValue("Вес: ", w)) continue;
                if (cmd == 3) {
                    g.addEdge(u, v, w);
                } else {
                    g.addBidirectionalEdge(u, v, w);
                }
                std::cout << "Дуга сохранена.\n";
            } else if (cmd == 5) {
                int u = 0, v = 0;
                if (!readValue("Откуда (ID): ", u)) continue;
                if (!readValue("Куда (ID): ", v)) continue;
                bool removed = g.removeEdge(u, v);
                std::cout << (removed ? "Дуга удалена.\n" : "Дуга не найдена.\n");
            } else if (cmd == 6) {
                printGraphInfo(g);
            } else if (cmd == 7) {
                g.clear();
                std::cout << "Граф очищен.\n";
            }
        } catch (const std::exception& ex) {
            std::cout << "Ошибка: " << ex.what() << "\n";
        }
    }
}

void generateGraphMenu(DirectedGraph<int, double>& g, int& start, int& goal) {
    std::cout << "\n-- Генератор графов --\n"
              << "1. Городская сетка (Grid)\n"
              << "2. Случайный геометрический граф\n"
              << "3. Кластерная сеть (города и магистрали)\n"
              << "4. Пресет: Демо навигация\n"
              << "5. Пресет: Грузовая логистика (Widest Path)\n"
              << "6. Пресет: Скидки (отрицательные веса)\n"
              << "7. Пресет: Отрицательный цикл\n";
    int cmd = 0;
    if (!readValue("Выбор: ", cmd)) return;

    try {
        if (cmd == 1) {
            GridParams gp;
            if (!readValue("Строк: ", gp.rows)) return;
            if (!readValue("Столбцов: ", gp.cols)) return;
            if (!readValue("Доля препятствий [0..0.9]: ", gp.obstacleProb)) return;
            if (!readValue("Seed: ", gp.seed)) return;
            g = GraphGenerator::generateGrid<double>(gp);
        } else if (cmd == 2) {
            RandomGeoParams rp;
            if (!readValue("Число вершин: ", rp.vertexCount)) return;
            if (!readValue("Макс. соседей: ", rp.maxNeighbors)) return;
            if (!readValue("Seed: ", rp.seed)) return;
            g = GraphGenerator::generateRandomGeometric<double>(rp);
        } else if (cmd == 3) {
            ClusteredParams cp;
            if (!readValue("Число кластеров: ", cp.clusterCount)) return;
            if (!readValue("Узлов в кластере: ", cp.nodesPerCluster)) return;
            if (!readValue("Seed: ", cp.seed)) return;
            g = GraphGenerator::generateClustered<double>(cp);
        } else if (cmd == 4) {
            g = RoadNetwork::createDemoNavigationMap();
        } else if (cmd == 5) {
            g = RoadNetwork::createDemoCargoMap();
        } else if (cmd == 6) {
            g = RoadNetwork::createDemoSubsidyMap(false);
        } else if (cmd == 7) {
            g = RoadNetwork::createDemoSubsidyMap(true);
        } else {
            return;
        }
        RoadNetwork::pickCornerEndpoints(g, start, goal);
        std::cout << "Граф готов. Вершин: " << g.getVertexCount()
                  << ", дуг: " << g.getEdgeCount()
                  << " (рекомендуемые старт=" << start << ", финиш=" << goal << ").\n";
    } catch (const std::exception& ex) {
        std::cout << "Ошибка генерации: " << ex.what() << "\n";
    }
}

}

void runConsoleUI() {
    DirectedGraph<int, double> graph = RoadNetwork::createDemoNavigationMap();
    int start = 0;
    int goal = 6;
    RoadNetwork::pickCornerEndpoints(graph, start, goal);

    while (true) {
        std::cout << "\n=== ЛР-3: Графовые алгоритмы (консоль) ===\n"
                  << "Текущий граф: V=" << graph.getVertexCount()
                  << ", E=" << graph.getEdgeCount()
                  << " | старт=" << start << ", финиш=" << goal << "\n"
                  << "1. Показать граф\n"
                  << "2. Редактировать граф вручную\n"
                  << "3. Сгенерировать граф / выбрать пресет\n"
                  << "4. Задать старт и финиш\n"
                  << "5. Запустить алгоритм поиска\n"
                  << "6. Сравнить все алгоритмы на текущем графе\n"
                  << "7. Запустить модульные тесты\n"
                  << "8. Запустить бенчмарки и выгрузить CSV\n"
                  << "0. Выход\n";

        int cmd = -1;
        if (!readValue("Выбор: ", cmd)) continue;
        if (cmd == 0) break;

        if (cmd == 1) {
            printGraphInfo(graph);
        } else if (cmd == 2) {
            editGraphMenu(graph);
        } else if (cmd == 3) {
            generateGraphMenu(graph, start, goal);
        } else if (cmd == 4) {
            readValue("Старт (ID): ", start);
            readValue("Финиш (ID): ", goal);
        } else if (cmd == 5) {
            std::cout << "1. Дейкстра  2. Беллман-Форд  3. A*  4. Макс. пропускная способность\n";
            int a = 0;
            if (!readValue("Алгоритм: ", a)) continue;
            RouteAlgorithm algo = RouteAlgorithm::Dijkstra;
            if (a == 1) algo = RouteAlgorithm::Dijkstra;
            else if (a == 2) algo = RouteAlgorithm::BellmanFord;
            else if (a == 3) algo = RouteAlgorithm::AStar;
            else if (a == 4) algo = RouteAlgorithm::WidestPath;
            else continue;

            try {
                auto res = RoadNetwork::runAlgorithm(graph, algo, start, goal);
                printPathResult(algo, res);
            } catch (const std::exception& ex) {
                std::cout << "Ошибка выполнения: " << ex.what() << "\n";
            }
        } else if (cmd == 6) {
            bool withBF = (graph.getVertexCount() <= 1500);
            auto rows = compareAlgorithmsOnGraph(graph, start, goal, withBF, 3);
            std::cout << "\n" << std::left << std::setw(14) << "Алгоритм"
                      << std::setw(12) << "Статус"
                      << std::setw(12) << "Вес"
                      << std::setw(12) << "Время (мс)"
                      << std::setw(12) << "Посещено"
                      << "Релаксаций\n";
            for (size_t i = 0; i < rows.size(); ++i) {
                const auto& r = rows[i];
                std::cout << std::left << std::setw(14) << algorithmToName(r.algorithm);
                if (!r.ran) {
                    std::cout << "Ошибка: " << r.error << "\n";
                } else if (r.hasNegativeCycle) {
                    std::cout << "Отриц. цикл (" << std::fixed << std::setprecision(3) << r.timeMs << " мс)\n";
                } else {
                    std::cout << std::setw(12) << (r.found ? "Найден" : "Нет пути")
                              << std::fixed << std::setprecision(2) << std::setw(12) << r.totalWeight
                              << std::setprecision(4) << std::setw(12) << r.timeMs
                              << std::setw(12) << r.visitedCount
                              << r.relaxedEdges << "\n";
                }
            }
        } else if (cmd == 7) {
            runAllTests(true);
        } else if (cmd == 8) {
            runAndExportBenchmarks("data/benchmarks.csv", true, true);
        }
    }
}
