#include "ui/GuiApp.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <d3d11.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>

#include "imgui.h"
#include "imgui_impl_dx11.h"
#include "imgui_impl_win32.h"

#include "app/RoadNetwork.hpp"
#include "core/DynamicArray.hpp"
#include "graph/DirectedGraph.hpp"
#include "graph/GraphGenerator.hpp"
#include "structures/HashDictionary.hpp"
#include "testing/Benchmarks.hpp"
#include "testing/Tests.hpp"

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

namespace {

ID3D11Device* g_pd3dDevice = nullptr;
ID3D11DeviceContext* g_pd3dDeviceContext = nullptr;
IDXGISwapChain* g_pSwapChain = nullptr;
ID3D11RenderTargetView* g_mainRenderTargetView = nullptr;
UINT g_resizeWidth = 0;
UINT g_resizeHeight = 0;

void createRenderTarget() {
    ID3D11Texture2D* pBackBuffer = nullptr;
    if (SUCCEEDED(g_pSwapChain->GetBuffer(0, IID_PPV_ARGS(&pBackBuffer))) && pBackBuffer) {
        g_pd3dDevice->CreateRenderTargetView(pBackBuffer, nullptr, &g_mainRenderTargetView);
        pBackBuffer->Release();
    }
}

void cleanupRenderTarget() {
    if (g_mainRenderTargetView) {
        g_mainRenderTargetView->Release();
        g_mainRenderTargetView = nullptr;
    }
}

bool createDeviceD3D(HWND hWnd) {
    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 2;
    sd.BufferDesc.Width = 0;
    sd.BufferDesc.Height = 0;
    sd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sd.BufferDesc.RefreshRate.Numerator = 60;
    sd.BufferDesc.RefreshRate.Denominator = 1;
    sd.Flags = DXGI_SWAP_CHAIN_FLAG_ALLOW_MODE_SWITCH;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = hWnd;
    sd.SampleDesc.Count = 1;
    sd.SampleDesc.Quality = 0;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

    UINT createDeviceFlags = 0;
    D3D_FEATURE_LEVEL featureLevel{};
    const D3D_FEATURE_LEVEL featureLevelArray[2] = {
        D3D_FEATURE_LEVEL_11_0,
        D3D_FEATURE_LEVEL_10_0
    };

    HRESULT res = D3D11CreateDeviceAndSwapChain(
        nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, createDeviceFlags,
        featureLevelArray, 2, D3D11_SDK_VERSION, &sd,
        &g_pSwapChain, &g_pd3dDevice, &featureLevel, &g_pd3dDeviceContext);

    if (res == DXGI_ERROR_UNSUPPORTED) {
        res = D3D11CreateDeviceAndSwapChain(
            nullptr, D3D_DRIVER_TYPE_WARP, nullptr, createDeviceFlags,
            featureLevelArray, 2, D3D11_SDK_VERSION, &sd,
            &g_pSwapChain, &g_pd3dDevice, &featureLevel, &g_pd3dDeviceContext);
    }
    if (res != S_OK) {
        return false;
    }

    createRenderTarget();
    return true;
}

void cleanupDeviceD3D() {
    cleanupRenderTarget();
    if (g_pSwapChain) { g_pSwapChain->Release(); g_pSwapChain = nullptr; }
    if (g_pd3dDeviceContext) { g_pd3dDeviceContext->Release(); g_pd3dDeviceContext = nullptr; }
    if (g_pd3dDevice) { g_pd3dDevice->Release(); g_pd3dDevice = nullptr; }
}

LRESULT WINAPI wndProc(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    if (ImGui_ImplWin32_WndProcHandler(hWnd, msg, wParam, lParam)) {
        return true;
    }

    switch (msg) {
        case WM_SIZE:
            if (wParam == SIZE_MINIMIZED) {
                return 0;
            }
            g_resizeWidth = static_cast<UINT>(LOWORD(lParam));
            g_resizeHeight = static_cast<UINT>(HIWORD(lParam));
            return 0;
        case WM_SYSCOMMAND:
            if ((wParam & 0xfff0) == SC_KEYMENU) {
                return 0;
            }
            break;
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        default:
            break;
    }
    return DefWindowProcA(hWnd, msg, wParam, lParam);
}

struct AppState {
    DirectedGraph<int, double> graph;
    int startVertex = 0;
    int goalVertex = 6;
    int selectedAlgoIdx = 0; // 0=Dijkstra, 1=Bellman-Ford, 2=A*, 3=WidestPath

    bool hasResult = false;
    RouteAlgorithm lastAlgo = RouteAlgorithm::Dijkstra;
    PathResult<int, double> lastResult;
    DynamicArray<AlgorithmComparisonRow> comparisonRows;

    // пошаговая визуализация посещённых вершин
    int visibleVisitedSteps = 0;
    bool animateSteps = false;
    float animAccumulator = 0.0f;
    float animSpeed = 40.0f;
    bool showEdgeWeights = true;
    bool showVertexLabels = true;

    // параметры генератора
    int selectedTopoIdx = 0; // 0=Grid, 1=RandomGeo, 2=Clustered
    int gridRows = 16;
    int gridCols = 22;
    float gridObstacle = 0.16f;
    float gridOneWay = 0.12f;
    bool gridDiagonals = false;

    int geoVertices = 180;
    int geoMaxNeighbors = 7;
    float geoOneWay = 0.15f;

    int clusterCount = 5;
    int clusterNodes = 25;
    int clusterHighways = 2;

    float genNoise = 0.25f;
    int genSeed = 42;

    // поля ручного редактирования
    int addVertId = 7;
    float addVertX = 450.0f;
    float addVertY = 250.0f;
    char addVertLabel[32] = "Node";
    int removeVertId = 0;

    int edgeFrom = 0;
    int edgeTo = 1;
    float edgeWeight = 10.0f;
    bool edgeBidirectional = false;

    std::string statusMessage = "Готово. ЛКМ по узлу: Старт, ПКМ: Финиш, Shift+ЛКМ: добавить узел.";
    bool statusIsError = false;

    void resetResults() {
        hasResult = false;
        lastResult = PathResult<int, double>();
        comparisonRows.clear();
        visibleVisitedSteps = 0;
        animateSteps = false;
    }

    int findNextFreeId() const {
        int id = 0;
        while (graph.containsVertex(id)) {
            ++id;
        }
        return id;
    }

    RouteAlgorithm currentAlgo() const {
        switch (selectedAlgoIdx) {
            case 0: return RouteAlgorithm::Dijkstra;
            case 1: return RouteAlgorithm::BellmanFord;
            case 2: return RouteAlgorithm::AStar;
            case 3: return RouteAlgorithm::WidestPath;
            default: return RouteAlgorithm::Dijkstra;
        }
    }

    void loadGraph(DirectedGraph<int, double>&& newGraph, const std::string& msg) {
        graph = std::move(newGraph);
        resetResults();
        RoadNetwork::pickCornerEndpoints(graph, startVertex, goalVertex);
        addVertId = findNextFreeId();
        showEdgeWeights = (graph.getVertexCount() <= 40);
        showVertexLabels = (graph.getVertexCount() <= 60);
        statusMessage = msg;
        statusIsError = false;
    }

    void runCurrentAlgo() {
        try {
            RouteAlgorithm algo = currentAlgo();
            lastResult = RoadNetwork::runAlgorithm(graph, algo, startVertex, goalVertex);
            lastAlgo = algo;
            hasResult = true;
            visibleVisitedSteps = static_cast<int>(lastResult.visitedOrder.size());
            animateSteps = false;

            if (lastResult.hasNegativeCycle) {
                statusMessage = "Обнаружен достижимый цикл отрицательного веса.";
                statusIsError = true;
            } else if (!lastResult.found) {
                statusMessage = "Путь между выбранными вершинами не найден.";
                statusIsError = false;
            } else {
                statusMessage = std::string(algorithmToName(algo)) + ": путь найден.";
                statusIsError = false;
            }
        } catch (const std::exception& ex) {
            hasResult = false;
            statusMessage = std::string("Ошибка: ") + ex.what();
            statusIsError = true;
        }
    }

    void runComparison() {
        if (!graph.containsVertex(startVertex) || !graph.containsVertex(goalVertex)) {
            statusMessage = "Ошибка: старт или финиш отсутствуют в графе.";
            statusIsError = true;
            return;
        }
        bool includeBF = (graph.getVertexCount() <= 1500);
        comparisonRows = compareAlgorithmsOnGraph(graph, startVertex, goalVertex, includeBF, 3);
        statusMessage = includeBF
            ? "Сравнение всех 4 алгоритмов выполнено."
            : "Сравнение выполнено (Беллман-Форд пропущен для V > 1500).";
        statusIsError = false;
    }
};

void drawArrowLine(ImDrawList* dl,
                   ImVec2 p1,
                   ImVec2 p2,
                   ImU32 color,
                   float thickness,
                   float nodeRadius,
                   bool drawHead) {
    float dx = p2.x - p1.x;
    float dy = p2.y - p1.y;
    float len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-3f) {
        return;
    }
    float ux = dx / len;
    float uy = dy / len;

    float trimStart = std::min(nodeRadius, len * 0.4f);
    float trimEnd = std::min(nodeRadius + 2.0f, len * 0.45f);
    ImVec2 a(p1.x + ux * trimStart, p1.y + uy * trimStart);
    ImVec2 b(p2.x - ux * trimEnd, p2.y - uy * trimEnd);

    dl->AddLine(a, b, color, thickness);

    if (drawHead && len > nodeRadius * 2.4f) {
        float headLen = std::clamp(thickness * 4.0f, 6.0f, 12.0f);
        float headWidth = headLen * 0.48f;
        ImVec2 tip = b;
        ImVec2 base(tip.x - ux * headLen, tip.y - uy * headLen);
        ImVec2 perp(-uy * headWidth, ux * headWidth);
        ImVec2 left(base.x + perp.x, base.y + perp.y);
        ImVec2 right(base.x - perp.x, base.y - perp.y);
        dl->AddTriangleFilled(tip, left, right, color);
    }
}

void drawGraphCanvas(AppState& st, ImVec2 canvasSize) {
    ImVec2 canvasPos = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();

    dl->AddRectFilled(canvasPos,
                      ImVec2(canvasPos.x + canvasSize.x, canvasPos.y + canvasSize.y),
                      IM_COL32(22, 25, 32, 255), 4.0f);
    dl->AddRect(canvasPos,
                ImVec2(canvasPos.x + canvasSize.x, canvasPos.y + canvasSize.y),
                IM_COL32(60, 68, 84, 255), 4.0f);

    ImGui::InvisibleButton("graph_canvas", canvasSize,
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
    bool isHovered = ImGui::IsItemHovered();

    DynamicArray<int> verts = st.graph.getVertices();
    if (verts.empty()) {
        ImVec2 center(canvasPos.x + canvasSize.x * 0.5f - 90.0f,
                      canvasPos.y + canvasSize.y * 0.5f - 8.0f);
        dl->AddText(center, IM_COL32(150, 160, 175, 255), "Граф пуст. Сгенерируйте или добавьте узлы.");

        if (isHovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && ImGui::GetIO().KeyShift) {
            ImVec2 mp = ImGui::GetIO().MousePos;
            double wx = static_cast<double>(mp.x - canvasPos.x);
            double wy = static_cast<double>(mp.y - canvasPos.y);
            int id = st.findNextFreeId();
            st.graph.addVertex(id, Point2D(wx, wy), "N" + std::to_string(id));
            st.startVertex = id;
            st.goalVertex = id;
            st.addVertId = st.findNextFreeId();
        }
        return;
    }

    // вычисление границ координат для вписывания в холст
    double minX = std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double maxY = std::numeric_limits<double>::lowest();

    for (size_t i = 0; i < verts.size(); ++i) {
        Point2D p = st.graph.getCoords(verts[i]);
        if (p.x < minX) minX = p.x;
        if (p.y < minY) minY = p.y;
        if (p.x > maxX) maxX = p.x;
        if (p.y > maxY) maxY = p.y;
    }

    double pad = 38.0;
    double spanX = std::max(1.0, maxX - minX);
    double spanY = std::max(1.0, maxY - minY);
    double availW = std::max(20.0, static_cast<double>(canvasSize.x) - 2.0 * pad);
    double availH = std::max(20.0, static_cast<double>(canvasSize.y) - 2.0 * pad);
    double scale = std::min(availW / spanX, availH / spanY);

    double offsetX = canvasPos.x + pad + (availW - spanX * scale) * 0.5;
    double offsetY = canvasPos.y + pad + (availH - spanY * scale) * 0.5;

    auto toScreen = [&](Point2D p) -> ImVec2 {
        return ImVec2(static_cast<float>(offsetX + (p.x - minX) * scale),
                      static_cast<float>(offsetY + (p.y - minY) * scale));
    };

    auto toWorld = [&](ImVec2 sp) -> Point2D {
        return Point2D(minX + (static_cast<double>(sp.x) - offsetX) / scale,
                       minY + (static_cast<double>(sp.y) - offsetY) / scale);
    };

    size_t vCount = verts.size();
    float nodeRadius = 11.0f;
    if (vCount > 40) nodeRadius = 7.0f;
    if (vCount > 150) nodeRadius = 5.0f;
    if (vCount > 500) nodeRadius = 3.5f;

    // индексируем посещённые вершины и вершины пути
    HashDictionary<int, bool> visitedSet;
    int lastVisitedVertex = -1;
    if (st.hasResult && st.visibleVisitedSteps > 0) {
        size_t limit = std::min(static_cast<size_t>(st.visibleVisitedSteps),
                                st.lastResult.visitedOrder.size());
        for (size_t i = 0; i < limit; ++i) {
            int vid = st.lastResult.visitedOrder[i];
            visitedSet.add(vid, true);
            lastVisitedVertex = vid;
        }
    }

    HashDictionary<int, bool> pathVertSet;
    if (st.hasResult && st.lastResult.found) {
        for (size_t i = 0; i < st.lastResult.path.size(); ++i) {
            pathVertSet.add(st.lastResult.path[i], true);
        }
    }

    dl->PushClipRect(canvasPos,
                     ImVec2(canvasPos.x + canvasSize.x, canvasPos.y + canvasSize.y),
                     true);

    // рисуем все рёбра
    bool drawArrows = (vCount <= 250);
    auto allEdges = st.graph.getAllEdges();
    for (size_t i = 0; i < allEdges.size(); ++i) {
        const auto& e = allEdges[i];
        ImVec2 p1 = toScreen(st.graph.getCoords(e.from));
        ImVec2 p2 = toScreen(st.graph.getCoords(e.to));

        // если ребро двустороннее, чуть сдвигаем линию вправо от направления
        if (st.graph.hasEdge(e.to, e.from) && vCount <= 80) {
            float dx = p2.x - p1.x;
            float dy = p2.y - p1.y;
            float len = std::sqrt(dx * dx + dy * dy);
            if (len > 1.0f) {
                float ox = -dy / len * 3.0f;
                float oy = dx / len * 3.0f;
                p1.x += ox; p1.y += oy;
                p2.x += ox; p2.y += oy;
            }
        }

        ImU32 edgeCol = (e.weight < 0.0)
            ? IM_COL32(225, 95, 130, 210)
            : IM_COL32(95, 110, 135, vCount > 400 ? 110 : 175);
        drawArrowLine(dl, p1, p2, edgeCol, vCount > 300 ? 1.0f : 1.5f, nodeRadius, drawArrows);

        if (st.showEdgeWeights && vCount <= 50) {
            ImVec2 mid((p1.x + p2.x) * 0.5f, (p1.y + p2.y) * 0.5f);
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%.1f", e.weight);
            dl->AddText(ImVec2(mid.x + 3.0f, mid.y - 8.0f), IM_COL32(210, 215, 225, 220), buf);
        }
    }

    // рисуем итоговый маршрут поверх
    if (st.hasResult && st.lastResult.found && st.lastResult.path.size() >= 2) {
        ImU32 pathCol = (st.lastAlgo == RouteAlgorithm::WidestPath)
            ? IM_COL32(255, 175, 45, 255)
            : IM_COL32(55, 230, 135, 255);
        for (size_t i = 0; i + 1 < st.lastResult.path.size(); ++i) {
            ImVec2 p1 = toScreen(st.graph.getCoords(st.lastResult.path[i]));
            ImVec2 p2 = toScreen(st.graph.getCoords(st.lastResult.path[i + 1]));
            drawArrowLine(dl, p1, p2, pathCol, vCount > 300 ? 2.5f : 3.5f, nodeRadius, vCount <= 400);
        }
    }

    // поиск вершины под курсором
    int hoveredVertex = -1;
    if (isHovered) {
        ImVec2 mp = ImGui::GetIO().MousePos;
        float bestDistSq = std::max(14.0f, nodeRadius + 6.0f);
        bestDistSq *= bestDistSq;
        for (size_t i = 0; i < verts.size(); ++i) {
            ImVec2 sp = toScreen(st.graph.getCoords(verts[i]));
            float dx = sp.x - mp.x;
            float dy = sp.y - mp.y;
            float d2 = dx * dx + dy * dy;
            if (d2 < bestDistSq) {
                bestDistSq = d2;
                hoveredVertex = verts[i];
            }
        }
    }

    // рисуем вершины
    for (size_t i = 0; i < verts.size(); ++i) {
        int id = verts[i];
        ImVec2 sp = toScreen(st.graph.getCoords(id));

        ImU32 fillCol = IM_COL32(75, 92, 122, 255);
        if (visitedSet.containsKey(id)) {
            fillCol = IM_COL32(60, 165, 235, 255);
        }
        if (pathVertSet.containsKey(id)) {
            fillCol = (st.lastAlgo == RouteAlgorithm::WidestPath)
                ? IM_COL32(255, 180, 50, 255)
                : IM_COL32(65, 225, 135, 255);
        }
        if (id == lastVisitedVertex && st.visibleVisitedSteps < static_cast<int>(st.lastResult.visitedOrder.size())) {
            fillCol = IM_COL32(255, 235, 80, 255);
        }
        if (id == st.startVertex) {
            fillCol = IM_COL32(40, 210, 95, 255);
        } else if (id == st.goalVertex) {
            fillCol = IM_COL32(235, 70, 75, 255);
        }

        float r = (id == st.startVertex || id == st.goalVertex) ? nodeRadius + 2.5f : nodeRadius;
        dl->AddCircleFilled(sp, r, fillCol);
        if (vCount <= 250 || id == st.startVertex || id == st.goalVertex || id == hoveredVertex) {
            ImU32 borderCol = (id == hoveredVertex)
                ? IM_COL32(255, 255, 255, 255)
                : IM_COL32(20, 22, 28, 220);
            dl->AddCircle(sp, r, borderCol, 0, id == hoveredVertex ? 2.2f : 1.2f);
        }

        if (st.showVertexLabels && vCount <= 80) {
            const std::string& lbl = st.graph.getLabel(id);
            std::string text = lbl.empty() ? std::to_string(id) : (std::to_string(id) + ":" + lbl);
            dl->AddText(ImVec2(sp.x + r + 3.0f, sp.y - 7.0f), IM_COL32(235, 240, 248, 240), text.c_str());
        }
    }

    dl->PopClipRect();

    // обработка кликов по холсту
    if (isHovered) {
        if (hoveredVertex >= 0) {
            Point2D p = st.graph.getCoords(hoveredVertex);
            const auto& lbl = st.graph.getLabel(hoveredVertex);
            size_t outDeg = st.graph.getOutgoingEdges(hoveredVertex).size();
            ImGui::BeginTooltip();
            ImGui::Text("Узел #%d %s", hoveredVertex, lbl.empty() ? "" : lbl.c_str());
            ImGui::Text("Координаты: (%.1f, %.1f)", p.x, p.y);
            ImGui::Text("Исходящих дуг: %zu", outDeg);
            ImGui::TextDisabled("ЛКМ: Старт | ПКМ: Финиш");
            ImGui::EndTooltip();

            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !ImGui::GetIO().KeyShift) {
                st.startVertex = hoveredVertex;
                st.resetResults();
            }
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
                st.goalVertex = hoveredVertex;
                st.resetResults();
            }
        } else if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && ImGui::GetIO().KeyShift) {
            Point2D wp = toWorld(ImGui::GetIO().MousePos);
            int id = st.findNextFreeId();
            st.graph.addVertex(id, wp, "N" + std::to_string(id));
            st.addVertId = st.findNextFreeId();
            st.resetResults();
            st.statusMessage = "Добавлена вершина #" + std::to_string(id);
            st.statusIsError = false;
        }
    }
}

void drawLeftPanel(AppState& st) {
    ImGui::Text("Граф: V = %zu, E = %zu", st.graph.getVertexCount(), st.graph.getEdgeCount());
    ImGui::Separator();

    // пресеты
    if (ImGui::CollapsingHeader("Готовые пресеты", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (ImGui::Button("Демо: Навигация", ImVec2(-1.0f, 0.0f))) {
            st.loadGraph(RoadNetwork::createDemoNavigationMap(), "Загружен пресет: Навигация.");
        }
        if (ImGui::Button("Демо: Грузовая логистика", ImVec2(-1.0f, 0.0f))) {
            st.loadGraph(RoadNetwork::createDemoCargoMap(), "Загружен пресет: Грузовая логистика.");
            st.selectedAlgoIdx = 3;
        }
        if (ImGui::Button("Демо: Скидки (отриц. веса)", ImVec2(-1.0f, 0.0f))) {
            st.loadGraph(RoadNetwork::createDemoSubsidyMap(false), "Загружен пресет с отрицательными весами.");
            st.selectedAlgoIdx = 1;
        }
        if (ImGui::Button("Демо: Отрицательный цикл", ImVec2(-1.0f, 0.0f))) {
            st.loadGraph(RoadNetwork::createDemoSubsidyMap(true), "Загружен пресет с отрицательным циклом.");
            st.selectedAlgoIdx = 1;
        }
    }

    // генератор графов
    if (ImGui::CollapsingHeader("Генератор топологий (M-3.1)", ImGuiTreeNodeFlags_DefaultOpen)) {
        const char* topos[] = {"Городская сетка (Grid)", "Случайный геометрический", "Кластерная сеть"};
        ImGui::Combo("Топология", &st.selectedTopoIdx, topos, 3);

        if (st.selectedTopoIdx == 0) {
            ImGui::SliderInt("Строк", &st.gridRows, 4, 60);
            ImGui::SliderInt("Столбцов", &st.gridCols, 4, 60);
            ImGui::SliderFloat("Препятствия", &st.gridObstacle, 0.0f, 0.45f, "%.2f");
            ImGui::SliderFloat("Односторонние", &st.gridOneWay, 0.0f, 0.5f, "%.2f");
            ImGui::Checkbox("Диагональные дороги", &st.gridDiagonals);
        } else if (st.selectedTopoIdx == 1) {
            ImGui::SliderInt("Вершин", &st.geoVertices, 15, 2000);
            ImGui::SliderInt("Макс. соседей", &st.geoMaxNeighbors, 3, 14);
            ImGui::SliderFloat("Односторонние", &st.geoOneWay, 0.0f, 0.5f, "%.2f");
        } else {
            ImGui::SliderInt("Кластеров", &st.clusterCount, 2, 16);
            ImGui::SliderInt("Узлов в кластере", &st.clusterNodes, 5, 100);
            ImGui::SliderInt("Магистралей", &st.clusterHighways, 1, 5);
        }

        ImGui::SliderFloat("Шум весов", &st.genNoise, 0.0f, 1.0f, "%.2f");
        ImGui::InputInt("Seed", &st.genSeed);

        if (ImGui::Button("Сгенерировать граф", ImVec2(-1.0f, 0.0f))) {
            try {
                uint32_t seed = static_cast<uint32_t>(std::max(0, st.genSeed));
                if (st.selectedTopoIdx == 0) {
                    GridParams gp;
                    gp.rows = static_cast<size_t>(st.gridRows);
                    gp.cols = static_cast<size_t>(st.gridCols);
                    gp.obstacleProb = st.gridObstacle;
                    gp.oneWayProb = st.gridOneWay;
                    gp.weightNoise = st.genNoise;
                    gp.allowDiagonals = st.gridDiagonals;
                    gp.seed = seed;
                    st.loadGraph(GraphGenerator::generateGrid<double>(gp), "Сгенерирована городская сетка.");
                } else if (st.selectedTopoIdx == 1) {
                    RandomGeoParams rp;
                    rp.vertexCount = static_cast<size_t>(st.geoVertices);
                    rp.maxNeighbors = static_cast<size_t>(st.geoMaxNeighbors);
                    rp.oneWayProb = st.geoOneWay;
                    rp.weightNoise = st.genNoise;
                    rp.seed = seed;
                    st.loadGraph(GraphGenerator::generateRandomGeometric<double>(rp),
                                 "Сгенерирован случайный геометрический граф.");
                } else {
                    ClusteredParams cp;
                    cp.clusterCount = static_cast<size_t>(st.clusterCount);
                    cp.nodesPerCluster = static_cast<size_t>(st.clusterNodes);
                    cp.highwaysPerCluster = static_cast<size_t>(st.clusterHighways);
                    cp.weightNoise = st.genNoise;
                    cp.seed = seed;
                    st.loadGraph(GraphGenerator::generateClustered<double>(cp),
                                 "Сгенерирована кластерная сеть.");
                }
            } catch (const std::exception& ex) {
                st.statusMessage = std::string("Ошибка генерации: ") + ex.what();
                st.statusIsError = true;
            }
        }
    }

    // поиск и пошаговая визуализация
    if (ImGui::CollapsingHeader("Алгоритмы поиска", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::InputInt("Старт (ID)", &st.startVertex);
        ImGui::InputInt("Финиш (ID)", &st.goalVertex);
        if (ImGui::Button("Выбрать крайние точки", ImVec2(-1.0f, 0.0f))) {
            RoadNetwork::pickCornerEndpoints(st.graph, st.startVertex, st.goalVertex);
            st.resetResults();
        }

        const char* algos[] = {
            "Дейкстра (кратчайший путь)",
            "Беллман-Форд (отриц. веса/циклы)",
            "A* (по координатам)",
            "Макс. пропускная способность"
        };
        ImGui::Combo("Алгоритм", &st.selectedAlgoIdx, algos, 4);

        if (ImGui::Button("Запустить", ImVec2(160.0f, 0.0f))) {
            st.runCurrentAlgo();
        }
        ImGui::SameLine();
        if (ImGui::Button("Сравнить все", ImVec2(-1.0f, 0.0f))) {
            st.runComparison();
        }

        if (st.hasResult && !st.lastResult.visitedOrder.empty()) {
            int maxStep = static_cast<int>(st.lastResult.visitedOrder.size());
            ImGui::SliderInt("Шаги обхода", &st.visibleVisitedSteps, 0, maxStep);
            if (ImGui::Button(st.animateSteps ? "Пауза" : "Анимация обхода", ImVec2(160.0f, 0.0f))) {
                if (!st.animateSteps && st.visibleVisitedSteps >= maxStep) {
                    st.visibleVisitedSteps = 0;
                }
                st.animateSteps = !st.animateSteps;
            }
            ImGui::SameLine();
            if (ImGui::Button("Показать все", ImVec2(-1.0f, 0.0f))) {
                st.animateSteps = false;
                st.visibleVisitedSteps = maxStep;
            }
            ImGui::SliderFloat("Скорость", &st.animSpeed, 5.0f, 300.0f, "%.0f узл/с");
        }

        ImGui::Checkbox("Подписи весов", &st.showEdgeWeights);
        ImGui::SameLine();
        ImGui::Checkbox("Подписи узлов", &st.showVertexLabels);
    }

    // ручное редактирование
    if (ImGui::CollapsingHeader("Ручное редактирование")) {
        ImGui::InputInt("ID узла", &st.addVertId);
        ImGui::InputFloat("X", &st.addVertX);
        ImGui::InputFloat("Y", &st.addVertY);
        ImGui::InputText("Метка", st.addVertLabel, sizeof(st.addVertLabel));
        if (ImGui::Button("Добавить узел", ImVec2(-1.0f, 0.0f))) {
            try {
                st.graph.addVertex(st.addVertId, Point2D(st.addVertX, st.addVertY), st.addVertLabel);
                st.addVertId = st.findNextFreeId();
                st.resetResults();
                st.statusMessage = "Узел добавлен.";
                st.statusIsError = false;
            } catch (const std::exception& ex) {
                st.statusMessage = std::string("Ошибка: ") + ex.what();
                st.statusIsError = true;
            }
        }

        ImGui::Separator();
        ImGui::InputInt("Удалить ID", &st.removeVertId);
        if (ImGui::Button("Удалить узел", ImVec2(-1.0f, 0.0f))) {
            try {
                st.graph.removeVertex(st.removeVertId);
                st.resetResults();
                st.statusMessage = "Узел удалён.";
                st.statusIsError = false;
            } catch (const std::exception& ex) {
                st.statusMessage = std::string("Ошибка: ") + ex.what();
                st.statusIsError = true;
            }
        }

        ImGui::Separator();
        ImGui::InputInt("Из ID", &st.edgeFrom);
        ImGui::InputInt("В ID", &st.edgeTo);
        ImGui::InputFloat("Вес дуги", &st.edgeWeight);
        ImGui::Checkbox("Двусторонняя дорога", &st.edgeBidirectional);
        if (ImGui::Button("Добавить дугу", ImVec2(160.0f, 0.0f))) {
            try {
                if (st.edgeBidirectional) {
                    st.graph.addBidirectionalEdge(st.edgeFrom, st.edgeTo, st.edgeWeight);
                } else {
                    st.graph.addEdge(st.edgeFrom, st.edgeTo, st.edgeWeight);
                }
                st.resetResults();
                st.statusMessage = "Дуга добавлена/обновлена.";
                st.statusIsError = false;
            } catch (const std::exception& ex) {
                st.statusMessage = std::string("Ошибка: ") + ex.what();
                st.statusIsError = true;
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Удалить дугу", ImVec2(-1.0f, 0.0f))) {
            try {
                bool ok = st.graph.removeEdge(st.edgeFrom, st.edgeTo);
                st.resetResults();
                st.statusMessage = ok ? "Дуга удалена." : "Дуга не найдена.";
                st.statusIsError = !ok;
            } catch (const std::exception& ex) {
                st.statusMessage = std::string("Ошибка: ") + ex.what();
                st.statusIsError = true;
            }
        }

        ImGui::Separator();
        if (ImGui::Button("Очистить граф", ImVec2(-1.0f, 0.0f))) {
            st.graph.clear();
            st.resetResults();
            st.addVertId = 0;
            st.statusMessage = "Граф очищен.";
            st.statusIsError = false;
        }
    }

    // тесты и бенчмарки
    if (ImGui::CollapsingHeader("Тесты и бенчмарки")) {
        if (ImGui::Button("Запустить автотесты", ImVec2(-1.0f, 0.0f))) {
            TestSummary sum = runAllTests(false);
            st.statusMessage = "Тесты: " + std::to_string(sum.passed) + " пройдено, " +
                               std::to_string(sum.failed) + " провалено.";
            st.statusIsError = (sum.failed > 0);
        }
        if (ImGui::Button("Бенчмарки -> data/benchmarks.csv", ImVec2(-1.0f, 0.0f))) {
            bool ok = runAndExportBenchmarks("data/benchmarks.csv", false, true);
            st.statusMessage = ok
                ? "Бенчмарки сохранены в data/benchmarks.csv (запустите make plot)."
                : "Не удалось сохранить data/benchmarks.csv.";
            st.statusIsError = !ok;
        }
    }
}

void drawBottomPanel(const AppState& st) {
    if (ImGui::BeginTabBar("ResultsTabs")) {
        if (ImGui::BeginTabItem("Результат запуска")) {
            if (!st.hasResult) {
                ImGui::TextDisabled("Алгоритм ещё не запускался.");
            } else {
                const auto& r = st.lastResult;
                ImGui::Text("Алгоритм: %s | Время: %.4f мс | Просмотрено: %zu | Релаксаций: %zu",
                            algorithmToName(st.lastAlgo), r.elapsedMs, r.visitedCount, r.relaxedEdges);
                if (r.hasNegativeCycle) {
                    ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.35f, 1.0f),
                                       "Обнаружен достижимый цикл отрицательного веса.");
                } else if (!r.found) {
                    ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f), "Путь не найден.");
                } else {
                    const char* metricName = (st.lastAlgo == RouteAlgorithm::WidestPath)
                        ? "Макс. пропускная способность"
                        : "Длина / стоимость пути";
                    ImGui::Text("%s: %.3f (узлов в пути: %zu)",
                                metricName, r.totalWeight, r.path.size());

                    std::string pathStr;
                    size_t limit = std::min<size_t>(r.path.size(), 40);
                    for (size_t i = 0; i < limit; ++i) {
                        if (i > 0) pathStr += " -> ";
                        pathStr += std::to_string(r.path[i]);
                    }
                    if (r.path.size() > limit) {
                        pathStr += " -> ...";
                    }
                    ImGui::TextWrapped("Маршрут: %s", pathStr.c_str());
                }
            }
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Сравнение алгоритмов")) {
            if (st.comparisonRows.empty()) {
                ImGui::TextDisabled("Нажмите «Сравнить все» для замера алгоритмов на текущем графе.");
            } else if (ImGui::BeginTable("CmpTable", 6,
                                         ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
                ImGui::TableSetupColumn("Алгоритм");
                ImGui::TableSetupColumn("Статус");
                ImGui::TableSetupColumn("Вес");
                ImGui::TableSetupColumn("Время (мс)");
                ImGui::TableSetupColumn("Посещено");
                ImGui::TableSetupColumn("Релаксаций");
                ImGui::TableHeadersRow();

                for (size_t i = 0; i < st.comparisonRows.size(); ++i) {
                    const auto& row = st.comparisonRows[i];
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::Text("%s", algorithmToName(row.algorithm));

                    ImGui::TableNextColumn();
                    if (!row.ran) {
                        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "Отклонён");
                    } else if (row.hasNegativeCycle) {
                        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "Отриц. цикл");
                    } else {
                        ImGui::Text("%s", row.found ? "Найден" : "Нет пути");
                    }

                    ImGui::TableNextColumn();
                    if (row.ran && row.found) {
                        ImGui::Text("%.3f", row.totalWeight);
                    } else {
                        ImGui::Text("-");
                    }

                    ImGui::TableNextColumn();
                    if (row.ran) {
                        ImGui::Text("%.4f", row.timeMs);
                    } else {
                        ImGui::Text("-");
                    }

                    ImGui::TableNextColumn();
                    if (row.ran) {
                        ImGui::Text("%zu", row.visitedCount);
                    } else {
                        ImGui::Text("-");
                    }

                    ImGui::TableNextColumn();
                    if (row.ran) {
                        ImGui::Text("%zu", row.relaxedEdges);
                    } else {
                        ImGui::Text("%s", row.error.c_str());
                    }
                }
                ImGui::EndTable();
            }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
}

}

int runGuiApp() {
    WNDCLASSEXA wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_CLASSDC;
    wc.lpfnWndProc = wndProc;
    wc.hInstance = GetModuleHandleA(nullptr);
    wc.lpszClassName = "Lab3GraphWindowClass";
    RegisterClassExA(&wc);

    HWND hwnd = CreateWindowExA(
        0, wc.lpszClassName, "ЛР-3: Навигация и анализ дорожно-транспортной сети",
        WS_OVERLAPPEDWINDOW, 100, 80, 1440, 860,
        nullptr, nullptr, wc.hInstance, nullptr);

    if (!createDeviceD3D(hwnd)) {
        cleanupDeviceD3D();
        UnregisterClassA(wc.lpszClassName, wc.hInstance);
        return 1;
    }

    ShowWindow(hwnd, SW_SHOWDEFAULT);
    UpdateWindow(hwnd);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    // загрузка системного шрифта с кириллицей
    const char* fontCandidates[] = {
        "C:\\Windows\\Fonts\\segoeui.ttf",
        "C:\\Windows\\Fonts\\arial.ttf"
    };
    for (const char* path : fontCandidates) {
        if (std::filesystem::exists(path)) {
            io.Fonts->AddFontFromFileTTF(path, 16.0f, nullptr, io.Fonts->GetGlyphRangesCyrillic());
            break;
        }
    }

    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 4.0f;
    style.FrameRounding = 3.0f;

    ImGui_ImplWin32_Init(hwnd);
    ImGui_ImplDX11_Init(g_pd3dDevice, g_pd3dDeviceContext);

    AppState state;
    state.loadGraph(RoadNetwork::createDemoNavigationMap(),
                    "Готово. ЛКМ по узлу: Старт, ПКМ: Финиш, Shift+ЛКМ: добавить узел.");

    bool done = false;
    while (!done) {
        MSG msg{};
        while (PeekMessageA(&msg, nullptr, 0U, 0U, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
            if (msg.message == WM_QUIT) {
                done = true;
            }
        }
        if (done) {
            break;
        }

        if (g_resizeWidth != 0 && g_resizeHeight != 0) {
            cleanupRenderTarget();
            g_pSwapChain->ResizeBuffers(0, g_resizeWidth, g_resizeHeight, DXGI_FORMAT_UNKNOWN, 0);
            g_resizeWidth = 0;
            g_resizeHeight = 0;
            createRenderTarget();
        }

        // обновление анимации шагов обхода
        if (state.animateSteps && state.hasResult) {
            int maxStep = static_cast<int>(state.lastResult.visitedOrder.size());
            state.animAccumulator += io.DeltaTime * state.animSpeed;
            if (state.animAccumulator >= 1.0f) {
                int delta = static_cast<int>(state.animAccumulator);
                state.animAccumulator -= static_cast<float>(delta);
                state.visibleVisitedSteps = std::min(maxStep, state.visibleVisitedSteps + delta);
                if (state.visibleVisitedSteps >= maxStep) {
                    state.animateSteps = false;
                }
            }
        }

        ImGui_ImplDX11_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();

        ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGuiWindowFlags rootFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                     ImGuiWindowFlags_NoBringToFrontOnFocus;

        ImGui::Begin("MainRoot", nullptr, rootFlags);

        // строка статуса
        ImVec4 statusColor = state.statusIsError
            ? ImVec4(1.0f, 0.4f, 0.4f, 1.0f)
            : ImVec4(0.65f, 0.9f, 0.72f, 1.0f);
        ImGui::TextColored(statusColor, "%s", state.statusMessage.c_str());
        ImGui::Separator();

        float leftWidth = 345.0f;
        ImGui::BeginChild("LeftPanel", ImVec2(leftWidth, 0.0f), true);
        drawLeftPanel(state);
        ImGui::EndChild();

        ImGui::SameLine();

        ImGui::BeginChild("RightPanel", ImVec2(0.0f, 0.0f), false);
        float bottomHeight = 175.0f;
        float canvasHeight = std::max(200.0f, ImGui::GetContentRegionAvail().y - bottomHeight - 8.0f);
        drawGraphCanvas(state, ImVec2(ImGui::GetContentRegionAvail().x, canvasHeight));

        ImGui::Spacing();
        ImGui::BeginChild("BottomPanel", ImVec2(0.0f, 0.0f), true);
        drawBottomPanel(state);
        ImGui::EndChild();
        ImGui::EndChild();

        ImGui::End();

        ImGui::Render();
        const float clearColor[4] = {0.09f, 0.10f, 0.13f, 1.0f};
        g_pd3dDeviceContext->OMSetRenderTargets(1, &g_mainRenderTargetView, nullptr);
        g_pd3dDeviceContext->ClearRenderTargetView(g_mainRenderTargetView, clearColor);
        ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        g_pSwapChain->Present(1, 0);
    }

    ImGui_ImplDX11_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    cleanupDeviceD3D();
    DestroyWindow(hwnd);
    UnregisterClassA(wc.lpszClassName, wc.hInstance);
    return 0;
}
