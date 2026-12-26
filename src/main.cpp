#include <iostream>
#include <string>
#include "testing/Benchmarks.hpp"
#include "testing/Tests.hpp"
#include "ui/GuiApp.hpp"
#include "ui/MenuUI.hpp"

int main(int argc, char* argv[]) {
    if (argc > 1) {
        std::string arg = argv[1];
        if (arg == "--test") {
            auto summary = runAllTests(true);
            return summary.failed == 0 ? 0 : 1;
        }
        if (arg == "--bench") {
            bool ok = runAndExportBenchmarks("data/benchmarks.csv", true, true);
            return ok ? 0 : 1;
        }
        if (arg == "--cli") {
            runConsoleUI();
            return 0;
        }
    }

    return runGuiApp();
}
