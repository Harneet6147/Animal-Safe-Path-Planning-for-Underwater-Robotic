#include <iostream>
#include <iomanip>
#include <filesystem>
#include "environment.hpp"
#include "planner.hpp"
#include "visualizer.hpp"

namespace fs = std::filesystem;

void printResult(const std::string &name, const planner::PlannerResult &result)
{
    std::cout << "\n"
              << name << ":\n";
    if (!result.success)
    {
        std::cout << "  ❌ No path found !\n";
        return;
    }
    std::cout << std::fixed << std::setprecision(1);
    std::cout << "  ✓ Path found !\n";
    std::cout << " Length :      " << result.pathLength << " units\n";
    std::cout << " Disturbance : " << result.totalDisturbance << " (lower = gentler)\n";
    std::cout << " Nodes explored : " << result.nodesExplored << "\n ";
}

void runScenario(const std::string &name, planner::Environment &env,
                 const std::string &outputDir, planner::Visualizer &viz)
{
    std::cout << "\n╔════════════════════════════════════════╗\n";
    std::cout << "║ Scenario : " << std::left << std::setw(27) << name << " ║\n ";
    std::cout
        << "╚════════════════════════════════════════╝\n";

    std::cout << "\nEnvironment: " << env.getWidth() << "x" << env.getHeight() << " grid\n";
    std::cout << "Animals: " << env.getAnimals().size() << "\n";
    for (const auto &animal : env.getAnimals())
    {
        std::string sens;
        switch (animal.sensitivity)
        {
        case planner::Sensitivity::LOW:
            sens = "LOW";
            break;
        case planner::Sensitivity::MEDIUM:
            sens = "MEDIUM";
            break;
        case planner::Sensitivity::HIGH:
            sens = "HIGH";
            break;
        case planner::Sensitivity::CRITICAL:
            sens = "CRITICAL";
            break;
        }
        std::cout << "  - " << animal.species << " (" << sens << ")\n";
    }

    planner::AnimalSafePlanner planner(env);

    // Plan both paths
    auto shortestResult = planner.planShortestPath();
    auto safeResult = planner.planSafePath(2.0); // Weight disturbance 2x

    printResult("Shortest Path (ignores animals)", shortestResult);
    printResult("Animal-Safe Path", safeResult);

    // Compare
    if (shortestResult.success && safeResult.success)
    {
        std::cout << "\n📊 Comparison:\n";
        double lengthIncrease = (safeResult.pathLength - shortestResult.pathLength) / shortestResult.pathLength * 100;
        double disturbanceDecrease = (shortestResult.totalDisturbance - safeResult.totalDisturbance) / std::max(shortestResult.totalDisturbance, 0.1) * 100;

        std::cout << "  Path " << (lengthIncrease >= 0 ? "longer" : "shorter")
                  << " by: " << std::abs(lengthIncrease) << "%\n";
        std::cout << "  Disturbance reduced by: " << disturbanceDecrease << "%\n";

        if (disturbanceDecrease > 50)
        {
            std::cout << "  🐢 Much gentler path found! Animals will be happier.\n";
        }
    }

    // Save visualizations
    std::string prefix = outputDir + "/" + name;

    cv::Mat envImg = viz.drawEnvironment(env);
    viz.save(envImg, prefix + "_environment.png");

    cv::Mat compImg = viz.drawComparison(env, shortestResult, safeResult);
    viz.save(compImg, prefix + "_comparison.png");

    cv::Mat safeImg = viz.drawPath(env, safeResult.path, cv::Scalar(0, 255, 0));
    viz.save(safeImg, prefix + "_safe_path.png");

    cv::Mat exploreImg = viz.drawExploration(env, planner.getExploredNodes(), safeResult.path);
    viz.save(exploreImg, prefix + "_exploration.png");

    std::cout << "\n📁 Saved: " << prefix << "_*.png\n";
}

int main(int argc, char **argv)
{
    std::cout << R"(
╔═══════════════════════════════════════════════════════╗
║     🐢 Animal-Safe Underwater Path Planner 🐋         ║
║                                                       ║
║  “Finding paths that don’t disturb marine life”       ║
╚═══════════════════════════════════════════════════════╝
)" << "\n";

    std::string outputDir = (argc > 1) ? argv[1] : "output";
    fs::create_directories(outputDir);

    planner::Visualizer viz(8); // 8 pixels per grid cell

    // Run all scenarios
    auto coralReef = planner::Environment::createCoralReefScenario();
    runScenario("coral_reef", coralReef, outputDir, viz);

    auto openOcean = planner::Environment::createOpenOceanScenario();
    runScenario("open_ocean", openOcean, outputDir, viz);

    auto kelpForest = planner::Environment::createKelpForestScenario();
    runScenario("kelp_forest", kelpForest, outputDir, viz);

    // Summary
    std::cout << R"(

═══════════════════════════════════════════════════════════
SUMMARY
═══════════════════════════════════════════════════════════

This planner demonstrates:

1. SENSITIVITY ZONES
   Different animals have different comfort distances.
   A whale with a calf needs much more space than a moray eel!
1. COST-BASED PLANNING
   Instead of just “shortest path”, we minimize:
   Total Cost = Distance + (Weight × Disturbance)
1. GENTLE ROBOTICS
   Bio-inspired robots should respect wildlife.
   A slightly longer path = much happier animals!

🌊 Application: Underwater robots that can:

- Survey reefs without stressing marine life
- Collect trash while avoiding nesting areas
- Monitor wildlife from respectful distances
- Coexist peacefully with ocean creatures

═══════════════════════════════════════════════════════════
)";

    std::cout << "✓ All scenarios complete! Check " << outputDir << "/ for visualizations.\n\n";

    return 0;
}