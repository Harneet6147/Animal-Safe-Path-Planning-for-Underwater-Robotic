#include "interactive_planner.hpp"
#include <iostream>

int main(int argc, char **argv)
{
    std::cout << R"(
  ╔═══════════════════════════════════════════════════════╗
  ║     🐢 Real-Time Animal-Safe Path Planner 🐋         ║
  ║                                                       ║
  ║         Interactive Underwater Navigation             ║
  ╚═══════════════════════════════════════════════════════╝
)" << "\n";

    // Default grid size: 80x80, 12 pixels per cell = 960x960 window
    int gridWidth = 80;
    int gridHeight = 80;
    int scale = 12;

    if (argc > 1)
    {
        gridWidth = std::atoi(argv[1]);
        gridHeight = (argc > 2) ? std::atoi(argv[2]) : gridWidth;
        scale = (argc > 3) ? std::atoi(argv[3]) : 8;
    }

    std::cout << "Grid size: " << gridWidth << "x" << gridHeight << "\n";
    std::cout << "Display scale: " << scale << " pixels per cell\n";
    std::cout << "Window size: " << (gridWidth * scale) << "x" << (gridHeight * scale) << "\n\n";

    // Create and run interactive planner
    planner::InteractivePlanner planner(gridWidth, gridHeight, scale);
    planner.run();

    std::cout << "\n✓ Session ended. Have a great day! 🌊\n";

    return 0;
}