#include "interactive_planner.hpp"
#include <iostream>
#include <iomanip>
#include <chrono>

namespace planner
{

    InteractivePlanner::InteractivePlanner(int width, int height, int scale)
        : env_(width, height), viz_(scale), scale_(scale),
          currentMode_(EditMode::NONE), selectedAnimalType_(AnimalType::SEA_TURTLE),
          selectedAnimalIdx_(-1), draggingAnimal_(false), draggingStart_(false),
          draggingGoal_(false), needsReplan_(true), disturbanceWeight_(2.0),
          showShortestPath_(true), showExploration_(false),
          isPanning_(false), panOffsetX_(0), panOffsetY_(0), zoomLevel_(1.0)
    {

        // Set default start and goal
        env_.setStart(width * 0.1, height * 0.5);
        env_.setGoal(width * 0.9, height * 0.5);
    }

    std::pair<double, double> InteractivePlanner::pixelToGrid(int px, int py) const
    {
        // Convert screen pixel to world grid coordinate
        double worldX = px / (scale_ * zoomLevel_) - panOffsetX_ / (scale_ * zoomLevel_);
        double worldY = py / (scale_ * zoomLevel_) - panOffsetY_ / (scale_ * zoomLevel_);
        return {worldX, worldY};
    }
    std::pair<int, int> InteractivePlanner::gridToPixel(double gx, double gy) const
    {
        // Convert world grid coordinate to screen pixel
        double worldLeft = -panOffsetX_ / (scale_ * zoomLevel_);
        double worldTop = -panOffsetY_ / (scale_ * zoomLevel_);

        int px = static_cast<int>((gx - worldLeft) * scale_ * zoomLevel_);
        int py = static_cast<int>((gy - worldTop) * scale_ * zoomLevel_);
        return {px, py};
    }
    Animal InteractivePlanner::createAnimal(AnimalType type, double x, double y)
    {
        switch (type)
        {
        case AnimalType::SEA_TURTLE:
            return Animal(x, y, 1, Sensitivity::HIGH, "Sea Turtle");
        case AnimalType::FISH_SCHOOL:
            return Animal(x, y, 2, Sensitivity::MEDIUM, "Fish School");
        case AnimalType::WHALE:
            return Animal(x, y, 3, Sensitivity::CRITICAL, "Whale");
        case AnimalType::OCTOPUS:
            return Animal(x, y, 1, Sensitivity::MEDIUM, "Octopus");
        case AnimalType::SEA_OTTER:
            return Animal(x, y, 1, Sensitivity::HIGH, "Sea Otter");
        case AnimalType::MORAY_EEL:
            return Animal(x, y, 0.5, Sensitivity::LOW, "Moray Eel");
        default:
            return Animal(x, y, 1, Sensitivity::MEDIUM, "Unknown");
        }
    }

    std::string InteractivePlanner::getAnimalName(AnimalType type)
    {
        return createAnimal(type, 0, 0).species;
    }

    int InteractivePlanner::findAnimalAtPosition(int x, int y)
    {
        auto [gx, gy] = pixelToGrid(x, y);

        const auto &animals = env_.getAnimals();
        for (int i = animals.size() - 1; i >= 0; i--)
        {
            double dx = gx - animals[i].x;
            double dy = gy - animals[i].y;
            double dist = std::sqrt(dx * dx + dy * dy);

            // Check actual animal radius, not the safe zone
            if (dist < animals[i].radius * 3)
            { // 1.5x for easier clicking
                return i;
            }
        }
        return -1;
    }

    void InteractivePlanner::replan()
    {
        AnimalSafePlanner planner(env_);
        planner.setDisturbanceWeight(disturbanceWeight_);

        std::cout << "\n========== PATH PLANNING ==========\n";

        // Plan shortest path
        if (showShortestPath_)
        {
            auto startTime = std::chrono::high_resolution_clock::now();
            shortestPath_ = planner.planShortestPath();
            auto endTime = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);

            if (shortestPath_.success)
            {
                std::cout << "\n✓ SHORTEST PATH (ignores animals):\n";
                std::cout << "  Path Length:      " << std::fixed << std::setprecision(2)
                          << shortestPath_.pathLength << " units\n";
                std::cout << "  Total Disturbance: " << shortestPath_.totalDisturbance << "\n";
                std::cout << "  Nodes Explored:    " << shortestPath_.nodesExplored << "\n";
                std::cout << "  Planning Time:     " << duration.count() << " ms\n";
            }
            else
            {
                std::cout << "\n✗ Shortest path: NOT FOUND\n";
            }
        }

        // Plan safe path
        auto startTime = std::chrono::high_resolution_clock::now();
        currentPath_ = planner.planSafePath(disturbanceWeight_);
        auto endTime = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);

        // If no safe path found with current weight, try reducing it
        if (!currentPath_.success && disturbanceWeight_ > 0.5)
        {
            std::cout << "\n⚠️  No path found at weight " << disturbanceWeight_ << "\n";
            double originalWeight = disturbanceWeight_;
            for (double w = disturbanceWeight_ - 0.5; w >= 0.5; w -= 0.5)
            {
                currentPath_ = planner.planSafePath(w);
                if (currentPath_.success)
                {
                    std::cout << "✓ Found path at reduced weight " << w << "\n";
                    break;
                }
            }
        }

        if (currentPath_.success)
        {
            std::cout << "\n✓ ANIMAL-SAFE PATH (weight=" << disturbanceWeight_ << "):\n";
            std::cout << "  Path Length:      " << std::fixed << std::setprecision(2)
                      << currentPath_.pathLength << " units\n";
            std::cout << "  Total Disturbance: " << currentPath_.totalDisturbance << "\n";
            std::cout << "  Nodes Explored:    " << currentPath_.nodesExplored << "\n";
            std::cout << "  Planning Time:     " << duration.count() << " ms\n";

            // Show comparison if both paths exist
            if (showShortestPath_ && shortestPath_.success)
            {
                std::cout << "\n📊 COMPARISON:\n";

                double lengthDiff = currentPath_.pathLength - shortestPath_.pathLength;
                double lengthPct = (lengthDiff / shortestPath_.pathLength) * 100;
                std::cout << "  Path Length Difference: " << std::showpos << std::fixed
                          << std::setprecision(2) << lengthDiff << " units ("
                          << lengthPct << "%)\n"
                          << std::noshowpos;

                double distDiff = shortestPath_.totalDisturbance - currentPath_.totalDisturbance;
                double distPct = (distDiff / std::max(shortestPath_.totalDisturbance, 0.1)) * 100;
                std::cout << "  Disturbance Reduction:  -" << std::fixed << std::setprecision(2)
                          << distDiff << " (-" << distPct << "%)\n";

                if (distPct > 50)
                {
                    std::cout << "  🐢 Much gentler path! Animals stay calm.\n";
                }

                // Calculate efficiency
                double efficiency = distPct / std::max(lengthPct, 0.1);
                std::cout << "  Efficiency Ratio:       " << std::setprecision(1)
                          << efficiency << "x (disturbance reduction per % length increase)\n";
            }
        }
        else
        {
            std::cout << "\n✗ Animal-safe path: NOT FOUND\n";
            std::cout << "  Try reducing disturbance weight or removing some animals.\n";
        }

        std::cout << "===================================\n\n";

        needsReplan_ = false;
    }

    void InteractivePlanner::updateDisplay()
    {
        if (needsReplan_)
        {
            replan();
        }

        // Create viewport image (what the window shows)
        int viewportWidth = env_.getWidth() * scale_;
        int viewportHeight = env_.getHeight() * scale_;
        cv::Mat viewport(viewportHeight, viewportWidth, CV_8UC3, cv::Scalar(60, 80, 100));

        // Calculate which part of the world is visible
        double worldLeft = -panOffsetX_ / (scale_ * zoomLevel_);
        double worldTop = -panOffsetY_ / (scale_ * zoomLevel_);
        double worldRight = worldLeft + viewportWidth / (scale_ * zoomLevel_);
        double worldBottom = worldTop + viewportHeight / (scale_ * zoomLevel_);

        // Draw grid (ocean background with grid lines)
        for (int x = 0; x < env_.getWidth(); x++)
        {
            for (int y = 0; y < env_.getHeight(); y++)
            {
                // Check if this cell is in viewport
                if (x >= worldLeft - 1 && x <= worldRight + 1 &&
                    y >= worldTop - 1 && y <= worldBottom + 1)
                {

                    // Convert world coords to screen coords
                    int screenX = static_cast<int>((x - worldLeft) * scale_ * zoomLevel_);
                    int screenY = static_cast<int>((y - worldTop) * scale_ * zoomLevel_);
                    int cellSize = static_cast<int>(scale_ * zoomLevel_);

                    // Draw cell
                    cv::Scalar cellColor(180, 120, 60); // Ocean blue

                    // Add disturbance coloring
                    double disturbance = env_.getDisturbanceCost(x, y);
                    if (disturbance > 0.1)
                    {
                        double ratio = std::min(disturbance / 30.0, 1.0);
                        if (ratio < 0.5)
                        {
                            cellColor = cv::Scalar(180 - ratio * 100, 100 + 255 * ratio * 2, 80);
                        }
                        else
                        {
                            cellColor = cv::Scalar(80, 255 - (ratio - 0.5) * 255, 80 + (ratio - 0.5) * 350);
                        }
                    }

                    if (env_.isObstacle(x, y))
                    {
                        cellColor = cv::Scalar(50, 50, 50);
                    }

                    cv::rectangle(viewport,
                                  cv::Point(screenX, screenY),
                                  cv::Point(screenX + cellSize, screenY + cellSize),
                                  cellColor, cv::FILLED);

                    // Grid lines (subtle)
                    if (zoomLevel_ > 0.8)
                    {
                        cv::rectangle(viewport,
                                      cv::Point(screenX, screenY),
                                      cv::Point(screenX + cellSize, screenY + cellSize),
                                      cv::Scalar(160, 110, 50), 1);
                    }
                }
            }
        }

        // Helper to convert world to screen coordinates
        auto worldToScreen = [&](double wx, double wy) -> cv::Point
        {
            int sx = static_cast<int>((wx - worldLeft) * scale_ * zoomLevel_);
            int sy = static_cast<int>((wy - worldTop) * scale_ * zoomLevel_);
            return cv::Point(sx, sy);
        };

        // Draw paths (shortest path - red)
        if (showShortestPath_ && shortestPath_.success && shortestPath_.path.size() >= 2)
        {
            for (size_t i = 1; i < shortestPath_.path.size(); i++)
            {
                auto [x1, y1] = shortestPath_.path[i - 1];
                auto [x2, y2] = shortestPath_.path[i];
                cv::Point p1 = worldToScreen(x1, y1);
                cv::Point p2 = worldToScreen(x2, y2);
                cv::line(viewport, p1, p2, cv::Scalar(0, 0, 255),
                         std::max(2, static_cast<int>(2 * zoomLevel_)), cv::LINE_AA);
            }
        }

        // Draw safe path (green)
        if (currentPath_.success && currentPath_.path.size() >= 2)
        {
            for (size_t i = 1; i < currentPath_.path.size(); i++)
            {
                auto [x1, y1] = currentPath_.path[i - 1];
                auto [x2, y2] = currentPath_.path[i];
                cv::Point p1 = worldToScreen(x1, y1);
                cv::Point p2 = worldToScreen(x2, y2);
                cv::line(viewport, p1, p2, cv::Scalar(0, 255, 0),
                         std::max(3, static_cast<int>(3 * zoomLevel_)), cv::LINE_AA);
            }
        }

        // Draw obstacles
        for (const auto &obs : env_.getObstacles())
        {
            if (obs.x >= worldLeft && obs.x <= worldRight &&
                obs.y >= worldTop && obs.y <= worldBottom)
            {
                cv::Point center = worldToScreen(obs.x, obs.y);
                int radius = static_cast<int>(obs.radius * scale_ * zoomLevel_);
                cv::circle(viewport, center, radius, cv::Scalar(60, 60, 60), cv::FILLED);
                cv::circle(viewport, center, radius, cv::Scalar(30, 30, 30), 2);
            }
        }

        // Draw animals
        for (size_t i = 0; i < env_.getAnimals().size(); i++)
        {
            const auto &animal = env_.getAnimals()[i];

            if (animal.x >= worldLeft && animal.x <= worldRight &&
                animal.y >= worldTop && animal.y <= worldBottom)
            {

                cv::Point center = worldToScreen(animal.x, animal.y);
                int animalRadius = static_cast<int>(animal.radius * scale_ * zoomLevel_);
                int safeRadius = static_cast<int>(env_.getSafeRadius(animal) * scale_ * zoomLevel_);

                // Get color based on sensitivity
                cv::Scalar color;
                switch (animal.sensitivity)
                {
                case Sensitivity::LOW:
                    color = cv::Scalar(0, 200, 0);
                    break;
                case Sensitivity::MEDIUM:
                    color = cv::Scalar(0, 200, 200);
                    break;
                case Sensitivity::HIGH:
                    color = cv::Scalar(0, 100, 255);
                    break;
                case Sensitivity::CRITICAL:
                    color = cv::Scalar(0, 0, 255);
                    break;
                default:
                    color = cv::Scalar(200, 200, 200);
                }

                // Draw safe zone (faint circle)
                cv::circle(viewport, center, safeRadius, color, 1, cv::LINE_AA);

                // Draw animal body
                cv::circle(viewport, center, animalRadius, color, cv::FILLED);
                cv::circle(viewport, center, animalRadius, cv::Scalar(0, 0, 0), 2);

                // Draw name if zoomed in enough
                if (zoomLevel_ > 0.7)
                {
                    cv::putText(viewport, animal.species,
                                cv::Point(center.x - 20, center.y - animalRadius - 5),
                                cv::FONT_HERSHEY_SIMPLEX, 0.4 * zoomLevel_,
                                cv::Scalar(255, 255, 255), 1);
                }

                // Highlight if selected
                if (static_cast<int>(i) == selectedAnimalIdx_)
                {
                    cv::circle(viewport, center, animalRadius + 3,
                               cv::Scalar(255, 255, 0), 2);
                }
            }
        }

        // Draw start position
        auto [sx, sy] = env_.getStart();
        if (sx >= worldLeft && sx <= worldRight && sy >= worldTop && sy <= worldBottom)
        {
            cv::Point start = worldToScreen(sx, sy);
            int size = static_cast<int>(8 * zoomLevel_);
            cv::rectangle(viewport,
                          cv::Point(start.x - size, start.y - size),
                          cv::Point(start.x + size, start.y + size),
                          cv::Scalar(0, 255, 0), cv::FILLED);
            if (zoomLevel_ > 0.6)
            {
                cv::putText(viewport, "START", cv::Point(start.x - 20, start.y - 12),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5 * zoomLevel_,
                            cv::Scalar(0, 255, 0), 2);
            }
        }

        // Draw goal position
        auto [gx, gy] = env_.getGoal();
        if (gx >= worldLeft && gx <= worldRight && gy >= worldTop && gy <= worldBottom)
        {
            cv::Point goal = worldToScreen(gx, gy);
            int radius = static_cast<int>(10 * zoomLevel_);
            cv::circle(viewport, goal, radius, cv::Scalar(255, 100, 0), cv::FILLED);
            if (zoomLevel_ > 0.6)
            {
                cv::putText(viewport, "GOAL", cv::Point(goal.x - 18, goal.y - 15),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5 * zoomLevel_,
                            cv::Scalar(255, 100, 0), 2);
            }
        }

        displayImage_ = viewport;

        drawControlPanel(displayImage_);
        drawModeIndicator(displayImage_);
        drawStatistics(displayImage_);
    }

    void InteractivePlanner::drawControlPanel(cv::Mat &image)
    {
        int panelX = image.cols - 250;
        int panelY = 10;
        int panelWidth = 240;
        int panelHeight = 420;

        // Semi-transparent panel
        cv::Mat roi = image(cv::Rect(panelX, panelY, panelWidth, panelHeight));
        cv::Mat overlay = roi.clone();
        overlay.setTo(cv::Scalar(40, 40, 40));
        cv::addWeighted(overlay, 0.85, roi, 0.15, 0, roi);

        int y = panelY + 25;

        // Title
        cv::putText(image, "CONTROLS", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
        y += 30;

        // Navigation
        cv::putText(image, "Mouse Wheel - Zoom", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(100, 200, 255), 1);
        y += 18;
        cv::putText(image, "Middle Click - Pan", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(100, 200, 255), 1);
        y += 25;

        // Mode instructions
        cv::putText(image, "S - Move Start", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 255, 0), 1);
        y += 20;

        cv::putText(image, "G - Move Goal", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(100, 255, 255), 1);
        y += 20;

        cv::putText(image, "A - Add Animal", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 200, 100), 1);
        y += 20;

        cv::putText(image, "M - Move Animal", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(200, 200, 200), 1);
        y += 20;

        cv::putText(image, "D - Delete Animal", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 100, 255), 1);
        y += 30;

        // Animal type selection
        cv::putText(image, "Animal Types:", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(200, 200, 200), 1);
        y += 20;

        const char *types[] = {"1-Turtle", "2-Fish", "3-Whale",
                               "4-Octopus", "5-Otter", "6-Eel"};
        for (int i = 0; i < 6; i++)
        {
            cv::Scalar color = (static_cast<int>(selectedAnimalType_) == i) ? cv::Scalar(0, 255, 255) : cv::Scalar(180, 180, 180);
            cv::putText(image, types[i], cv::Point(panelX + 10, y),
                        cv::FONT_HERSHEY_SIMPLEX, 0.35, color, 1);
            y += 18;
        }
        y += 10;

        // Display options
        cv::putText(image, "Display:", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(200, 200, 200), 1);
        y += 20;

        std::string shortestText = "P - Shortest: " + std::string(showShortestPath_ ? "ON" : "OFF");
        cv::putText(image, shortestText, cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(180, 180, 180), 1);
        y += 20;

        // Weight adjustment
        cv::putText(image, "+ / - : Weight", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(180, 180, 180), 1);
        y += 20;

        cv::putText(image, "R - Reset View", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(180, 180, 180), 1);
        y += 25;

        std::stringstream ss;
        ss << "  (" << std::fixed << std::setprecision(1) << disturbanceWeight_ << "x)";
        cv::putText(image, ss.str(), cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(100, 200, 255), 1);
        y += 25;

        // Show current zoom level
        ss.str("");
        ss << "Zoom: " << std::fixed << std::setprecision(1) << zoomLevel_ << "x";
        cv::putText(image, ss.str(), cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(150, 150, 150), 1);
        y += 25;

        // Exit
        cv::putText(image, "ESC/Q - Quit", cv::Point(panelX + 10, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(100, 100, 255), 1);
    }

    void InteractivePlanner::drawModeIndicator(cv::Mat &image)
    {
        std::string modeText;
        cv::Scalar color;

        switch (currentMode_)
        {
        case EditMode::MOVE_START:
            modeText = "MODE: Move Start Position";
            color = cv::Scalar(0, 255, 0);
            break;
        case EditMode::MOVE_GOAL:
            modeText = "MODE: Move Goal Position";
            color = cv::Scalar(100, 255, 255);
            break;
        case EditMode::ADD_ANIMAL:
            modeText = "MODE: Add " + getAnimalName(selectedAnimalType_);
            color = cv::Scalar(255, 200, 100);
            break;
        case EditMode::MOVE_ANIMAL:
            modeText = "MODE: Move Animal (click animal)";
            color = cv::Scalar(200, 200, 200);
            break;
        case EditMode::DELETE_ANIMAL:
            modeText = "MODE: Delete Animal (click animal)";
            color = cv::Scalar(0, 100, 255);
            break;
        default:
            modeText = "Click buttons or press keys";
            color = cv::Scalar(200, 200, 200);
        }

        cv::putText(image, modeText, cv::Point(10, 25),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
    }

    void InteractivePlanner::drawStatistics(cv::Mat &image)
    {
        int y = image.rows - 100;

        cv::Mat roi = image(cv::Rect(10, y - 10, 350, 95));
        cv::Mat overlay = roi.clone();
        overlay.setTo(cv::Scalar(40, 40, 40));
        cv::addWeighted(overlay, 0.85, roi, 0.15, 0, roi);

        if (currentPath_.success)
        {
            cv::putText(image, "Safe Path:", cv::Point(15, y),
                        cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 0), 1);
            y += 20;

            std::stringstream ss;
            ss << "  Length: " << std::fixed << std::setprecision(1) << currentPath_.pathLength;
            cv::putText(image, ss.str(), cv::Point(15, y),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(200, 200, 200), 1);
            y += 18;

            ss.str("");
            ss << "  Disturbance: " << std::fixed << std::setprecision(1) << currentPath_.totalDisturbance;
            cv::putText(image, ss.str(), cv::Point(15, y),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(200, 200, 200), 1);
            y += 18;

            if (showShortestPath_ && shortestPath_.success)
            {
                double reduction = (shortestPath_.totalDisturbance - currentPath_.totalDisturbance) /
                                   std::max(shortestPath_.totalDisturbance, 0.1) * 100;
                ss.str("");
                ss << "  Reduction: " << std::fixed << std::setprecision(0) << reduction << "%";
                cv::putText(image, ss.str(), cv::Point(15, y),
                            cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(100, 255, 100), 1);
            }
        }
        else
        {
            cv::putText(image, "No path found!", cv::Point(15, y),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
        }
    }

    void InteractivePlanner::handleMouseEvent(int event, int x, int y, int flags)
    {
        // Handle middle mouse button for panning
        if (event == cv::EVENT_MBUTTONDOWN)
        {
            isPanning_ = true;
            lastPanPoint_ = cv::Point(x, y);
            return;
        }
        else if (event == cv::EVENT_MBUTTONUP)
        {
            isPanning_ = false;
            return;
        }
        else if (event == cv::EVENT_MOUSEMOVE && isPanning_)
        {
            int dx = x - lastPanPoint_.x;
            int dy = y - lastPanPoint_.y;
            panOffsetX_ += dx / zoomLevel_;
            panOffsetY_ += dy / zoomLevel_;
            lastPanPoint_ = cv::Point(x, y);
            return;
        }
        // Handle mouse wheel for zoom
        else if (event == cv::EVENT_MOUSEWHEEL)
        {
            int delta = cv::getMouseWheelDelta(flags);
            if (delta > 0)
            {
                zoomLevel_ = std::min(zoomLevel_ * 1.1, 3.0);
            }
            else
            {
                zoomLevel_ = std::max(zoomLevel_ * 0.9, 0.5);
            }
            needsReplan_ = false; // Don't replan on zoom
            return;
        }

        auto [gx, gy] = pixelToGrid(x, y);

        if (!env_.isValid(gx, gy))
        {
            return;
        }

        if (event == cv::EVENT_LBUTTONDOWN)
        {
            if (currentMode_ == EditMode::MOVE_START)
            {
                env_.setStart(gx, gy);
                needsReplan_ = true;
                currentMode_ = EditMode::NONE;
            }
            else if (currentMode_ == EditMode::MOVE_GOAL)
            {
                env_.setGoal(gx, gy);
                needsReplan_ = true;
                currentMode_ = EditMode::NONE;
            }
            else if (currentMode_ == EditMode::ADD_ANIMAL)
            {
                env_.addAnimal(createAnimal(selectedAnimalType_, gx, gy));
                needsReplan_ = true;
            }
            else if (currentMode_ == EditMode::MOVE_ANIMAL)
            {
                selectedAnimalIdx_ = findAnimalAtPosition(x, y);
                if (selectedAnimalIdx_ >= 0)
                {
                    draggingAnimal_ = true;
                }
            }
            else if (currentMode_ == EditMode::DELETE_ANIMAL)
            {
                int idx = findAnimalAtPosition(x, y);
                if (idx >= 0)
                {
                    auto animals = env_.getAnimals();
                    animals.erase(animals.begin() + idx);

                    // Recreate environment
                    Environment newEnv(env_.getWidth(), env_.getHeight());
                    newEnv.setStart(env_.getStart().first, env_.getStart().second);
                    newEnv.setGoal(env_.getGoal().first, env_.getGoal().second);
                    for (const auto &animal : animals)
                    {
                        newEnv.addAnimal(animal);
                    }
                    for (const auto &obs : env_.getObstacles())
                    {
                        newEnv.addObstacle(obs);
                    }
                    env_ = newEnv;

                    needsReplan_ = true;
                    currentMode_ = EditMode::NONE;
                }
            }
        }
        else if (event == cv::EVENT_MOUSEMOVE && draggingAnimal_)
        {
            if (selectedAnimalIdx_ >= 0)
            {
                auto animals = env_.getAnimals();
                animals[selectedAnimalIdx_].x = gx;
                animals[selectedAnimalIdx_].y = gy;

                Environment newEnv(env_.getWidth(), env_.getHeight());
                newEnv.setStart(env_.getStart().first, env_.getStart().second);
                newEnv.setGoal(env_.getGoal().first, env_.getGoal().second);
                for (const auto &animal : animals)
                {
                    newEnv.addAnimal(animal);
                }
                for (const auto &obs : env_.getObstacles())
                {
                    newEnv.addObstacle(obs);
                }
                env_ = newEnv;

                needsReplan_ = true;
            }
        }
        else if (event == cv::EVENT_LBUTTONUP)
        {
            draggingAnimal_ = false;
            selectedAnimalIdx_ = -1;
            currentMode_ = EditMode::NONE;
        }
    }

    void InteractivePlanner::mouseCallback(int event, int x, int y, int flags, void *userdata)
    {
        InteractivePlanner *planner = static_cast<InteractivePlanner *>(userdata);
        planner->handleMouseEvent(event, x, y, flags);
    }

    void InteractivePlanner::run()
    {
        const std::string windowName = "Animal-Safe Path Planner - Interactive";
        cv::namedWindow(windowName, cv::WINDOW_NORMAL); // Changed to WINDOW_NORMAL for resizing
        cv::setMouseCallback(windowName, mouseCallback, this);

        // Set initial window size (can be resized by user)
        int windowWidth = env_.getWidth() * scale_ + 250; // Extra space for control panel
        int windowHeight = env_.getHeight() * scale_;
        cv::resizeWindow(windowName, windowWidth, windowHeight);

        std::cout << "\n╔═══════════════════════════════════════════════════╗\n";
        std::cout << "║  🐢 Interactive Animal-Safe Path Planner 🐋       ║\n";
        std::cout << "╚═══════════════════════════════════════════════════╝\n\n";
        std::cout << "Controls:\n";
        std::cout << "  Mouse Wheel - Zoom in/out\n";
        std::cout << "  Middle Click - Pan (drag to move view)\n";
        std::cout << "  S - Move start position\n";
        std::cout << "  G - Move goal position\n";
        std::cout << "  A - Add animal (then click on map)\n";
        std::cout << "  M - Move animal (drag animals)\n";
        std::cout << "  D - Delete animal (click animal)\n";
        std::cout << "  1-6 - Select animal type\n";
        std::cout << "  P - Toggle shortest path display\n";
        std::cout << "  +/- - Adjust disturbance weight\n";
        std::cout << "  R - Reset view (zoom & pan)\n";
        std::cout << "  ESC or Q - Quit\n\n";

        while (true)
        {
            updateDisplay();
            cv::imshow(windowName, displayImage_);

            // Check if window was closed with X button
            if (cv::getWindowProperty(windowName, cv::WND_PROP_VISIBLE) < 1)
            {
                break;
            }

            int key = cv::waitKey(30);

            if (key == 27 || key == 'q' || key == 'Q')
            { // ESC or Q
                break;
            }
            else if (key == 's' || key == 'S')
            {
                currentMode_ = EditMode::MOVE_START;
            }
            else if (key == 'g' || key == 'G')
            {
                currentMode_ = EditMode::MOVE_GOAL;
            }
            else if (key == 'a' || key == 'A')
            {
                currentMode_ = EditMode::ADD_ANIMAL;
            }
            else if (key == 'm' || key == 'M')
            {
                currentMode_ = EditMode::MOVE_ANIMAL;
            }
            else if (key == 'd' || key == 'D')
            {
                currentMode_ = EditMode::DELETE_ANIMAL;
            }
            else if (key >= '1' && key <= '6')
            {
                selectedAnimalType_ = static_cast<AnimalType>(key - '1');
            }
            else if (key == 'p' || key == 'P')
            {
                showShortestPath_ = !showShortestPath_;
                needsReplan_ = true;
            }
            else if (key == '+' || key == '=')
            {
                disturbanceWeight_ = std::min(disturbanceWeight_ + 0.5, 10.0);
                needsReplan_ = true;
            }
            else if (key == '-' || key == '_')
            {
                disturbanceWeight_ = std::max(disturbanceWeight_ - 0.5, 0.5);
                needsReplan_ = true;
            }
            else if (key == 'r' || key == 'R')
            {
                // Reset zoom and pan
                zoomLevel_ = 1.0;
                panOffsetX_ = 0;
                panOffsetY_ = 0;
                std::cout << "View reset\n";
            }
        }

        cv::destroyAllWindows();
    }

} // namespace planner