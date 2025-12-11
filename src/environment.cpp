#include "environment.hpp"
#include <algorithm>

namespace planner
{

    Environment::Environment(int width, int height, double resolution)
        : width_(width), height_(height), resolution_(resolution),
          start_({0, 0}), goal_({width - 1.0, height - 1.0}) {}

    void Environment::addAnimal(const Animal &animal)
    {
        animals_.push_back(animal);
    }

    void Environment::addObstacle(const Obstacle &obstacle)
    {
        obstacles_.push_back(obstacle);
    }

    void Environment::setStart(double x, double y)
    {
        start_ = {x, y};
    }

    void Environment::setGoal(double x, double y)
    {
        goal_ = {x, y};
    }

    double Environment::getSensitivityWeight(Sensitivity s) const
    {
        switch (s)
        {
        case Sensitivity::LOW:
            return 5.0;
        case Sensitivity::MEDIUM:
            return 15.0;
        case Sensitivity::HIGH:
            return 40.0;
        case Sensitivity::CRITICAL:
            return 100.0;
        default:
            return 10.0;
        }
    }

    double Environment::getSafeRadius(const Animal &animal) const
    {
        // Safe radius = animal size * multiplier based on sensitivity
        double multiplier;
        switch (animal.sensitivity)
        {
        case Sensitivity::LOW:
            multiplier = 2.5;
            break;
        case Sensitivity::MEDIUM:
            multiplier = 3.5;
            break;
        case Sensitivity::HIGH:
            multiplier = 5.0;
            break;
        case Sensitivity::CRITICAL:
            multiplier = 7.0;
            break;
        default:
            multiplier = 3.0;
        }
        return animal.radius * multiplier;
    }

    double Environment::getDisturbanceCost(double x, double y) const
    {
        double totalCost = 0.0;

        for (const auto &animal : animals_)
        {
            double dx = x - animal.x;
            double dy = y - animal.y;
            double dist = std::sqrt(dx * dx + dy * dy);

            double safeRadius = getSafeRadius(animal);

            if (dist < safeRadius)
            {
                // Cost increases as we get closer to animal
                // Using inverse square falloff (like many natural phenomena)
                double normalizedDist = dist / safeRadius;
                double weight = getSensitivityWeight(animal.sensitivity);

                // Smooth falloff: high cost near animal, decreasing outward
                double cost = weight * (1.0 - normalizedDist) * (1.0 - normalizedDist);
                totalCost += cost;
            }
        }

        return totalCost;
    }

    bool Environment::isObstacle(double x, double y) const
    {
        // Check physical obstacles (rocks, coral structures)
        for (const auto &obs : obstacles_)
        {
            double dx = x - obs.x;
            double dy = y - obs.y;
            double dist = std::sqrt(dx * dx + dy * dy);
            if (dist < obs.radius)
            {
                return true;
            }
        }

        // Critical sensitivity animals have a small hard no-go zone
        for (const auto &animal : animals_)
        {
            if (animal.sensitivity == Sensitivity::CRITICAL)
            {
                double dx = x - animal.x;
                double dy = y - animal.y;
                double dist = std::sqrt(dx * dx + dy * dy);
                if (dist < animal.radius * 1.5)
                { // Small hard zone, rest is cost
                    return true;
                }
            }
        }

        return false;
    }

    bool Environment::isValid(double x, double y) const
    {
        if (x < 0 || x >= width_ || y < 0 || y >= height_)
        {
            return false;
        }
        return !isObstacle(x, y);
    }

    std::vector<std::vector<double>> Environment::generateCostMap() const
    {
        std::vector<std::vector<double>> costMap(height_, std::vector<double>(width_, 0.0));

        for (int y = 0; y < height_; y++)
        {
            for (int x = 0; x < width_; x++)
            {
                if (isObstacle(x, y))
                {
                    costMap[y][x] = -1.0; // -1 indicates obstacle
                }
                else
                {
                    costMap[y][x] = getDisturbanceCost(x, y);
                }
            }
        }

        return costMap;
    }

    // ============ Sample Scenarios ============

    Environment Environment::createCoralReefScenario()
    {
        Environment env(100, 100);

        env.setStart(5, 50);
        env.setGoal(95, 50);

        // Sea turtle resting on reef
        env.addAnimal(Animal(40, 45, 4, Sensitivity::HIGH, "Sea Turtle"));

        // School of fish
        env.addAnimal(Animal(55, 60, 6, Sensitivity::MEDIUM, "Fish School"));

        // Moray eel in crevice (low sensitivity - they don't move much)
        env.addAnimal(Animal(70, 40, 2, Sensitivity::LOW, "Moray Eel"));

        // Octopus
        env.addAnimal(Animal(30, 70, 3, Sensitivity::MEDIUM, "Octopus"));

        // Coral structures (obstacles)
        env.addObstacle(Obstacle(50, 50, 5));
        env.addObstacle(Obstacle(60, 30, 4));
        env.addObstacle(Obstacle(35, 35, 3));

        return env;
    }

    Environment Environment::createOpenOceanScenario()
    {
        Environment env(120, 80);

        env.setStart(10, 40);
        env.setGoal(110, 40);

        // Whale with calf - CRITICAL, must avoid!
        env.addAnimal(Animal(60, 45, 10, Sensitivity::CRITICAL, "Whale + Calf"));

        // Dolphin pod
        env.addAnimal(Animal(40, 25, 5, Sensitivity::MEDIUM, "Dolphin Pod"));

        // Manta ray
        env.addAnimal(Animal(80, 55, 6, Sensitivity::HIGH, "Manta Ray"));

        // Jellyfish swarm (obstacle - dangerous!)
        env.addObstacle(Obstacle(50, 65, 8));

        return env;
    }

    Environment Environment::createKelpForestScenario()
    {
        Environment env(80, 100);

        env.setStart(40, 5);
        env.setGoal(40, 95);

        // Sea otter floating
        env.addAnimal(Animal(35, 30, 3, Sensitivity::HIGH, "Sea Otter"));

        // Harbor seal
        env.addAnimal(Animal(50, 50, 4, Sensitivity::MEDIUM, "Harbor Seal"));

        // Garibaldi fish (California state fish - protected!)
        env.addAnimal(Animal(25, 70, 2, Sensitivity::HIGH, "Garibaldi"));

        // Sea lion
        env.addAnimal(Animal(55, 80, 5, Sensitivity::MEDIUM, "Sea Lion"));

        // Kelp stalks (obstacles)
        for (int i = 0; i < 8; i++)
        {
            env.addObstacle(Obstacle(15 + i * 8, 40 + (i % 3) * 10, 2));
        }

        return env;
    }

} // namespace planner