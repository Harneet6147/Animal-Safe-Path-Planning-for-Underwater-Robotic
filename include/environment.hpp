#ifndef ENVIRONMENT_HPP
#define ENVIRONMENT_HPP

#include <vector>
#include <string>
#include <cmath>

namespace planner
{

    // Sensitivity levels - how easily scared is this animal?
    enum class Sensitivity
    {
        LOW,     // e.g., sea cucumber - not easily disturbed
        MEDIUM,  // e.g., fish school - somewhat cautious
        HIGH,    // e.g., sea turtle - easily stressed
        CRITICAL // e.g., whale with calf - must avoid completely
    };

    struct Animal
    {
        double x, y;             // Position
        double radius;           // Animal’s size
        Sensitivity sensitivity; // How easily scared
        std::string species;     // For display

        Animal(double x_, double y_, double r, Sensitivity s, const std::string &name)
            : x(x_), y(y_), radius(r), sensitivity(s), species(name) {}
    };

    struct Obstacle
    {
        double x, y;
        double radius;

        Obstacle(double x_, double y_, double r) : x(x_), y(y_), radius(r) {}
    };

    class Environment
    {
    public:
        Environment(int width, int height, double resolution = 1.0);

        // Add elements to environment
        void addAnimal(const Animal &animal);
        void addObstacle(const Obstacle &obstacle);

        // Set start and goal
        void setStart(double x, double y);
        void setGoal(double x, double y);

        // Cost queries
        double getDisturbanceCost(double x, double y) const;
        bool isObstacle(double x, double y) const;
        bool isValid(double x, double y) const;

        // Get safe radius around animal based on sensitivity
        double getSafeRadius(const Animal &animal) const;

        // Getters
        int getWidth() const { return width_; }
        int getHeight() const { return height_; }
        double getResolution() const { return resolution_; }
        std::pair<double, double> getStart() const { return start_; }
        std::pair<double, double> getGoal() const { return goal_; }
        const std::vector<Animal> &getAnimals() const { return animals_; }
        const std::vector<Obstacle> &getObstacles() const { return obstacles_; }

        // Generate cost map for visualization
        std::vector<std::vector<double>> generateCostMap() const;

        // Create sample environments
        static Environment createCoralReefScenario();
        static Environment createOpenOceanScenario();
        static Environment createKelpForestScenario();

    private:
        int width_,
            height_;
        double resolution_;
        std::pair<double, double> start_;
        std::pair<double, double> goal_;
        std::vector<Animal> animals_;
        std::vector<Obstacle> obstacles_;

        // Disturbance weights per sensitivity level
        double getSensitivityWeight(Sensitivity s) const;
    };

} // namespace planner

#endif // ENVIRONMENT_HPP