#ifndef PLANNER_HPP
#define PLANNER_HPP

#include "environment.hpp"
#include <vector>
#include <functional>

namespace planner
{

    struct Node
    {
        int x, y;
        double g; // Cost from start
        double h; // Heuristic to goal
        double f; // Total: g + h
        Node *parent;

        Node(int x_, int y_, double g_ = 0, double h_ = 0, Node *p = nullptr)
            : x(x_), y(y_), g(g_), h(h_), f(g_ + h_), parent(p) {}

        bool operator>(const Node &other) const
        {
            return f > other.f;
        }
    };

    struct PlannerResult
    {
        std::vector<std::pair<int, int>> path;
        double totalCost;
        double pathLength;
        double totalDisturbance;
        int nodesExplored;
        bool success;
    };

    class AnimalSafePlanner
    {
    public:
        AnimalSafePlanner(const Environment &env);

        // Plan with different strategies
        PlannerResult planSafePath(double disturbanceWeight = 1.0);
        PlannerResult planShortestPath(); // Ignores animals (for comparison)

        // Adjust how much we care about disturbance vs distance
        void setDisturbanceWeight(double weight) { disturbanceWeight_ = weight; }

        // Get nodes explored (for visualization)
        const std::vector<std::pair<int, int>> &getExploredNodes() const
        {
            return exploredNodes_;
        }

    private:
        const Environment &env_;
        double disturbanceWeight_;
        std::vector<std::pair<int, int>> exploredNodes_;

        // A* implementation
        PlannerResult astar(bool considerDisturbance);

        // Heuristic (Euclidean distance)
        double heuristic(int x, int y, int gx, int gy) const;

        // Get valid neighbors (8-connected grid)
        std::vector<std::pair<int, int>> getNeighbors(int x, int y) const;

        // Movement cost between adjacent cells
        double getMovementCost(int x1, int y1, int x2, int y2, bool considerDisturbance) const;
    };

} // namespace planner

#endif // PLANNER_HPP