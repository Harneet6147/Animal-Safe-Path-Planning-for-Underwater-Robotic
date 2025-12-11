#include "planner.hpp"
#include <queue>
#include <unordered_set>
#include <cmath>
#include <algorithm>

namespace planner
{

    // Hash function for coordinate pairs
    struct PairHash
    {
        size_t operator()(const std::pair<int, int> &p) const
        {
            return std::hash<int>()(p.first) ^ (std::hash<int>()(p.second) << 16);
        }
    };

    AnimalSafePlanner::AnimalSafePlanner(const Environment &env)
        : env_(env), disturbanceWeight_(1.0) {}

    double AnimalSafePlanner::heuristic(int x, int y, int gx, int gy) const
    {
        // Euclidean distance
        double dx = x - gx;
        double dy = y - gy;
        return std::sqrt(dx * dx + dy * dy);
    }

    std::vector<std::pair<int, int>> AnimalSafePlanner::getNeighbors(int x, int y) const
    {
        std::vector<std::pair<int, int>> neighbors;

        // 8-connected grid
        const int dx[] = {-1, 0, 1, -1, 1, -1, 0, 1};
        const int dy[] = {-1, -1, -1, 0, 0, 1, 1, 1};

        for (int i = 0; i < 8; i++)
        {
            int nx = x + dx[i];
            int ny = y + dy[i];

            if (env_.isValid(nx, ny))
            {
                neighbors.push_back({nx, ny});
            }
        }

        return neighbors;
    }

    double AnimalSafePlanner::getMovementCost(int x1, int y1, int x2, int y2,
                                              bool considerDisturbance) const
    {
        // Base cost: Euclidean distance
        double dx = x2 - x1;
        double dy = y2 - y1;
        double baseCost = std::sqrt(dx * dx + dy * dy);

        if (!considerDisturbance)
        {
            return baseCost;
        }

        // Add disturbance cost at destination
        double disturbance = env_.getDisturbanceCost(x2, y2);

        return baseCost + disturbanceWeight_ * disturbance;
    }

    PlannerResult AnimalSafePlanner::astar(bool considerDisturbance)
    {
        PlannerResult result;
        result.success = false;
        result.totalCost = 0;
        result.pathLength = 0;
        result.totalDisturbance = 0;
        result.nodesExplored = 0;

        exploredNodes_.clear();

        auto [sx, sy] = env_.getStart();
        auto [gx, gy] = env_.getGoal();

        int startX = static_cast<int>(sx);
        int startY = static_cast<int>(sy);
        int goalX = static_cast<int>(gx);
        int goalY = static_cast<int>(gy);

        // Priority queue (min-heap)
        auto cmp = [](Node *a, Node *b)
        { return a->f > b->f; };
        std::priority_queue<Node *, std::vector<Node *>, decltype(cmp)> openSet(cmp);

        // Track visited and all nodes
        std::unordered_set<std::pair<int, int>, PairHash> closedSet;
        std::vector<std::unique_ptr<Node>> allNodes;

        // Cost to reach each cell
        std::unordered_map<std::pair<int, int>, double, PairHash> gScore;

        // Start node
        auto startNode = std::make_unique<Node>(
            startX, startY, 0, heuristic(startX, startY, goalX, goalY));
        gScore[{startX, startY}] = 0;
        openSet.push(startNode.get());
        allNodes.push_back(std::move(startNode));

        while (!openSet.empty())
        {
            Node *current = openSet.top();
            openSet.pop();

            // Skip if already processed
            if (closedSet.count({current->x, current->y}))
            {
                continue;
            }

            closedSet.insert({current->x, current->y});
            exploredNodes_.push_back({current->x, current->y});
            result.nodesExplored++;

            // Goal reached!
            if (current->x == goalX && current->y == goalY)
            {
                result.success = true;

                // Reconstruct path
                Node *node = current;
                while (node != nullptr)
                {
                    result.path.push_back({node->x, node->y});
                    node = node->parent;
                }
                std::reverse(result.path.begin(), result.path.end());

                // Calculate metrics
                result.totalCost = current->g;
                for (size_t i = 1; i < result.path.size(); i++)
                {
                    auto [x1, y1] = result.path[i - 1];
                    auto [x2, y2] = result.path[i];
                    double dx = x2 - x1;
                    double dy = y2 - y1;
                    result.pathLength += std::sqrt(dx * dx + dy * dy);
                    result.totalDisturbance += env_.getDisturbanceCost(x2, y2);
                }

                return result;
            }

            // Explore neighbors
            for (auto [nx, ny] : getNeighbors(current->x, current->y))
            {
                if (closedSet.count({nx, ny}))
                {
                    continue;
                }

                double moveCost = getMovementCost(current->x, current->y, nx, ny,
                                                  considerDisturbance);
                double tentativeG = current->g + moveCost;

                if (!gScore.count({nx, ny}) || tentativeG < gScore[{nx, ny}])
                {
                    gScore[{nx, ny}] = tentativeG;

                    auto newNode = std::make_unique<Node>(
                        nx, ny, tentativeG, heuristic(nx, ny, goalX, goalY), current);
                    openSet.push(newNode.get());
                    allNodes.push_back(std::move(newNode));
                }
            }
        }

        return result; // No path found
    }

    PlannerResult AnimalSafePlanner::planSafePath(double disturbanceWeight)
    {
        disturbanceWeight_ = disturbanceWeight;
        return astar(true);
    }

    PlannerResult AnimalSafePlanner::planShortestPath()
    {
        return astar(false);
    }

} // namespace planner