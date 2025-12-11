#include "visualizer.hpp"

namespace planner
{

    Visualizer::Visualizer(int scale) : scale_(scale) {}

    cv::Point Visualizer::toPixel(int x, int y) const
    {
        return cv::Point(x * scale_ + scale_ / 2, y * scale_ + scale_ / 2);
    }

    cv::Point Visualizer::toPixel(double x, double y) const
    {
        return cv::Point(static_cast<int>(x * scale_ + scale_ / 2),
                         static_cast<int>(y * scale_ + scale_ / 2));
    }

    cv::Scalar Visualizer::costToColor(double cost, double maxCost) const
    {
        if (cost < 0)
        {
            return cv::Scalar(50, 50, 50); // Obstacle: dark gray
        }
        if (maxCost <= 0)
            maxCost = 1;

        double ratio = std::min(cost / maxCost, 1.0);

        // Blue (safe) -> Yellow -> Red (dangerous)
        if (ratio < 0.5)
        {
            int g = static_cast<int>(255 * (ratio * 2));
            return cv::Scalar(180 - ratio * 100, 100 + g, 80); // Blue-ish to yellow
        }
        else
        {
            int r = static_cast<int>(255 * ((ratio - 0.5) * 2));
            return cv::Scalar(80, 255 - r * 0.5, 80 + r); // Yellow to red-ish
        }
    }

    cv::Scalar Visualizer::sensitivityColor(Sensitivity s) const
    {
        switch (s)
        {
        case Sensitivity::LOW:
            return cv::Scalar(0, 200, 0); // Green
        case Sensitivity::MEDIUM:
            return cv::Scalar(0, 200, 200); // Yellow
        case Sensitivity::HIGH:
            return cv::Scalar(0, 100, 255); // Orange
        case Sensitivity::CRITICAL:
            return cv::Scalar(0, 0, 255); // Red
        default:
            return cv::Scalar(200, 200, 200);
        }
    }

    cv::Mat Visualizer::drawEnvironment(const Environment &env)
    {
        int width = env.getWidth() * scale_;
        int height = env.getHeight() * scale_;

        // Ocean blue background
        cv::Mat image(height, width, CV_8UC3, cv::Scalar(180, 120, 60));

        // Draw cost map
        auto costMap = env.generateCostMap();
        double maxCost = 0;
        for (const auto &row : costMap)
        {
            for (double c : row)
            {
                if (c > maxCost)
                    maxCost = c;
            }
        }

        for (int y = 0; y < env.getHeight(); y++)
        {
            for (int x = 0; x < env.getWidth(); x++)
            {
                double cost = costMap[y][x];
                if (cost > 0.1)
                { // Only draw if significant cost
                    cv::Scalar color = costToColor(cost, maxCost);
                    cv::rectangle(image,
                                  cv::Point(x * scale_, y * scale_),
                                  cv::Point((x + 1) * scale_, (y + 1) * scale_),
                                  color, cv::FILLED);
                }
            }
        }

        drawObstacles(image, env);
        drawAnimals(image, env);
        drawEndpoints(image, env);

        return image;
    }

    void Visualizer::drawAnimals(cv::Mat &image, const Environment &env)
    {
        for (const auto &animal : env.getAnimals())
        {
            cv::Scalar color = sensitivityColor(animal.sensitivity);
            cv::Point center = toPixel(animal.x, animal.y);
            int radius = static_cast<int>(animal.radius * scale_);

            // Draw animal body
            cv::circle(image, center, radius, color, cv::FILLED);
            cv::circle(image, center, radius, cv::Scalar(0, 0, 0), 2);

            // Draw safe zone outline
            int safeRadius = static_cast<int>(env.getSafeRadius(animal) * scale_);
            cv::circle(image, center, safeRadius, color, 1, cv::LINE_AA);

            // Draw species label
            cv::putText(image, animal.species,
                        cv::Point(center.x - 20, center.y - radius - 5),
                        cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255), 1);
        }
    }

    void Visualizer::drawObstacles(cv::Mat &image, const Environment &env)
    {
        for (const auto &obs : env.getObstacles())
        {
            cv::Point center = toPixel(obs.x, obs.y);
            int radius = static_cast<int>(obs.radius * scale_);

            cv::circle(image, center, radius, cv::Scalar(60, 60, 60), cv::FILLED);
            cv::circle(image, center, radius, cv::Scalar(30, 30, 30), 2);
        }
    }

    void Visualizer::drawEndpoints(cv::Mat &image, const Environment &env)
    {
        auto [sx, sy] = env.getStart();
        auto [gx, gy] = env.getGoal();

        // Start: green square
        cv::Point start = toPixel(sx, sy);
        cv::rectangle(image,
                      cv::Point(start.x - 8, start.y - 8),
                      cv::Point(start.x + 8, start.y + 8),
                      cv::Scalar(0, 255, 0), cv::FILLED);
        cv::putText(image, "START", cv::Point(start.x - 20, start.y - 12),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 2);

        // Goal: blue circle
        cv::Point goal = toPixel(gx, gy);
        cv::circle(image, goal, 10, cv::Scalar(255, 100, 0), cv::FILLED);
        cv::putText(image, "GOAL", cv::Point(goal.x - 18, goal.y - 15),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 100, 0), 2);
    }

    cv::Mat Visualizer::drawPath(const Environment &env,
                                 const std::vector<std::pair<int, int>> &path,
                                 const cv::Scalar &color)
    {
        cv::Mat image = drawEnvironment(env);

        if (path.size() < 2)
            return image;

        // Draw path as thick line
        for (size_t i = 1; i < path.size(); i++)
        {
            cv::Point p1 = toPixel(path[i - 1].first, path[i - 1].second);
            cv::Point p2 = toPixel(path[i].first, path[i].second);
            cv::line(image, p1, p2, color, 3, cv::LINE_AA);
        }

        // Draw path points
        for (const auto &[x, y] : path)
        {
            cv::circle(image, toPixel(x, y), 3, color, cv::FILLED);
        }

        return image;
    }

    cv::Mat Visualizer::drawComparison(const Environment &env,
                                       const PlannerResult &shortestPath,
                                       const PlannerResult &safePath)
    {
        cv::Mat image = drawEnvironment(env);

        // Draw shortest path (red - not animal-friendly)
        if (shortestPath.success && shortestPath.path.size() >= 2)
        {
            for (size_t i = 1; i < shortestPath.path.size(); i++)
            {
                cv::Point p1 = toPixel(shortestPath.path[i - 1].first,
                                       shortestPath.path[i - 1].second);
                cv::Point p2 = toPixel(shortestPath.path[i].first,
                                       shortestPath.path[i].second);
                cv::line(image, p1, p2, cv::Scalar(0, 0, 255), 3, cv::LINE_AA);
            }
        }

        // Draw safe path (green - animal-friendly!)
        if (safePath.success && safePath.path.size() >= 2)
        {
            for (size_t i = 1; i < safePath.path.size(); i++)
            {
                cv::Point p1 = toPixel(safePath.path[i - 1].first,
                                       safePath.path[i - 1].second);
                cv::Point p2 = toPixel(safePath.path[i].first,
                                       safePath.path[i].second);
                cv::line(image, p1, p2, cv::Scalar(0, 255, 0), 3, cv::LINE_AA);
            }
        }

        addLegend(image);

        return image;
    }

    cv::Mat Visualizer::drawExploration(const Environment &env,
                                        const std::vector<std::pair<int, int>> &explored,
                                        const std::vector<std::pair<int, int>> &path)
    {
        cv::Mat image = drawEnvironment(env);

        // Draw explored nodes (light blue)
        for (const auto &[x, y] : explored)
        {
            cv::circle(image, toPixel(x, y), 2, cv::Scalar(255, 200, 150), cv::FILLED);
        }

        // Draw final path
        if (path.size() >= 2)
        {
            for (size_t i = 1; i < path.size(); i++)
            {
                cv::Point p1 = toPixel(path[i - 1].first, path[i - 1].second);
                cv::Point p2 = toPixel(path[i].first, path[i].second);
                cv::line(image, p1, p2, cv::Scalar(0, 255, 0), 3, cv::LINE_AA);
            }
        }

        return image;
    }

    void Visualizer::addLegend(cv::Mat &image)
    {
        int x = 10, y = image.rows - 80;

        cv::rectangle(image, cv::Point(x - 5, y - 15),
                      cv::Point(x + 200, y + 65),
                      cv::Scalar(0, 0, 0), cv::FILLED);

        // Shortest path
        cv::line(image, cv::Point(x, y), cv::Point(x + 30, y),
                 cv::Scalar(0, 0, 255), 3);
        cv::putText(image, "Shortest Path", cv::Point(x + 40, y + 5),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255), 1);

        // Safe path
        cv::line(image, cv::Point(x, y + 20), cv::Point(x + 30, y + 20),
                 cv::Scalar(0, 255, 0), 3);
        cv::putText(image, "Animal-Safe Path", cv::Point(x + 40, y + 25),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255), 1);

        // Disturbance zone
        cv::rectangle(image, cv::Point(x, y + 35), cv::Point(x + 30, y + 50),
                      cv::Scalar(80, 180, 200), cv::FILLED);
        cv::putText(image, "Disturbance Zone", cv::Point(x + 40, y + 47),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255), 1);
    }

    void Visualizer::save(const cv::Mat &image, const std::string &filename)
    {
        cv::imwrite(filename, image);
    }

} // namespace planner