#ifndef VISUALIZER_HPP
#define VISUALIZER_HPP

#include "environment.hpp"
#include "planner.hpp"
#include <opencv2/opencv.hpp>

namespace planner
{

    class Visualizer
    {
    public:
        Visualizer(int scale = 8); // Pixels per grid cell

        // Draw full environment with cost map
        cv::Mat drawEnvironment(const Environment &env);

        // Draw path on environment
        cv::Mat drawPath(const Environment &env,
                         const std::vector<std::pair<int, int>> &path,
                         const cv::Scalar &color = cv::Scalar(0, 255, 0));

        // Draw comparison of two paths (shortest vs safe)
        cv::Mat drawComparison(const Environment &env,
                               const PlannerResult &shortestPath,
                               const PlannerResult &safePath);

        // Draw explored nodes (for algorithm visualization)
        cv::Mat drawExploration(const Environment &env,
                                const std::vector<std::pair<int, int>> &explored,
                                const std::vector<std::pair<int, int>> &path);

        // Add legend to image
        void addLegend(cv::Mat &image);

        // Save visualization
        void save(const cv::Mat &image, const std::string &filename);

    private:
        int scale_;

        // Convert grid coords to pixel coords
        cv::Point toPixel(int x, int y) const;
        cv::Point toPixel(double x, double y) const;

        // Draw animals with sensitivity zones
        void drawAnimals(cv::Mat &image, const Environment &env);

        // Draw obstacles
        void drawObstacles(cv::Mat &image, const Environment &env);

        // Draw start and goal
        void drawEndpoints(cv::Mat &image, const Environment &env);

        // Color map for disturbance cost
        cv::Scalar costToColor(double cost, double maxCost) const;

        // Get color for sensitivity level
        cv::Scalar sensitivityColor(Sensitivity s) const;
    };

} // namespace planner

#endif // VISUALIZER_HPP