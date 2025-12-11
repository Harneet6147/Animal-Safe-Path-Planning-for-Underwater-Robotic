#ifndef INTERACTIVE_PLANNER_HPP
#define INTERACTIVE_PLANNER_HPP

#include "environment.hpp"
#include "planner.hpp"
#include "visualizer.hpp"
#include <opencv2/opencv.hpp>
#include <memory>

namespace planner
{

    enum class EditMode
    {
        MOVE_START,
        MOVE_GOAL,
        ADD_ANIMAL,
        MOVE_ANIMAL,
        DELETE_ANIMAL,
        ADD_OBSTACLE,
        NONE
    };

    enum class AnimalType
    {
        SEA_TURTLE,  // HIGH sensitivity
        FISH_SCHOOL, // MEDIUM sensitivity
        WHALE,       // CRITICAL sensitivity
        OCTOPUS,     // MEDIUM sensitivity
        SEA_OTTER,   // HIGH sensitivity
        MORAY_EEL    // LOW sensitivity
    };

    class InteractivePlanner
    {
    public:
        InteractivePlanner(int width, int height, int scale = 8);

        // Run the interactive interface
        void run();

        // Mouse callback handler (must be static for OpenCV)
        static void mouseCallback(int event, int x, int y, int flags, void *userdata);

        // Handle mouse events
        void handleMouseEvent(int event, int x, int y, int flags);

    private:
        Environment env_;
        Visualizer viz_;
        int scale_;
        EditMode currentMode_;
        AnimalType selectedAnimalType_;

        // Current visualization
        cv::Mat displayImage_;

        // UI state
        int selectedAnimalIdx_;
        bool draggingAnimal_;
        bool draggingStart_;
        bool draggingGoal_;
        bool needsReplan_;

        // Pan and zoom state
        bool isPanning_;
        cv::Point lastPanPoint_;
        double panOffsetX_;
        double panOffsetY_;
        double zoomLevel_; // 1.0 = normal, >1 = zoomed in

        // Current path
        PlannerResult currentPath_;
        PlannerResult shortestPath_;
        double disturbanceWeight_;
        bool showShortestPath_;
        bool showExploration_;

        // Convert pixel to grid coordinates
        std::pair<double, double> pixelToGrid(int px, int py) const;

        // Convert grid to pixel coordinates
        std::pair<int, int> gridToPixel(double gx, double gy) const;

        // Update the display
        void updateDisplay();

        // Recompute path
        void replan();

        // Find animal near click position
        int findAnimalAtPosition(int x, int y);

        // Draw UI panel
        void drawControlPanel(cv::Mat &image);

        // Draw mode indicator
        void drawModeIndicator(cv::Mat &image);

        // Draw statistics
        void drawStatistics(cv::Mat &image);

        // Get animal info by type
        static Animal createAnimal(AnimalType type, double x, double y);
        static std::string getAnimalName(AnimalType type);
        static Sensitivity getAnimalSensitivity(AnimalType type);
        static double getAnimalRadius(AnimalType type);
    };

} // namespace planner

#endif // INTERACTIVE_PLANNER_HPP