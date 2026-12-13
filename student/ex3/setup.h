#pragma once

#include <cstddef>

constexpr bool kIsSimulation = true;

// Occupancy grid dimensions
constexpr double kCellSize = 0.05;
constexpr int kSimulationGridWidth = 200;
constexpr int kSimulationGridHeight = 200;
constexpr int kRealWorldGridWidth = 400;
constexpr int kRealWorldGridHeight = 400;

// Occupancy grid log-odds update parameters
constexpr double kDeltaOccupiedProbability = 0.75;
constexpr double kDeltaFreeProbability = 0.35;
constexpr double kLogOddsMin = -5.0;
constexpr double kLogOddsMax = 5.0;

// Occupancy classification thresholds in [0, 1]
constexpr double kFreeThreshold = 0.40;
constexpr double kOccupiedThreshold = 0.65;

// Laser scan filtering thresholds [m, deg]
constexpr double kMinLaserRange = 0.05;
constexpr double kMaxRangeMargin = 0.05;
constexpr double kLaserAngleRangeDegrees = 270.0;

// Map constants
constexpr int kStraightCost = 10;
constexpr int kDiagonalCost = 14;

// Exploration & path-following parameters
constexpr int kRobotInflationRadiusCells = 4;
constexpr std::size_t kMinFrontierSize = 3;
constexpr double kWaypointProximity = 0.25;
constexpr double kGoalProximity = 0.20;
constexpr int kExplorationSleepUs = 1500000;

// Dynamically Calculate Parameters
constexpr int kGridWidth = kIsSimulation ? kSimulationGridWidth : kRealWorldGridWidth;
constexpr int kGridHeight = kIsSimulation ? kSimulationGridHeight : kRealWorldGridHeight;
constexpr double kMaxLaserHalfAngleRadians =
    (kLaserAngleRangeDegrees * 0.5) * (3.14159265358979323846 / 180.0);
