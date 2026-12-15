#pragma once

#include <cstddef>

constexpr bool kIsSimulation = false;
constexpr bool kExplorationOnly = false;

// Occupancy grid dimensions
constexpr double kCellSize = 0.05;
constexpr int kSimulationGridWidth = 300;
constexpr int kSimulationGridHeight = 300;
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
constexpr double kSimulationLaserMaxRange = 5.0;
constexpr double kRealWorldLaserMaxRange = 5.0;
constexpr double kLaserAngleRangeDegrees = 180.0;

// Map constants
constexpr int kStraightCost = 10;
constexpr int kDiagonalCost = 14;

// Exploration & path-following parameters
constexpr int kRobotInflationRadiusCells = 4;
constexpr std::size_t kMinFrontierSize = 3;
constexpr double kWaypointProximity = 0.25;
constexpr double kGoalProximity = 0.20;
constexpr int kExplorationSleepUs = 1500000;

// Cylinder detection & push parameters
constexpr double kPushTargetWorldX = 8.0;
constexpr double kPushTargetWorldY = 8.0;
constexpr double kCylinderRadius = 0.4;
constexpr double kCylinderJumpDistance = 0.12;
constexpr std::size_t kCylinderMinPoints = 6;
constexpr double kCylinderMinChordLength = 0.25;
constexpr double kCylinderMaxChordMargin = 0.08;
constexpr double kCylinderMaxRmsError = 0.03;
constexpr double kCylinderMinConvexityBulge = 0.02;
constexpr double kCylinderMatchDistance = 0.25;
constexpr int kCylinderConfirmScans = 4;
constexpr double kPushApproachDistance = 0.75;
constexpr double kApproachReachTolerance = 0.13;
constexpr double kApproachGoalProximity = 0.06;
constexpr double kApproachBackOffDistance = 0.28;
constexpr double kApproachBackOffSpeed = 0.18;
constexpr double kCylinderGoalTolerance = 0.12;
constexpr double kPushContactDistance = 0.48;
constexpr double kAlignHeadingGain = 1.4;
constexpr double kAlignMaxAngularVel = 0.55;
constexpr double kAlignAngleTolerance = 0.06;
constexpr double kAlignAbortDistanceMultiplier = 2.5;
constexpr double kPushLinearVel = 0.25;
constexpr double kPushHeadingGain = 1.6;
constexpr double kPushMaxAngularVel = 0.40;
constexpr double kPushCrossTrackGain = 1.2;
constexpr double kPushMaxCrossTrackAngle = 0.14;
constexpr double kPushOrbitFadeDistance = 0.35;
constexpr double kPushRotateInPlaceThreshold = 0.40;
constexpr double kApproachCylinderTrackMargin = 0.50;
constexpr double kPushCylinderTrackMargin = 0.40;
constexpr double kPushMaxLateralOffset = 0.45;
constexpr double kPushMinForwardCylinderOffset = 0.12;
constexpr double kTargetCrossHalfSizeCells = 5.0;

// Dynamically Calculate Parameters
constexpr int kGridWidth = kIsSimulation ? kSimulationGridWidth : kRealWorldGridWidth;
constexpr int kGridHeight = kIsSimulation ? kSimulationGridHeight : kRealWorldGridHeight;
constexpr double kLaserMaxRange =
    kIsSimulation ? kSimulationLaserMaxRange : kRealWorldLaserMaxRange;
constexpr double kMaxLaserHalfAngleRadians =
    (kLaserAngleRangeDegrees * 0.5) * (3.14159265358979323846 / 180.0);
