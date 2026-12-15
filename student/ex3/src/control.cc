/*
 * File name: control.cc
 * Date:      2018-11-27
 * Author:    Miroslav Kulich
 */
#include "control.h"

#include <unistd.h> //usleep
#include <algorithm>
#include <cmath>
#include <fstream>
#include <vector>

#include "imr-h/logging.h"
#include "imr-h/imr_exceptions.h"
#include "../setup.h"


using namespace imr;

namespace {
    void printConfiguration(const CLaserSensorConfiguration & config, bool result) {
        std::cout << "Result " << result << std::endl;
        std::cout << "Range " << config.maxRange << std::endl;
        std::cout << "Angle resolution " << config.angularResolution << std::endl;
        std::cout << "Min angle " << config.minAngle << std::endl;
        std::cout << "Count " << config.scanSampleCount << std::endl;
        std::cout << "Frequency " << config.frequency << std::endl;
    }

    struct SensorPoint2D {
        double x;
        double y;

        SensorPoint2D(double px, double py) : x(px), y(py) {}
    };

    bool fitKnownRadiusCircle(const std::vector<SensorPoint2D> &cluster,
                              double targetRadius,
                              double &centerX,
                              double &centerY,
                              double &rmsError) {
        if (cluster.size() < kCylinderMinPoints) {
            return false;
        }

        const SensorPoint2D &firstPoint = cluster.front();
        const SensorPoint2D &lastPoint = cluster.back();
        const double chordDx = lastPoint.x - firstPoint.x;
        const double chordDy = lastPoint.y - firstPoint.y;
        const double chordLength = std::hypot(chordDx, chordDy);

        if (chordLength < kCylinderMinChordLength ||
            chordLength > 2.0 * targetRadius + kCylinderMaxChordMargin) {
            return false;
        }

        const double midpointX = 0.5 * (firstPoint.x + lastPoint.x);
        const double midpointY = 0.5 * (firstPoint.y + lastPoint.y);
        const double halfChord = 0.5 * chordLength;
        const double clampedHalfChord = std::min(halfChord, targetRadius);
        const double sagittaToCenter = std::sqrt(
            std::max(0.0, targetRadius * targetRadius - clampedHalfChord * clampedHalfChord));

        double normalX = -chordDy / chordLength;
        double normalY = chordDx / chordLength;
        if (normalX * midpointX + normalY * midpointY < 0.0) {
            normalX = -normalX;
            normalY = -normalY;
        }

        const SensorPoint2D &middlePoint = cluster[cluster.size() / 2];
        const double bulgeTowardSensor =
            -((middlePoint.x - midpointX) * normalX + (middlePoint.y - midpointY) * normalY);
        if (bulgeTowardSensor < kCylinderMinConvexityBulge) {
            return false;
        }

        centerX = midpointX + sagittaToCenter * normalX;
        centerY = midpointY + sagittaToCenter * normalY;

        double squaredErrorSum = 0.0;
        for (std::size_t index = 0; index < cluster.size(); ++index) {
            const double distToCenter = std::hypot(cluster[index].x - centerX, cluster[index].y - centerY);
            const double radialError = distToCenter - targetRadius;
            squaredErrorSum += radialError * radialError;
        }
        rmsError = std::sqrt(squaredErrorSum / static_cast<double>(cluster.size()));
        return rmsError <= kCylinderMaxRmsError;
    }

    double normalizeAngleRadians(double angleRadians) {
        return std::atan2(std::sin(angleRadians), std::cos(angleRadians));
    }

    double clampValue(double value, double minValue, double maxValue) {
        return std::max(minValue, std::min(maxValue, value));
    }

    void drawCylinderCircle(CCanvas &canvas,
                            const CMapGrid &map,
                            double worldX,
                            double worldY) {
        const int cylinderGridX = map.worldToGridX(worldX);
        const int cylinderGridY = map.worldToGridY(worldY);
        if (map.inBounds(cylinderGridX, cylinderGridY)) {
            canvas.setCylinderCircle(
                cylinderGridX, cylinderGridY, kCylinderRadius / kCellSize, Color::Magenta);
        }
    }

    bool hasFrontContactReturn(const CLaserScan &scan,
                               const CLaserSensorConfiguration &sensorConfig) {
        if (!scan.valid || scan.range.empty() || !sensorConfig.valid) {
            return false;
        }
        const double maxContactRange = kPushContactDistance + kCylinderRadius;
        for (std::size_t beamIndex = 0; beamIndex < scan.range.size(); ++beamIndex) {
            const double relativeAngle = normalizeAngleRadians(
                sensorConfig.minAngle +
                static_cast<double>(beamIndex) * sensorConfig.angularResolution);
            if (std::abs(relativeAngle) > 0.45) {
                continue;
            }
            const double beamRange = scan.range[beamIndex];
            if (std::isfinite(beamRange) && beamRange >= 0.0 && beamRange <= maxContactRange) {
                return true;
            }
        }
        return false;
    }

    bool isFrontObstacleTooClose(const CLaserScan &scan,
                                 const CLaserSensorConfiguration &sensorConfig,
                                 double minClearance) {
        if (!scan.valid || scan.range.empty() || !sensorConfig.valid) {
            return false;
        }
        bool hasRearClearance = true;
        bool hasFrontHitTooClose = false;
        for (std::size_t beamIndex = 0; beamIndex < scan.range.size(); ++beamIndex) {
            const double relativeAngle = normalizeAngleRadians(
                sensorConfig.minAngle +
                static_cast<double>(beamIndex) * sensorConfig.angularResolution);
            const double beamRange = scan.range[beamIndex];
            if (!std::isfinite(beamRange) || beamRange < 0.0) {
                continue;
            }
            if (std::abs(relativeAngle) <= 1.35) {
                if (beamRange < minClearance) {
                    hasFrontHitTooClose = true;
                }
            } else if (std::abs(relativeAngle) >= 1.8 && beamRange < minClearance) {
                hasRearClearance = false;
            }
        }
        return hasFrontHitTooClose && hasRearClearance;
    }

    void computeSensorWorldPosition(const CPose &pose,
                                    const CLaserSensorConfiguration &sensorConfig,
                                    double &sensorWorldX,
                                    double &sensorWorldY) {
        const double cosHeading = std::cos(pose.heading);
        const double sinHeading = std::sin(pose.heading);
        sensorWorldX = pose.x + sensorConfig.x * cosHeading - sensorConfig.y * sinHeading;
        sensorWorldY = pose.y + sensorConfig.x * sinHeading + sensorConfig.y * cosHeading;
    }

    void drawRobotPose(CCanvas &canvas,
                       const CMapGrid &map,
                       const CPose &pose,
                       const CLaserSensorConfiguration &sensorConfig) {
        const int robotGridX = map.worldToGridX(pose.x);
        const int robotGridY = map.worldToGridY(pose.y);
        if (map.inBounds(robotGridX, robotGridY)) {
            canvas.drawPixel(robotGridX, robotGridY, Color::Green);
            canvas.setRobotCircle(robotGridX, robotGridY, kRobotInflationRadiusCells, Color::Green);
        }

        if (sensorConfig.valid && kLaserMaxRange > 0.0) {
            double sensorWorldX = 0.0;
            double sensorWorldY = 0.0;
            computeSensorWorldPosition(pose, sensorConfig, sensorWorldX, sensorWorldY);
            const int sensorGridX = map.worldToGridX(sensorWorldX);
            const int sensorGridY = map.worldToGridY(sensorWorldY);
            if (map.inBounds(sensorGridX, sensorGridY)) {
                canvas.setLaserFov(sensorGridX,
                                   sensorGridY,
                                   kLaserMaxRange / kCellSize,
                                   pose.heading,
                                   kMaxLaserHalfAngleRadians,
                                   Color::Cyan);
            }
        }
    }

    void appendRobotTrace(CCanvas &canvas,
                          const CMapGrid &map,
                          const CPose &pose,
                          bool &hasTraceOrigin,
                          std::pair<int, int> &lastTraceCell) {
        const int robotGridX = map.worldToGridX(pose.x);
        const int robotGridY = map.worldToGridY(pose.y);
        if (!map.inBounds(robotGridX, robotGridY)) {
            return;
        }
        if (!hasTraceOrigin) {
            lastTraceCell = std::make_pair(robotGridX, robotGridY);
            hasTraceOrigin = true;
            return;
        }
        if (robotGridX != lastTraceCell.first || robotGridY != lastTraceCell.second) {
            canvas.drawLine(lastTraceCell.first, lastTraceCell.second,
                            robotGridX, robotGridY, Color::Blue);
            lastTraceCell = std::make_pair(robotGridX, robotGridY);
        }
    }

    void drawCellList(CCanvas &canvas,
                      const CMapGrid &map,
                      const std::vector<std::pair<int, int> > &cells,
                      Color color) {
        for (std::size_t index = 0; index < cells.size(); ++index) {
            if (map.inBounds(cells[index].first, cells[index].second)) {
                canvas.drawPixel(cells[index].first, cells[index].second, color);
            }
        }
    }

    void drawPathLines(CCanvas &canvas,
                       const CMapGrid &map,
                       const std::vector<std::pair<int, int> > &path,
                       Color color) {
        canvas.clearLines(color);
        for (std::size_t index = 0; index + 1 < path.size(); ++index) {
            const std::pair<int, int> &fromCell = path[index];
            const std::pair<int, int> &toCell = path[index + 1];
            if (map.inBounds(fromCell.first, fromCell.second) &&
                map.inBounds(toCell.first, toCell.second)) {
                canvas.drawLine(fromCell.first, fromCell.second, toCell.first, toCell.second, color);
            }
        }
    }

    void renderMapAndPlan(CCanvas &canvas,
                          CMapGrid &map,
                          const CPose &pose,
                          const CLaserSensorConfiguration &sensorConfig,
                          const std::vector<std::pair<int, int> > &path,
                          const std::vector<std::pair<int, int> > &frontiers) {
        {
            std::lock_guard<std::mutex> mapLock(map.getMutex());
            canvas.draw(map);
        }
        drawCellList(canvas, map, frontiers, Color::Orange);
        if (!path.empty()) {
            const std::pair<int, int> &goalCell = path.back();
            if (map.inBounds(goalCell.first, goalCell.second)) {
                canvas.drawPixel(goalCell.first, goalCell.second, Color::Red);
            }
        }
        drawRobotPose(canvas, map, pose, sensorConfig);
    }
}

/// ----------------------------------------------------------------------------
/// Class CControl

/// ----------------------------------------------------------------------------
CControl::CControl(CMapGrid &map)
    : quit(false),
      map(map),
      hasLatestPose(false),
      planVersion(0),
      explorationFinished(false),
      missionState(MissionState::EXPLORE),
      hasCylinderPosition(false),
      cylinderWorldX(0.0),
      cylinderWorldY(0.0) {
}

/// ----------------------------------------------------------------------------
CControl::~CControl() {
    stop();
}

/// ----------------------------------------------------------------------------
void CControl::stop(void) {
    std::lock_guard<std::mutex> quitLock(mtx);
    quit = true;
}

/// ----------------------------------------------------------------------------
MissionState CControl::getMissionState() {
    std::lock_guard<std::mutex> stateLock(stateMtx);
    return missionState;
}

/// ----------------------------------------------------------------------------
void CControl::setMissionState(MissionState newState) {
    if (kExplorationOnly && newState != MissionState::EXPLORE) {
        return;
    }
    std::lock_guard<std::mutex> stateLock(stateMtx);
    missionState = newState;
}

/// ----------------------------------------------------------------------------
void CControl::setCylinderPosition(double worldX, double worldY) {
    std::lock_guard<std::mutex> stateLock(stateMtx);
    hasCylinderPosition = true;
    cylinderWorldX = worldX;
    cylinderWorldY = worldY;
}

/// ----------------------------------------------------------------------------
bool CControl::getCylinderPosition(double &worldX, double &worldY) {
    std::lock_guard<std::mutex> stateLock(stateMtx);
    if (!hasCylinderPosition) {
        return false;
    }
    worldX = cylinderWorldX;
    worldY = cylinderWorldY;
    return true;
}

/// ----------------------------------------------------------------------------
bool CControl::getLatestPose(CPose &outPose) {
    std::lock_guard<std::mutex> stateLock(stateMtx);
    if (!hasLatestPose) {
        return false;
    }
    outPose = latestPose;
    return true;
}

/// ----------------------------------------------------------------------------
bool CControl::computeApproachTarget(double cylinderWorldX,
                                     double cylinderWorldY,
                                     double &stagingWorldX,
                                     double &stagingWorldY) {
    const double deltaX = kPushTargetWorldX - cylinderWorldX;
    const double deltaY = kPushTargetWorldY - cylinderWorldY;
    const double distToTarget = std::hypot(deltaX, deltaY);
    if (distToTarget < kCylinderGoalTolerance) {
        return false;
    }

    const double unitPushX = deltaX / distToTarget;
    const double unitPushY = deltaY / distToTarget;
    stagingWorldX = cylinderWorldX - kPushApproachDistance * unitPushX;
    stagingWorldY = cylinderWorldY - kPushApproachDistance * unitPushY;
    return true;
}

/// ----------------------------------------------------------------------------
void CControl::setPlan(const std::vector<std::pair<int, int> > &plan,
                       const std::vector<std::pair<int, int> > &frontiers,
                       bool explorationDone,
                       MissionState expectedState) {
    std::lock_guard<std::mutex> stateLock(stateMtx);
    if (missionState != expectedState) {
        return;
    }
    sharedPlan = plan;
    sharedFrontiers = frontiers;
    explorationFinished = explorationDone;
    ++planVersion;
}

/// ----------------------------------------------------------------------------
bool CControl::consumePlanUpdate(std::vector<std::pair<int, int> > &outPlan,
                                 std::vector<std::pair<int, int> > &outFrontiers,
                                 unsigned long &lastVersion,
                                 bool &done) {
    std::lock_guard<std::mutex> stateLock(stateMtx);
    if (planVersion == lastVersion) {
        return false;
    }
    outPlan = sharedPlan;
    outFrontiers = sharedFrontiers;
    done = explorationFinished;
    lastVersion = planVersion;
    return true;
}

/// - public method ---------------------------------------------------------
void CControl::main(void) {
    CRobotClientConfiguration config;
    config.waitForInitialization = true;

    if (kIsSimulation) {
        robot.enableRequestResponseServices();
    } else {
        robot.setAsyncMode();
    }

    if (!robot.initialize(&config)) {
        std::cerr << "Failed to initialize robot!" << std::endl;
        return;
    }

    std::cerr << "Robot initialized." << std::endl;

    const bool configLoaded = robot.getLaserSensorConfiguration(laserSensorConfiguration);
    printConfiguration(laserSensorConfiguration, configLoaded);

    imr::CCanvas &canvas = imr::CCanvas::getInstance();
    {
        std::lock_guard<std::mutex> mapLock(map.getMutex());
        canvas.draw(map);
    }
    const int targetGridX = map.worldToGridX(kPushTargetWorldX);
    const int targetGridY = map.worldToGridY(kPushTargetWorldY);
    if (map.inBounds(targetGridX, targetGridY)) {
        canvas.setTargetCross(targetGridX, targetGridY, kTargetCrossHalfSizeCells, Color::Red);
    }

    bool active = !quit;
    bool hasPose = false;
    bool hasOdometryOffset = kIsSimulation;
    double odometryOffsetX = 0.0;
    double odometryOffsetY = 0.0;
    bool hasTraceOrigin = false;
    bool explorationDone = false;
    bool stoppedAtEnd = false;
    unsigned long seenPlanVersion = 0;
    std::size_t waypointIndex = 0;
    int cylinderConfirmCount = 0;
    double lastCandidateX = 0.0;
    double lastCandidateY = 0.0;

    CPose pose;
    CLaserScan scan;
    SNDNavigation snd(robot);
    std::pair<int, int> lastTraceCell(0, 0);
    std::vector<std::pair<int, int> > currentPath;
    std::vector<std::pair<int, int> > currentFrontiers;

    while (active) {
        bool hasFreshData = false;
        if (robot.isFresh(ROBOT_DATA_ODOMETRY)) {
            if (robot.getOdometry(pose)) {
                if (!hasOdometryOffset) {
                    odometryOffsetX = -pose.x;
                    odometryOffsetY = -pose.y;
                    hasOdometryOffset = true;
                    snd.setOdometryOffset(odometryOffsetX, odometryOffsetY);
                    INFO("Applied initial real-world odometry offset ["
                         << odometryOffsetX << ", " << odometryOffsetY << "].");
                }
                pose.x += odometryOffsetX;
                pose.y += odometryOffsetY;
                hasPose = true;
                {
                    std::lock_guard<std::mutex> stateLock(stateMtx);
                    latestPose = pose;
                    hasLatestPose = true;
                }
                appendRobotTrace(canvas, map, pose, hasTraceOrigin, lastTraceCell);
                drawRobotPose(canvas, map, pose, laserSensorConfiguration);
            }
            hasFreshData = true;
        }
        if (robot.isFresh(ROBOT_DATA_LASER)) {
            const bool gotScan = robot.getLaserSensorData(scan);
            hasFreshData = true;

            if (hasPose) {
                const MissionState currentState = getMissionState();
                switch (currentState) {
                    case MissionState::EXPLORE:
                        if (gotScan) {
                            updateMap(pose, scan);
                            if (consumePlanUpdate(currentPath, currentFrontiers, seenPlanVersion, explorationDone)) {
                                waypointIndex = (currentPath.size() > 1) ? 1 : 0;
                                stoppedAtEnd = false;
                                drawPathLines(canvas, map, currentPath, Color::Red);
                            }
                            renderMapAndPlan(canvas, map, pose, laserSensorConfiguration, currentPath, currentFrontiers);

                            if (tryConfirmAndStartApproach(
                                    pose, scan, canvas, cylinderConfirmCount, lastCandidateX, lastCandidateY)) {
                                clearActivePlanAndStop(canvas, currentPath, currentFrontiers, waypointIndex);
                                break;
                            }
                        }
                        followCurrentPath(
                            snd, pose, currentPath, waypointIndex, kGoalProximity, explorationDone, stoppedAtEnd);
                        break;

                    case MissionState::APPROACH_CYLINDER:
                        handleApproachState(snd,
                                            pose,
                                            scan,
                                            gotScan,
                                            canvas,
                                            currentPath,
                                            currentFrontiers,
                                            seenPlanVersion,
                                            waypointIndex,
                                            explorationDone,
                                            stoppedAtEnd);
                        break;

                    case MissionState::ALIGN_BEHIND:
                        handleAlignBehindState(
                            pose, scan, gotScan, canvas, currentPath, currentFrontiers);
                        break;

                    case MissionState::PUSH:
                        handlePushState(
                            pose, scan, gotScan, canvas, currentPath, currentFrontiers);
                        break;

                    case MissionState::DONE:
                        stopRobotOnce(stoppedAtEnd, "HUGE SUCCESS!");
                        break;
                }
            }

            canvas.redraw();
        }
        if (!hasFreshData) {
            usleep(100000);
        }

        std::lock_guard<std::mutex> quitLock(mtx);
        active = !quit;
    }
}

/// ----------------------------------------------------------------------------
void CControl::clearActivePlanAndStop(CCanvas &canvas,
                                      std::vector<std::pair<int, int> > &currentPath,
                                      std::vector<std::pair<int, int> > &currentFrontiers,
                                      std::size_t &waypointIndex) {
    currentPath.clear();
    currentFrontiers.clear();
    waypointIndex = 0;
    canvas.clearLines(Color::Red);
    robot.setVelocities(0.0, 0.0);
}

/// ----------------------------------------------------------------------------
void CControl::stopRobotOnce(bool &stoppedAtEnd, const char *message) {
    if (!stoppedAtEnd) {
        robot.setVelocities(0.0, 0.0);
        stoppedAtEnd = true;
        INFO(message);
    }
}

/// ----------------------------------------------------------------------------
bool CControl::detectCylinder(const CPose &pose,
                              const CLaserScan &scan,
                              double &worldX,
                              double &worldY) const {
    if (!scan.valid || scan.range.empty() || !laserSensorConfiguration.valid) {
        return false;
    }

    const double maxHitRange = kLaserMaxRange - kMaxRangeMargin;
    const double jumpDistSqLimit = kCylinderJumpDistance * kCylinderJumpDistance;

    std::vector<SensorPoint2D> currentCluster;
    bool clusterTouchesFovBoundary = false;
    bool prevBeamOutOfFov = true;
    bool hasBestCandidate = false;
    double bestCenterSensorX = 0.0;
    double bestCenterSensorY = 0.0;
    double bestRmsError = kCylinderMaxRmsError + 1.0;

    auto evaluateCluster = [&](bool endsAtFovBoundary) {
        if (!clusterTouchesFovBoundary && !endsAtFovBoundary) {
            double centerX = 0.0;
            double centerY = 0.0;
            double rmsError = 0.0;
            if (fitKnownRadiusCircle(currentCluster, kCylinderRadius, centerX, centerY, rmsError) &&
                rmsError < bestRmsError) {
                hasBestCandidate = true;
                bestCenterSensorX = centerX;
                bestCenterSensorY = centerY;
                bestRmsError = rmsError;
            }
        }
        currentCluster.clear();
        clusterTouchesFovBoundary = false;
    };

    for (std::size_t beamIndex = 0; beamIndex < scan.range.size(); ++beamIndex) {
        const double relativeAngle = normalizeAngleRadians(
            laserSensorConfiguration.minAngle +
            static_cast<double>(beamIndex) * laserSensorConfiguration.angularResolution);
        if (std::abs(relativeAngle) > kMaxLaserHalfAngleRadians) {
            evaluateCluster(true);
            prevBeamOutOfFov = true;
            continue;
        }

        const double beamRange = scan.range[beamIndex];
        if (!std::isfinite(beamRange) || beamRange <= kMinLaserRange || beamRange >= maxHitRange) {
            evaluateCluster(false);
            prevBeamOutOfFov = false;
            continue;
        }

        const SensorPoint2D point(
            beamRange * std::cos(relativeAngle), beamRange * std::sin(relativeAngle));
        if (!currentCluster.empty()) {
            const SensorPoint2D &prevPoint = currentCluster.back();
            const double deltaX = point.x - prevPoint.x;
            const double deltaY = point.y - prevPoint.y;
            if (deltaX * deltaX + deltaY * deltaY > jumpDistSqLimit) {
                evaluateCluster(false);
            }
        }
        if (currentCluster.empty()) {
            clusterTouchesFovBoundary = prevBeamOutOfFov;
        }
        prevBeamOutOfFov = false;
        currentCluster.push_back(point);
    }
    evaluateCluster(true);

    if (!hasBestCandidate) {
        return false;
    }

    double sensorWorldX = 0.0;
    double sensorWorldY = 0.0;
    computeSensorWorldPosition(pose, laserSensorConfiguration, sensorWorldX, sensorWorldY);

    const double cosHeading = std::cos(pose.heading);
    const double sinHeading = std::sin(pose.heading);
    worldX = sensorWorldX + bestCenterSensorX * cosHeading - bestCenterSensorY * sinHeading;
    worldY = sensorWorldY + bestCenterSensorX * sinHeading + bestCenterSensorY * cosHeading;
    return true;
}

/// ----------------------------------------------------------------------------
bool CControl::tryConfirmAndStartApproach(const CPose &pose,
                                          const CLaserScan &scan,
                                          CCanvas &canvas,
                                          int &confirmCount,
                                          double &lastCandidateX,
                                          double &lastCandidateY) {
    double detectedX = 0.0;
    double detectedY = 0.0;
    if (!detectCylinder(pose, scan, detectedX, detectedY)) {
        confirmCount = 0;
        canvas.clearCylinderCircle();
        return false;
    }

    drawCylinderCircle(canvas, map, detectedX, detectedY);

    if (confirmCount == 0 ||
        std::hypot(detectedX - lastCandidateX, detectedY - lastCandidateY) <= kCylinderMatchDistance) {
        ++confirmCount;
    } else {
        confirmCount = 1;
    }
    lastCandidateX = detectedX;
    lastCandidateY = detectedY;

    if (confirmCount < kCylinderConfirmScans) {
        return false;
    }

    setCylinderPosition(detectedX, detectedY);
    setMissionState(MissionState::APPROACH_CYLINDER);
    if (getMissionState() != MissionState::APPROACH_CYLINDER) {
        return false;
    }

    INFO("Cylinder confirmed at [" << detectedX << ", " << detectedY << "], switching to APPROACH_CYLINDER.");
    return true;
}

/// ----------------------------------------------------------------------------
void CControl::handleApproachState(SNDNavigation &snd,
                                   const CPose &pose,
                                   const CLaserScan &scan,
                                   bool gotScan,
                                   CCanvas &canvas,
                                   std::vector<std::pair<int, int> > &currentPath,
                                   std::vector<std::pair<int, int> > &currentFrontiers,
                                   unsigned long &seenPlanVersion,
                                   std::size_t &waypointIndex,
                                   bool &explorationDone,
                                   bool &stoppedAtEnd) {
    if (gotScan) {
        updateMap(pose, scan);
        trackCylinderFromScan(pose, scan, canvas, kApproachCylinderTrackMargin);

        if (consumePlanUpdate(currentPath, currentFrontiers, seenPlanVersion, explorationDone)) {
            waypointIndex = (currentPath.size() > 1) ? 1 : 0;
            stoppedAtEnd = false;
            drawPathLines(canvas, map, currentPath, Color::Red);
        }
        renderMapAndPlan(canvas, map, pose, laserSensorConfiguration, currentPath, currentFrontiers);
    }

    double cylinderX = 0.0;
    double cylinderY = 0.0;
    if (getCylinderPosition(cylinderX, cylinderY)) {
        double stagingWorldX = 0.0;
        double stagingWorldY = 0.0;
        if (!computeApproachTarget(cylinderX, cylinderY, stagingWorldX, stagingWorldY)) {
            clearActivePlanAndStop(canvas, currentPath, currentFrontiers, waypointIndex);
            setMissionState(MissionState::DONE);
            return;
        }

        if (std::hypot(stagingWorldX - pose.x, stagingWorldY - pose.y) < kApproachReachTolerance) {
            clearActivePlanAndStop(canvas, currentPath, currentFrontiers, waypointIndex);
            setMissionState(MissionState::ALIGN_BEHIND);
            INFO("Reached staging point [" << stagingWorldX << ", " << stagingWorldY
                                           << "], switching to ALIGN_BEHIND.");
            return;
        }
    }

    if (isFrontObstacleTooClose(scan, laserSensorConfiguration, kApproachBackOffDistance)) {
        robot.setVelocities(-kApproachBackOffSpeed, 0.0);
        return;
    }

    followCurrentPath(
        snd, pose, currentPath, waypointIndex, kApproachGoalProximity, false, stoppedAtEnd);
}

/// ----------------------------------------------------------------------------
bool CControl::trackCylinderFromScan(const CPose &pose,
                                     const CLaserScan &scan,
                                     CCanvas &canvas,
                                     double maxTrackJumpMeters) {
    double detectedX = 0.0;
    double detectedY = 0.0;
    if (!detectCylinder(pose, scan, detectedX, detectedY)) {
        return false;
    }

    if (maxTrackJumpMeters > 0.0) {
        double trackedX = 0.0;
        double trackedY = 0.0;
        if (getCylinderPosition(trackedX, trackedY) &&
            std::hypot(detectedX - trackedX, detectedY - trackedY) > maxTrackJumpMeters) {
            return false;
        }
    }

    setCylinderPosition(detectedX, detectedY);
    drawCylinderCircle(canvas, map, detectedX, detectedY);
    return true;
}

/// ----------------------------------------------------------------------------
bool CControl::computePushControlHeading(double robotX,
                                         double robotY,
                                         double cylinderX,
                                         double cylinderY,
                                         double &outDesiredHeading,
                                         double &outAlongOffset,
                                         double &outLateralOffset) {
    const double deltaX = kPushTargetWorldX - cylinderX;
    const double deltaY = kPushTargetWorldY - cylinderY;
    const double distToTarget = std::hypot(deltaX, deltaY);
    if (distToTarget < kCylinderGoalTolerance) {
        return false;
    }

    const double unitX = deltaX / distToTarget;
    const double unitY = deltaY / distToTarget;
    const double pushHeading = std::atan2(unitY, unitX);

    const double toCylinderDx = cylinderX - robotX;
    const double toCylinderDy = cylinderY - robotY;
    const double distToCylinder = std::hypot(toCylinderDx, toCylinderDy);
    const double headingToCylinder =
        (distToCylinder > 1e-4) ? std::atan2(toCylinderDy, toCylinderDx) : pushHeading;

    outAlongOffset = unitX * toCylinderDx + unitY * toCylinderDy;
    outLateralOffset = -unitY * (robotX - cylinderX) + unitX * (robotY - cylinderY);

    const double orbitScale = std::min(1.0, distToTarget / kPushOrbitFadeDistance);
    const double orbitCorrection = clampValue(
        orbitScale * std::atan(kPushCrossTrackGain * outLateralOffset),
        -kPushMaxCrossTrackAngle,
        kPushMaxCrossTrackAngle);
    outDesiredHeading = normalizeAngleRadians(headingToCylinder - orbitCorrection);
    return true;
}

/// ----------------------------------------------------------------------------
void CControl::handleAlignBehindState(const CPose &pose,
                                      const CLaserScan &scan,
                                      bool gotScan,
                                      CCanvas &canvas,
                                      const std::vector<std::pair<int, int> > &currentPath,
                                      const std::vector<std::pair<int, int> > &currentFrontiers) {
    if (gotScan) {
        updateMap(pose, scan);
        trackCylinderFromScan(pose, scan, canvas, kPushCylinderTrackMargin);
        renderMapAndPlan(canvas, map, pose, laserSensorConfiguration, currentPath, currentFrontiers);
    }

    double cylinderX = 0.0;
    double cylinderY = 0.0;
    if (!getCylinderPosition(cylinderX, cylinderY)) {
        robot.setVelocities(0.0, 0.0);
        setMissionState(MissionState::APPROACH_CYLINDER);
        return;
    }

    double stagingWorldX = 0.0;
    double stagingWorldY = 0.0;
    if (!computeApproachTarget(cylinderX, cylinderY, stagingWorldX, stagingWorldY)) {
        robot.setVelocities(0.0, 0.0);
        setMissionState(MissionState::DONE);
        return;
    }

    const double distToStaging = std::hypot(stagingWorldX - pose.x, stagingWorldY - pose.y);
    if (distToStaging > kAlignAbortDistanceMultiplier * kApproachReachTolerance) {
        robot.setVelocities(0.0, 0.0);
        setMissionState(MissionState::APPROACH_CYLINDER);
        INFO("Drifted from staging point, returning to APPROACH_CYLINDER.");
        return;
    }

    double desiredHeading = 0.0;
    double alongOffset = 0.0;
    double lateralOffset = 0.0;
    if (!computePushControlHeading(
            pose.x, pose.y, cylinderX, cylinderY, desiredHeading, alongOffset, lateralOffset)) {
        robot.setVelocities(0.0, 0.0);
        setMissionState(MissionState::DONE);
        return;
    }

    const double headingError = normalizeAngleRadians(desiredHeading - pose.heading);
    if (std::abs(headingError) <= kAlignAngleTolerance) {
        robot.setVelocities(0.0, 0.0);
        setMissionState(MissionState::PUSH);
        INFO("Aligned behind cylinder, switching to PUSH.");
        return;
    }

    const double angularVel = clampValue(
        kAlignHeadingGain * headingError, -kAlignMaxAngularVel, kAlignMaxAngularVel);
    robot.setVelocities(0.0, angularVel);
}

/// ----------------------------------------------------------------------------
void CControl::handlePushState(const CPose &pose,
                               const CLaserScan &scan,
                               bool gotScan,
                               CCanvas &canvas,
                               const std::vector<std::pair<int, int> > &currentPath,
                               const std::vector<std::pair<int, int> > &currentFrontiers) {
    bool updatedFromLaser = false;
    if (gotScan) {
        updateMap(pose, scan);
        updatedFromLaser = trackCylinderFromScan(pose, scan, canvas, kPushCylinderTrackMargin);
    }

    double cylinderX = 0.0;
    double cylinderY = 0.0;
    if (!getCylinderPosition(cylinderX, cylinderY)) {
        robot.setVelocities(0.0, 0.0);
        setMissionState(MissionState::APPROACH_CYLINDER);
        return;
    }

    if (!updatedFromLaser && gotScan && hasFrontContactReturn(scan, laserSensorConfiguration)) {
        const double toTargetDx = kPushTargetWorldX - cylinderX;
        const double toTargetDy = kPushTargetWorldY - cylinderY;
        const double distToTarget = std::hypot(toTargetDx, toTargetDy);
        if (distToTarget > 1e-6) {
            const double unitX = toTargetDx / distToTarget;
            const double unitY = toTargetDy / distToTarget;
            const double bumperCylX = pose.x + kPushContactDistance * std::cos(pose.heading);
            const double bumperCylY = pose.y + kPushContactDistance * std::sin(pose.heading);
            const double advanceAlongPush =
                unitX * (bumperCylX - cylinderX) + unitY * (bumperCylY - cylinderY);
            if (advanceAlongPush > 0.0) {
                cylinderX = bumperCylX;
                cylinderY = bumperCylY;
                setCylinderPosition(cylinderX, cylinderY);
                drawCylinderCircle(canvas, map, cylinderX, cylinderY);
            }
        }
    }

    if (gotScan) {
        renderMapAndPlan(canvas, map, pose, laserSensorConfiguration, currentPath, currentFrontiers);
    }

    double desiredHeading = 0.0;
    double alongOffset = 0.0;
    double lateralOffset = 0.0;
    if (!computePushControlHeading(
            pose.x, pose.y, cylinderX, cylinderY, desiredHeading, alongOffset, lateralOffset)) {
        robot.setVelocities(0.0, 0.0);
        setMissionState(MissionState::DONE);
        return;
    }

    if (alongOffset < kPushMinForwardCylinderOffset ||
        std::abs(lateralOffset) > kPushMaxLateralOffset) {
        robot.setVelocities(0.0, 0.0);
        setMissionState(MissionState::APPROACH_CYLINDER);
        INFO("Cylinder slipped off push line, returning to APPROACH_CYLINDER.");
        return;
    }

    const double headingError = normalizeAngleRadians(desiredHeading - pose.heading);
    const double angularVel = clampValue(
        kPushHeadingGain * headingError, -kPushMaxAngularVel, kPushMaxAngularVel);
    double linearVel = 0.0;
    if (std::abs(headingError) < kPushRotateInPlaceThreshold) {
        const double alignmentScale = std::max(0.25, std::cos(headingError));
        linearVel = kPushLinearVel * alignmentScale;
    }
    robot.setVelocities(linearVel, angularVel);
}

/// ----------------------------------------------------------------------------
void CControl::followCurrentPath(SNDNavigation &snd,
                                 const CPose &pose,
                                 const std::vector<std::pair<int, int> > &path,
                                 std::size_t &waypointIndex,
                                 double goalProximity,
                                 bool explorationDone,
                                 bool &stoppedAtEnd) {
    if (explorationDone && path.empty()) {
        stopRobotOnce(stoppedAtEnd, "Exploration complete.");
        return;
    }
    if (path.empty() || waypointIndex >= path.size()) {
        return;
    }

    double targetWorldX = map.getPosX(path[waypointIndex].first);
    double targetWorldY = map.getPosY(path[waypointIndex].second);

    while (waypointIndex + 1 < path.size() &&
           std::hypot(targetWorldX - pose.x, targetWorldY - pose.y) < kWaypointProximity) {
        ++waypointIndex;
        targetWorldX = map.getPosX(path[waypointIndex].first);
        targetWorldY = map.getPosY(path[waypointIndex].second);
    }

    const bool isFinalWaypoint = (waypointIndex + 1 == path.size());
    const double distanceToTarget = std::hypot(targetWorldX - pose.x, targetWorldY - pose.y);
    if (!isFinalWaypoint || distanceToTarget >= goalProximity) {
        const double targetHeading = std::atan2(targetWorldY - pose.y, targetWorldX - pose.x);
        snd.GoTo(targetWorldX, targetWorldY, targetHeading, isFinalWaypoint);
        return;
    }

    if (explorationDone) {
        stopRobotOnce(stoppedAtEnd, "Exploration complete.");
    } else {
        robot.setVelocities(0.0, 0.0);
    }
}

/// ----------------------------------------------------------------------------
void CControl::extractRayEndpoints(const CPose &pose,
                                   const CLaserScan &scan,
                                   int &sensorGridX,
                                   int &sensorGridY,
                                   std::vector<RayEndpoint> &rays) const {
    double sensorWorldX = 0.0;
    double sensorWorldY = 0.0;
    computeSensorWorldPosition(pose, laserSensorConfiguration, sensorWorldX, sensorWorldY);
    sensorGridX = map.worldToGridX(sensorWorldX);
    sensorGridY = map.worldToGridY(sensorWorldY);

    rays.clear();
    rays.reserve(scan.range.size());

    const double maxHitRange = kLaserMaxRange - kMaxRangeMargin;
    for (std::size_t beamIndex = 0; beamIndex < scan.range.size(); ++beamIndex) {
        const double relativeAngle = normalizeAngleRadians(
            laserSensorConfiguration.minAngle +
            static_cast<double>(beamIndex) * laserSensorConfiguration.angularResolution);
        if (std::abs(relativeAngle) > kMaxLaserHalfAngleRadians) {
            continue;
        }

        double beamRange = scan.range[beamIndex];
        if (!std::isfinite(beamRange) || beamRange <= kMinLaserRange) {
            continue;
        }
        const bool isObstacleHit = (beamRange < maxHitRange);
        if (!isObstacleHit) {
            beamRange = kLaserMaxRange;
        }

        const double worldBeamAngle = pose.heading + relativeAngle;
        const double endpointWorldX = sensorWorldX + beamRange * std::cos(worldBeamAngle);
        const double endpointWorldY = sensorWorldY + beamRange * std::sin(worldBeamAngle);
        rays.push_back(RayEndpoint(
            map.worldToGridX(endpointWorldX), map.worldToGridY(endpointWorldY), isObstacleHit));
    }
}

/// ----------------------------------------------------------------------------
void CControl::updateMap(const CPose &pose, const CLaserScan &scan) {
    if (!scan.valid || scan.range.empty() || !laserSensorConfiguration.valid) {
        return;
    }

    int sensorGridX = 0;
    int sensorGridY = 0;
    std::vector<RayEndpoint> rays;
    extractRayEndpoints(pose, scan, sensorGridX, sensorGridY, rays);

    std::lock_guard<std::mutex> mapLock(map.getMutex());
    map.beginScan();

    // Pass 1: mark obstacle hit endpoints first so they take priority over grazing free rays
    for (std::size_t index = 0; index < rays.size(); ++index) {
        if (rays[index].isObstacleHit) {
            map.markOccupiedCell(rays[index].cellX, rays[index].cellY);
        }
    }

    // Pass 2: clear free space along every ray
    for (std::size_t index = 0; index < rays.size(); ++index) {
        map.updateCells(sensorGridX, sensorGridY, rays[index].cellX, rays[index].cellY, 0.0);
    }
}

/* end of robot.cc */
