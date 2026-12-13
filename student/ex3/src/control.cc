/*
 * File name: control.cc
 * Date:      2018-11-27
 * Author:    Miroslav Kulich
 */
#include "control.h"

#include <unistd.h> //usleep
#include <cmath>
#include <fstream>
#include <vector>

#include "canvas.h"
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

    double normalizeAngleRadians(double angleRadians) {
        return std::atan2(std::sin(angleRadians), std::cos(angleRadians));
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

        if (sensorConfig.valid && sensorConfig.maxRange > 0.0) {
            double sensorWorldX = 0.0;
            double sensorWorldY = 0.0;
            computeSensorWorldPosition(pose, sensorConfig, sensorWorldX, sensorWorldY);
            const int sensorGridX = map.worldToGridX(sensorWorldX);
            const int sensorGridY = map.worldToGridY(sensorWorldY);
            if (map.inBounds(sensorGridX, sensorGridY)) {
                canvas.setLaserFov(sensorGridX,
                                   sensorGridY,
                                   sensorConfig.maxRange / kCellSize,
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
      explorationFinished(false) {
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
bool CControl::getLatestPose(CPose &outPose) {
    std::lock_guard<std::mutex> stateLock(stateMtx);
    if (!hasLatestPose) {
        return false;
    }
    outPose = latestPose;
    return true;
}

/// ----------------------------------------------------------------------------
void CControl::setPlan(const std::vector<std::pair<int, int> > &plan,
                       const std::vector<std::pair<int, int> > &frontiers,
                       bool explorationDone) {
    std::lock_guard<std::mutex> stateLock(stateMtx);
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

    bool active = !quit;
    bool hasPose = false;
    bool hasTraceOrigin = false;
    bool explorationDone = false;
    bool stoppedAtEnd = false;
    unsigned long seenPlanVersion = 0;
    std::size_t waypointIndex = 0;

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
            if (robot.getLaserSensorData(scan) && hasPose) {
                updateMap(pose, scan);
                if (consumePlanUpdate(currentPath, currentFrontiers, seenPlanVersion, explorationDone)) {
                    waypointIndex = (currentPath.size() > 1) ? 1 : 0;
                    stoppedAtEnd = false;
                    drawPathLines(canvas, map, currentPath, Color::Red);
                }
                renderMapAndPlan(canvas, map, pose, laserSensorConfiguration, currentPath, currentFrontiers);
            }
            hasFreshData = true;

            if (hasPose) {
                followCurrentPath(snd, pose, currentPath, waypointIndex, explorationDone, stoppedAtEnd);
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
void CControl::stopRobotOnce(bool &stoppedAtEnd, const char *message) {
    if (!stoppedAtEnd) {
        robot.setVelocities(0.0, 0.0);
        stoppedAtEnd = true;
        INFO(message);
    }
}

/// ----------------------------------------------------------------------------
void CControl::followCurrentPath(SNDNavigation &snd,
                                 const CPose &pose,
                                 const std::vector<std::pair<int, int> > &path,
                                 std::size_t &waypointIndex,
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
    if (!isFinalWaypoint || distanceToTarget >= kGoalProximity) {
        const double targetHeading = std::atan2(targetWorldY - pose.y, targetWorldX - pose.x);
        snd.GoTo(targetWorldX, targetWorldY, targetHeading, isFinalWaypoint);
        return;
    }

    if (explorationDone) {
        stopRobotOnce(stoppedAtEnd, "Exploration complete.");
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

    const double maxHitRange = laserSensorConfiguration.maxRange - kMaxRangeMargin;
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
            beamRange = laserSensorConfiguration.maxRange;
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
