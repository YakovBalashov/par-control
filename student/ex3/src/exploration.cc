/*
 * File name: exploration.cc
 * Date:      2016-09-27
 * Author:    Miroslav Kulich
 */

#include <unistd.h> //usleep
#include <cmath>
#include <cstddef>
#include <queue>
#include <utility>
#include <vector>

#include "../setup.h"
#include "exploration.h"
#include "logging.h"

using namespace imr;

namespace {
    const int kCardinalDeltaX[4] = {1, -1, 0, 0};
    const int kCardinalDeltaY[4] = {0, 0, 1, -1};

    std::size_t cellIndex(int x, int y, int width) {
        return static_cast<std::size_t>(y * width + x);
    }

    bool isCellFree(double cellValue) {
        return cellValue <= kFreeThreshold;
    }

    bool isCellUnknown(double cellValue) {
        return cellValue > kFreeThreshold && cellValue < kOccupiedThreshold;
    }

    std::pair<int, int> findNearestSafeStartCell(const CMapGrid &rawMap,
                                                 const CMapGrid &inflatedMap,
                                                 int startGridX,
                                                 int startGridY) {
        if (!rawMap.inBounds(startGridX, startGridY)) {
            return std::make_pair(-1, -1);
        }
        if (isCellFree(inflatedMap.getCell(startGridX, startGridY))) {
            return std::make_pair(startGridX, startGridY);
        }

        const int width = rawMap.getWidth();
        const int height = rawMap.getHeight();
        std::vector<bool> visited(static_cast<std::size_t>(width * height), false);
        std::queue<std::pair<int, int> > searchQueue;
        searchQueue.push(std::make_pair(startGridX, startGridY));
        visited[cellIndex(startGridX, startGridY, width)] = true;

        int checkedCells = 0;
        const int maxEscapeSteps = 2000;

        while (!searchQueue.empty() && checkedCells < maxEscapeSteps) {
            const std::pair<int, int> currentCell = searchQueue.front();
            searchQueue.pop();
            ++checkedCells;

            if (isCellFree(inflatedMap.getCell(currentCell.first, currentCell.second))) {
                return currentCell;
            }

            for (int direction = 0; direction < 4; ++direction) {
                const int neighborX = currentCell.first + kCardinalDeltaX[direction];
                const int neighborY = currentCell.second + kCardinalDeltaY[direction];
                if (!rawMap.inBounds(neighborX, neighborY)) continue;

                const std::size_t neighborIndex = cellIndex(neighborX, neighborY, width);
                if (visited[neighborIndex]) continue;
                if (rawMap.getCell(neighborX, neighborY) >= kOccupiedThreshold) continue;

                visited[neighborIndex] = true;
                searchQueue.push(std::make_pair(neighborX, neighborY));
            }
        }

        return std::make_pair(-1, -1);
    }

    void detectReachableFrontierCells(const CMapGrid &rawMap,
                                      const CMapGrid &inflatedMap,
                                      const std::pair<int, int> &startCell,
                                      std::vector<bool> &isFrontierMask,
                                      RobotPath &frontierCells) {
        const int width = rawMap.getWidth();
        const int height = rawMap.getHeight();
        const std::size_t totalCells = static_cast<std::size_t>(width * height);
        isFrontierMask.assign(totalCells, false);
        frontierCells.clear();

        std::vector<bool> visited(totalCells, false);
        std::queue<std::pair<int, int> > searchQueue;
        searchQueue.push(startCell);
        visited[cellIndex(startCell.first, startCell.second, width)] = true;

        while (!searchQueue.empty()) {
            const std::pair<int, int> currentCell = searchQueue.front();
            searchQueue.pop();

            bool touchesUnknown = false;
            for (int direction = 0; direction < 4; ++direction) {
                const int neighborX = currentCell.first + kCardinalDeltaX[direction];
                const int neighborY = currentCell.second + kCardinalDeltaY[direction];
                if (!rawMap.inBounds(neighborX, neighborY)) continue;

                if (isCellUnknown(rawMap.getCell(neighborX, neighborY))) {
                    touchesUnknown = true;
                }

                const std::size_t neighborIndex = cellIndex(neighborX, neighborY, width);
                if (!visited[neighborIndex] && isCellFree(inflatedMap.getCell(neighborX, neighborY))) {
                    visited[neighborIndex] = true;
                    searchQueue.push(std::make_pair(neighborX, neighborY));
                }
            }

            if (touchesUnknown) {
                isFrontierMask[cellIndex(currentCell.first, currentCell.second, width)] = true;
                frontierCells.push_back(currentCell);
            }
        }
    }

    RobotPath extractFrontierCluster(int seedX,
                                     int seedY,
                                     int width,
                                     int height,
                                     const std::vector<bool> &isFrontierMask,
                                     std::vector<bool> &clustered) {
        RobotPath cluster;
        std::queue<std::pair<int, int> > clusterQueue;
        clusterQueue.push(std::make_pair(seedX, seedY));
        clustered[cellIndex(seedX, seedY, width)] = true;

        while (!clusterQueue.empty()) {
            const std::pair<int, int> currentCell = clusterQueue.front();
            clusterQueue.pop();
            cluster.push_back(currentCell);

            for (int deltaY = -1; deltaY <= 1; ++deltaY) {
                for (int deltaX = -1; deltaX <= 1; ++deltaX) {
                    if (deltaX == 0 && deltaY == 0) continue;
                    const int neighborX = currentCell.first + deltaX;
                    const int neighborY = currentCell.second + deltaY;
                    if (neighborX < 0 || neighborX >= width || neighborY < 0 || neighborY >= height) continue;

                    const std::size_t neighborIndex = cellIndex(neighborX, neighborY, width);
                    if (isFrontierMask[neighborIndex] && !clustered[neighborIndex]) {
                        clustered[neighborIndex] = true;
                        clusterQueue.push(std::make_pair(neighborX, neighborY));
                    }
                }
            }
        }

        return cluster;
    }

    std::pair<int, int> pickClusterRepresentative(const RobotPath &cluster) {
        double sumX = 0.0;
        double sumY = 0.0;
        for (std::size_t index = 0; index < cluster.size(); ++index) {
            sumX += static_cast<double>(cluster[index].first);
            sumY += static_cast<double>(cluster[index].second);
        }

        const double centroidX = sumX / static_cast<double>(cluster.size());
        const double centroidY = sumY / static_cast<double>(cluster.size());
        std::size_t bestIndex = 0;
        double bestDistanceSq = 1e18;

        for (std::size_t index = 0; index < cluster.size(); ++index) {
            const double offsetX = static_cast<double>(cluster[index].first) - centroidX;
            const double offsetY = static_cast<double>(cluster[index].second) - centroidY;
            const double distanceSq = offsetX * offsetX + offsetY * offsetY;
            if (distanceSq < bestDistanceSq) {
                bestDistanceSq = distanceSq;
                bestIndex = index;
            }
        }
        return cluster[bestIndex];
    }

    RobotPath buildFrontierCandidates(int width,
                                      int height,
                                      const std::vector<bool> &isFrontierMask,
                                      const RobotPath &frontierCells) {
        RobotPath candidates;
        std::vector<bool> clustered(static_cast<std::size_t>(width * height), false);

        for (std::size_t index = 0; index < frontierCells.size(); ++index) {
            const int seedX = frontierCells[index].first;
            const int seedY = frontierCells[index].second;
            if (clustered[cellIndex(seedX, seedY, width)]) continue;

            const RobotPath cluster = extractFrontierCluster(
                seedX, seedY, width, height, isFrontierMask, clustered);
            if (cluster.size() >= kMinFrontierSize) {
                candidates.push_back(pickClusterRepresentative(cluster));
            }
        }

        return candidates;
    }

    void runExplorationIteration(CPlanner &planner, CControl &control, CMapGrid &gridMap) {
        CPose pose;
        if (!control.getLatestPose(pose)) return;

        CMapGrid rawMap(1, 1, kCellSize);
        {
            std::lock_guard<std::mutex> mapLock(gridMap.getMutex());
            rawMap = gridMap;
        }

        planner.setMap(rawMap);
        planner.inflateMap(kRobotInflationRadiusCells);
        const CMapGrid *inflatedMap = planner.getMap();
        if (!inflatedMap) return;


        const int robotGridX = rawMap.worldToGridX(pose.x);
        const int robotGridY = rawMap.worldToGridY(pose.y);

        const std::pair<int, int> startCell =
            findNearestSafeStartCell(rawMap, *inflatedMap, robotGridX, robotGridY);

        if (startCell.first == -1) return;

        std::vector<bool> isFrontierMask;
        RobotPath frontierCells;
        detectReachableFrontierCells(rawMap, *inflatedMap, startCell, isFrontierMask, frontierCells);

        const RobotPath candidates = buildFrontierCandidates(
            rawMap.getWidth(), rawMap.getHeight(), isFrontierMask, frontierCells);

        if (candidates.empty()) {
            control.setPlan(RobotPath(), frontierCells, true, MissionState::EXPLORE);
            return;
        }

        const RobotPath smoothedPath = planner.planToClosest(startCell, candidates);
        if (!smoothedPath.empty()) {
            control.setPlan(smoothedPath, frontierCells, false, MissionState::EXPLORE);
        }
    }

    void markCylinderDiskOccupied(CMapGrid &mapCopy, double cylinderWorldX, double cylinderWorldY) {
        const int centerGridX = mapCopy.worldToGridX(cylinderWorldX);
        const int centerGridY = mapCopy.worldToGridY(cylinderWorldY);
        const int radiusCells = static_cast<int>(std::ceil(kCylinderRadius / kCellSize));
        const int radiusSq = radiusCells * radiusCells;

        for (int deltaY = -radiusCells; deltaY <= radiusCells; ++deltaY) {
            for (int deltaX = -radiusCells; deltaX <= radiusCells; ++deltaX) {
                if (deltaX * deltaX + deltaY * deltaY > radiusSq) continue;
                const int cellX = centerGridX + deltaX;
                const int cellY = centerGridY + deltaY;
                if (mapCopy.inBounds(cellX, cellY)) {
                    mapCopy.setCell(cellX, cellY, CMapGrid::WALL);
                }
            }
        }
    }

    std::pair<int, int> findReachableGoalNearestTarget(const CMapGrid &inflatedMap,
                                                       const std::pair<int, int> &startCell,
                                                       int targetGridX,
                                                       int targetGridY) {
        if (inflatedMap.inBounds(targetGridX, targetGridY) &&
            isCellFree(inflatedMap.getCell(targetGridX, targetGridY))) {
            return std::make_pair(targetGridX, targetGridY);
        }

        const int width = inflatedMap.getWidth();
        const int height = inflatedMap.getHeight();
        std::vector<bool> visited(static_cast<std::size_t>(width * height), false);
        std::queue<std::pair<int, int> > searchQueue;
        searchQueue.push(startCell);
        visited[cellIndex(startCell.first, startCell.second, width)] = true;

        std::pair<int, int> bestCell = std::make_pair(-1, -1);
        long long bestDistSq = -1;

        while (!searchQueue.empty()) {
            const std::pair<int, int> currentCell = searchQueue.front();
            searchQueue.pop();

            const long long dx = static_cast<long long>(currentCell.first - targetGridX);
            const long long dy = static_cast<long long>(currentCell.second - targetGridY);
            const long long distSq = dx * dx + dy * dy;
            if (bestDistSq == -1 || distSq < bestDistSq) {
                bestDistSq = distSq;
                bestCell = currentCell;
            }

            for (int direction = 0; direction < 4; ++direction) {
                const int neighborX = currentCell.first + kCardinalDeltaX[direction];
                const int neighborY = currentCell.second + kCardinalDeltaY[direction];
                if (!inflatedMap.inBounds(neighborX, neighborY)) continue;

                const std::size_t neighborIdx = cellIndex(neighborX, neighborY, width);
                if (!visited[neighborIdx] && isCellFree(inflatedMap.getCell(neighborX, neighborY))) {
                    visited[neighborIdx] = true;
                    searchQueue.push(std::make_pair(neighborX, neighborY));
                }
            }
        }

        return bestCell;
    }

    void runApproachIteration(CPlanner &planner, CControl &control, CMapGrid &gridMap) {
        CPose pose;
        double cylinderWorldX = 0.0;
        double cylinderWorldY = 0.0;
        if (!control.getLatestPose(pose) ||
            !control.getCylinderPosition(cylinderWorldX, cylinderWorldY)) {
            return;
        }

        double stagingWorldX = 0.0;
        double stagingWorldY = 0.0;
        if (!CControl::computeApproachTarget(cylinderWorldX, cylinderWorldY, stagingWorldX, stagingWorldY)) {
            return;
        }

        CMapGrid rawMap(1, 1, kCellSize);
        {
            std::lock_guard<std::mutex> mapLock(gridMap.getMutex());
            rawMap = gridMap;
        }

        // Ensure the full cylinder footprint is treated as an obstacle when routing around it
        markCylinderDiskOccupied(rawMap, cylinderWorldX, cylinderWorldY);
        planner.setMap(rawMap);
        planner.inflateMap(kRobotInflationRadiusCells);
        const CMapGrid *inflatedMap = planner.getMap();
        if (!inflatedMap) {
            return;
        }

        const int robotGridX = rawMap.worldToGridX(pose.x);
        const int robotGridY = rawMap.worldToGridY(pose.y);
        const std::pair<int, int> startCell =
            findNearestSafeStartCell(rawMap, *inflatedMap, robotGridX, robotGridY);
        if (startCell.first == -1) {
            return;
        }

        const int stagingGridX = rawMap.worldToGridX(stagingWorldX);
        const int stagingGridY = rawMap.worldToGridY(stagingWorldY);
        const std::pair<int, int> reachableGoal =
            findReachableGoalNearestTarget(*inflatedMap, startCell, stagingGridX, stagingGridY);
        if (reachableGoal.first == -1) {
            return;
        }

        RobotPath singleCandidate(1, reachableGoal);
        const RobotPath smoothedPath = planner.planToClosest(startCell, singleCandidate);
        if (!smoothedPath.empty()) {
            control.setPlan(smoothedPath, RobotPath(), false, MissionState::APPROACH_CYLINDER);
        }
    }
}

/// ----------------------------------------------------------------------------
/// Class CExploration

/// ----------------------------------------------------------------------------
CExploration::CExploration(CMapGrid& gridMap, CControl &control) :
    control(control), gridMap(gridMap), quit(false)
{
}

/// ----------------------------------------------------------------------------
CExploration::~CExploration()
{
    stop();
}

/// ----------------------------------------------------------------------------
void CExploration::stop(void)
{
    std::lock_guard<std::mutex> quitLock(mtx);
    quit = true;
}

/// ----------------------------------------------------------------------------
void CExploration::main(void)
{
    CPlanner planner;
    bool active = !quit;

    while (active) {
        const MissionState currentState = control.getMissionState();
        switch (currentState) {
            case MissionState::EXPLORE:
                runExplorationIteration(planner, control, gridMap);
                break;

            case MissionState::APPROACH_CYLINDER:
                runApproachIteration(planner, control, gridMap);
                break;

            case MissionState::ALIGN_BEHIND:
            case MissionState::PUSH:
            case MissionState::DONE:
                break;
        }
        usleep(kExplorationSleepUs);

        std::lock_guard<std::mutex> quitLock(mtx);
        active = !quit;
    }
}

/* end of exploration.cc */
