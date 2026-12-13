/*
 * File name: planner.cc
 * Date:      2016-11-01
 * Author:    Miroslav Kulich, Lukáš Bertl
 */

#include "planner.h"

#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iostream>
#include <limits>
#include <sstream>

#include "imr-h/logging.h"

using namespace imr;
using namespace dijkstra;

CPlanner::CPlanner() : map(nullptr) {
}

CPlanner::~CPlanner() {
    delete map;
}

/**
    Non-member method. Swaps two integer values.
*/
void SWAP(int &x, int &y) {
    int p;
    p = x;
    x = y;
    y = p;
}

bool CPlanner::bresenham(int x0, int y0, int x1, int y1) {
    if (!map) return false;
    const int endX = x1, endY = y1;
    int dx = x1 - x0;
    int dy = y1 - y0;
    int steep = (abs(dy) >= abs(dx));
    if (steep) {
        SWAP(x0, y0);
        SWAP(x1, y1);
        // recompute Dx, Dy after swap
        dx = x1 - x0;
        dy = y1 - y0;
    }
    int xstep = 1;
    if (dx < 0) {
        xstep = -1;
        dx = -dx;
    }
    int ystep = 1;
    if (dy < 0) {
        ystep = -1;
        dy = -dy;
    }
    int twoDy = 2 * dy;
    int twoDyTwoDx = twoDy - 2 * dx; // 2*Dy - 2*Dx
    int e = twoDy - dx; // 2*Dy - Dx
    int y = y0;
    int xDraw, yDraw;
    for (int x = x0; x != x1; x += xstep) {
        if (steep) {
            xDraw = y;
            yDraw = x;
        } else {
            xDraw = x;
            yDraw = y;
        }
        if (map->getCell(xDraw, yDraw) > kFreeThreshold) return false;
        if (e > 0) {
            e += twoDyTwoDx;
            y = y + ystep;
        } else {
            e += twoDy;
        }
    }

    return map->getCell(endX, endY) <= kFreeThreshold;
}


void CPlanner::setMap(CMapGrid &new_map) {
    CMapGrid *copy = new CMapGrid(new_map);
    delete this->map;
    this->map = copy;
}

const CMapGrid *CPlanner::getMap() const {
    return map;
}



void CPlanner::inflateMap(int radius) {
    if (!map) return;
    const int w = map->getWidth();
    const int h = map->getHeight();

    CMapGrid original_map(*map);

    RobotPath offsets;
    for (int dy = -radius; dy <= radius; dy++) {
        for (int dx = -radius; dx <= radius; dx++) {
            if (dx * dx + dy * dy > radius * radius) continue;
            offsets.emplace_back(dx, dy);
        }
    }

    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            if (original_map.getCell(x, y) < kOccupiedThreshold) continue;
            for (const auto &offset: offsets) {
                int nx = x + offset.first;
                int ny = y + offset.second;
                if (nx >= 0 && nx < w && ny >= 0 && ny < h) {
                    map->setCell(nx, ny, CMapGrid::WALL);
                }
            }
        }
    }
}


RobotPath CPlanner::dijkstra(std::pair<int, int> start, std::pair<int, int> finish) {
    RobotPath singleTarget(1, finish);
    RobotPath path = planToClosest(start, singleTarget);
    if (path.empty()) return path;
    // Preserve legacy dijkstra() order: finish first, start last
    std::reverse(path.begin(), path.end());
    return path;
}

RobotPath CPlanner::smooth_path(const RobotPath &path) {
    if (path.size() <= 2) return path;

    RobotPath smooth;
    size_t anchor = 0;
    smooth.push_back(path[anchor]);

    for (size_t i = 1; i < path.size(); i++) {
        if (bresenham(path[anchor].first, path[anchor].second,
                      path[i].first, path[i].second) || i - 1 == anchor)
            continue;
        anchor = i - 1;
        smooth.push_back(path[anchor]);
    }
    smooth.push_back(path.back());
    return smooth;
}

bool CPlanner::isTraversableCell(int x, int y) const {
    if (!map || !map->inBounds(x, y)) return false;
    return map->getCell(x, y) <= kFreeThreshold;
}

std::vector<bool> CPlanner::buildCandidateMask(const RobotPath &candidates, std::size_t &validCount) const {
    const int width = map->getWidth();
    const int height = map->getHeight();
    std::vector<bool> isCandidate(static_cast<std::size_t>(width * height), false);
    validCount = 0;

    for (std::size_t index = 0; index < candidates.size(); ++index) {
        const int candidateX = candidates[index].first;
        const int candidateY = candidates[index].second;
        if (isTraversableCell(candidateX, candidateY)) {
            isCandidate[static_cast<std::size_t>(candidateY * width + candidateX)] = true;
            ++validCount;
        }
    }
    return isCandidate;
}

RobotPath CPlanner::reconstructForwardPath(const std::vector<std::pair<int, int> > &predecessors,
                                           int goalIndex) const {
    const int width = map->getWidth();
    RobotPath reversedPath;
    for (std::pair<int, int> cell = std::make_pair(goalIndex % width, goalIndex / width);
         cell.first != -1;
         cell = predecessors[static_cast<std::size_t>(cell.second * width + cell.first)]) {
        reversedPath.push_back(cell);
    }
    std::reverse(reversedPath.begin(), reversedPath.end());
    return reversedPath;
}

RobotPath CPlanner::planToClosest(std::pair<int, int> start, const RobotPath &candidates) {
    if (!map || candidates.empty() || !isTraversableCell(start.first, start.second)) {
        return RobotPath();
    }

    std::size_t validCandidateCount = 0;
    const std::vector<bool> isCandidate = buildCandidateMask(candidates, validCandidateCount);
    if (validCandidateCount == 0) {
        return RobotPath();
    }

    const int width = map->getWidth();
    const int height = map->getHeight();
    const int totalCells = width * height;
    const int infinityCost = std::numeric_limits<int>::max();

    std::priority_queue<std::pair<int, int>, RobotPath, std::greater<std::pair<int, int> > > frontierQueue;
    std::vector<int> distances(static_cast<std::size_t>(totalCells), infinityCost);
    std::vector<std::pair<int, int> > predecessors(
        static_cast<std::size_t>(totalCells), std::make_pair(-1, -1));

    const int startIndex = start.second * width + start.first;
    distances[static_cast<std::size_t>(startIndex)] = 0;
    frontierQueue.emplace(0, startIndex);

    int bestGoalIndex = -1;
    while (!frontierQueue.empty()) {
        const int currentDistance = frontierQueue.top().first;
        const int currentIndex = frontierQueue.top().second;
        frontierQueue.pop();

        if (currentDistance > distances[static_cast<std::size_t>(currentIndex)]) continue;
        if (isCandidate[static_cast<std::size_t>(currentIndex)]) {
            bestGoalIndex = currentIndex;
            break;
        }

        const int currentX = currentIndex % width;
        const int currentY = currentIndex / width;

        for (int deltaY = -1; deltaY <= 1; ++deltaY) {
            for (int deltaX = -1; deltaX <= 1; ++deltaX) {
                if (deltaX == 0 && deltaY == 0) continue;
                const int neighborX = currentX + deltaX;
                const int neighborY = currentY + deltaY;
                if (!isTraversableCell(neighborX, neighborY)) continue;

                const int neighborIndex = neighborY * width + neighborX;
                const int stepCost = (deltaX != 0 && deltaY != 0) ? kDiagonalCost : kStraightCost;
                const int nextDistance = currentDistance + stepCost;
                if (nextDistance < distances[static_cast<std::size_t>(neighborIndex)]) {
                    distances[static_cast<std::size_t>(neighborIndex)] = nextDistance;
                    predecessors[static_cast<std::size_t>(neighborIndex)] = std::make_pair(currentX, currentY);
                    frontierQueue.emplace(nextDistance, neighborIndex);
                }
            }
        }
    }

    if (bestGoalIndex == -1) {
        return RobotPath();
    }

    return smooth_path(reconstructForwardPath(predecessors, bestGoalIndex));
}

bool CPlanner::plan(int x0, int y0, int x1, int y1) {
    RobotPath path = dijkstra(std::make_pair(x0, y0), std::make_pair(x1, y1));
    if (path.empty()) return false;
    std::reverse(path.begin(), path.end());
    RobotPath smoothed = smooth_path(path);
    return !smoothed.empty();
}
