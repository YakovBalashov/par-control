/*
 * File name: map.cc
 * Date:      2013/10/07 09:40
 * Author:    Miroslav Kulich
 */

#include "map_grid.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include "../setup.h"
#include "imr-h/imr_assert.h"
#include "imr-h/logging.h"

using namespace imr;

const double CMapGrid::FLOOR = 0;
const double CMapGrid::UNKNOWN = 0.5;
const double CMapGrid::WALL = 1;
const double CMapGrid::EMPTY = 0;
const double CMapGrid::OCCUPIED = 1;

CMapGrid::CMapGrid(int width, int height, double cellSize)
    : height(height),
      width(width),
      cellSize(cellSize),
      originOffsetX(kIsSimulation ? 0.0 : 0.5 * width * cellSize),
      originOffsetY(kIsSimulation ? 0.0 : 0.5 * height * cellSize),
      currentScanId(1) {
    data = new double[height * width];
    for (long int i = 0; i < height * width; i++) {
        data[i] = UNKNOWN;
    }
    initLogOddsState();
};

CMapGrid::CMapGrid(std::string name)
    : cellSize(0.05), originOffsetX(0.0), originOffsetY(0.0), currentScanId(1) {
    std::ifstream infile(name.c_str(), std::ios_base::in);
    std::string line;
    int i = 0;
    int ii = 0;
    INFO("LOADING MAP " << name);
    while (getline(infile, line, '\n')) {
        i++;

        if (i == 1) {
            std::stringstream strStream(line);
            strStream >> height;
            INFO("MAP HEIGHT " << height);
            continue;
        }

        if (i == 2) {
            width = line.size();
            INFO("MAP WIDTH " << width);
            data = new double[height * width];
        }

        for (unsigned int k = 0; k < line.size(); k++) {
            data[ii++] = line[k] == '.' ? (double) FLOOR : (double) WALL;
        }
    }

    initLogOddsState();
    INFO("Map loaded. Width " << width << " height " << height);
}

CMapGrid::CMapGrid(const CMapGrid &other)
    : height(other.height),
      width(other.width),
      cellSize(other.cellSize),
      originOffsetX(other.originOffsetX),
      originOffsetY(other.originOffsetY),
      logOdds(other.logOdds),
      lastScan(other.lastScan),
      currentScanId(other.currentScanId),
      deltaOcc(other.deltaOcc),
      deltaFree(other.deltaFree) {
    data = new double[height * width];
    std::copy(other.data, other.data + (width * height), data);
}

CMapGrid &CMapGrid::operator=(const CMapGrid &other) {
    if (this != &other) {
        double *newData = new double[other.height * other.width];
        std::copy(other.data, other.data + (other.width * other.height), newData);
        std::vector<double> newLogOdds(other.logOdds);
        std::vector<int> newLastScan(other.lastScan);
        delete[] data;
        data = newData;
        logOdds.swap(newLogOdds);
        lastScan.swap(newLastScan);
        height = other.height;
        width = other.width;
        cellSize = other.cellSize;
        originOffsetX = other.originOffsetX;
        originOffsetY = other.originOffsetY;
        currentScanId = other.currentScanId;
        deltaOcc = other.deltaOcc;
        deltaFree = other.deltaFree;
    }
    return *this;
}

CMapGrid::~CMapGrid() { delete[] data; }

void CMapGrid::initLogOddsState() {
    deltaOcc = probToLogOdds(kDeltaOccupiedProbability);
    deltaFree = probToLogOdds(kDeltaFreeProbability);
    const int totalCells = width * height;
    logOdds.resize(totalCells);
    lastScan.assign(totalCells, 0);
    for (int i = 0; i < totalCells; i++) {
        logOdds[i] = clampLogOdds(probToLogOdds(data[i]));
    }
}

double CMapGrid::probToLogOdds(double prob) {
    const double epsilon = 1e-6;
    const double clampedProbability = std::max(epsilon, std::min(1.0 - epsilon, prob));
    return std::log(clampedProbability / (1.0 - clampedProbability));
}

double CMapGrid::logOddsToProb(double logOdd) {
    return 1.0 / (1.0 + std::exp(-logOdd));
}

double CMapGrid::clampLogOdds(double logOdd) {
    return std::max(kLogOddsMin, std::min(kLogOddsMax, logOdd));
}

double CMapGrid::getCell(int x, int y) const {
    assert_argument(x >= 0 && x < width, "getCell: X out of range");
    assert_argument(y >= 0 && y < height, "getCell: Y out of range");
    double cell = data[y * width + x];
    return cell;
};

void CMapGrid::setCell(int x, int y, double value) {
    assert_argument(x >= 0 && x < width, "setCell: X out of range");
    assert_argument(y >= 0 && y < height, "setCell: Y out of range");
    const int cellIndex = y * width + x;
    data[cellIndex] = value;
    logOdds[cellIndex] = clampLogOdds(probToLogOdds(value));
};

void CMapGrid::applyLogOddsDelta(int cellIndex, double deltaLogOdds) {
    logOdds[cellIndex] = clampLogOdds(logOdds[cellIndex] + deltaLogOdds);
    data[cellIndex] = logOddsToProb(logOdds[cellIndex]);
}

void CMapGrid::updateCell(int x, int y, double value) {
    assert_argument(x >= 0 && x < width, "updateCell: X out of range");
    assert_argument(y >= 0 && y < height, "updateCell: Y out of range");
    const int cellIndex = y * width + x;
    applyLogOddsDelta(cellIndex, probToLogOdds(value));
};

void CMapGrid::updateCellLogOdds(int x, int y, double deltaLogOdds) {
    if (!inBounds(x, y)) return;

    const int cellIndex = y * width + x;

    if (lastScan[cellIndex] == currentScanId) return;

    lastScan[cellIndex] = currentScanId;
    applyLogOddsDelta(cellIndex, deltaLogOdds);
}

std::mutex &CMapGrid::getMutex() { return mapUpdateMutex; }

bool CMapGrid::inBounds(int x, int y) const {
    return x >= 0 && x < width && y >= 0 && y < height;
}

int CMapGrid::coordToGrid(double coord, double originOffset) const {
    return static_cast<int>(std::floor((coord + originOffset) / cellSize));
}

double CMapGrid::gridToCoord(int cell, double originOffset) const {
    return static_cast<double>(cell) * cellSize - originOffset;
}

int CMapGrid::worldToGridX(double x) const {
    return coordToGrid(x, originOffsetX);
}

int CMapGrid::worldToGridY(double y) const {
    return coordToGrid(y, originOffsetY);
}

void CMapGrid::beginScan() {
    if (currentScanId == std::numeric_limits<int>::max()) {
        std::fill(lastScan.begin(), lastScan.end(), 0);
        currentScanId = 1;
        return;
    }
    currentScanId++;
}

void CMapGrid::markOccupiedCell(int x, int y) {
    updateCellLogOdds(x, y, deltaOcc);
}

void CMapGrid::SWAP(int &x, int &y) {
    int p;
    p = x;
    x = y;
    y = p;
}

void CMapGrid::updateCells(int r_x, int r_y, int c_x, int c_y, double dist) {
    (void) dist;
    bool enteredBounds = inBounds(r_x, r_y);
    int dx = c_x - r_x;
    int dy = c_y - r_y;
    int steep = (std::abs(dy) >= std::abs(dx));

    if (steep) {
        SWAP(r_x, r_y);
        SWAP(c_x, c_y);
        // recompute Dx, Dy after swap
        dx = c_x - r_x;
        dy = c_y - r_y;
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
    int y = r_y;
    int xDraw, yDraw;
    for (int x = r_x; x != c_x; x += xstep) {
        if (steep) {
            xDraw = y;
            yDraw = x;
        } else {
            xDraw = x;
            yDraw = y;
        }
        if (inBounds(xDraw, yDraw)) {
            enteredBounds = true;
            updateCellLogOdds(xDraw, yDraw, deltaFree);
        } else if (enteredBounds) {
            break;
        }

        // next
        if (e > 0) {
            e += twoDyTwoDx; // E += 2*Dy - 2*Dx;
            y = y + ystep;
        } else {
            e += twoDy; // E += 2*Dy;
        }
    }
}

int CMapGrid::getHeight() const { return height; };

int CMapGrid::getWidth() const { return width; };

int CMapGrid::getX(double x) {
    int xx = coordToGrid(x, originOffsetX);
    assert_argument(xx >= 0 && xx < width, "X out of range");
    return xx;
}

int CMapGrid::getY(double y) {
    int yy = coordToGrid(y, originOffsetY);
    //int yy = (height - 1 - ((int)(y / cellSize)));
    assert_argument(yy >= 0 && yy < height, "Y out of range!");
    return yy;
}

double CMapGrid::getPosX(int x) const { return gridToCoord(x, originOffsetX); }

double CMapGrid::getPosY(int y) const {
    return gridToCoord(y, originOffsetY);
    //return (double)(height - 1 - y) * cellSize;
}

void CMapGrid::copyTo(double *grid) const {
    std::copy(data, data + (width * height), grid);
}
