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
#include "snd.h"
#include "../setup.h"


using namespace imr;

namespace {
    void printConfiguration(const CLaserSensorConfiguration &config, bool result) {
        std::cout << "Result " << result << std::endl;
        std::cout << "Range " << config.maxRange << std::endl;
        std::cout << "Angle resolution " << config.angularResolution << std::endl;
        std::cout << "Min angle " << config.minAngle << std::endl;
        std::cout << "Count " << config.scanSampleCount << std::endl;
        std::cout << "Frequency " << config.frequency << std::endl;
    }

    struct RayEndpoint {
        int hitX;
        int hitY;
        bool isHit;

        RayEndpoint(int x, int y, bool hit) : hitX(x), hitY(y), isHit(hit) {
        }
    };

    void drawRobotPose(CCanvas &canvas, const CMapGrid &map, const CPose &pose) {
        const int rx = map.worldToGridX(pose.x);
        const int ry = map.worldToGridY(pose.y);
        if (map.inBounds(rx, ry)) {
            canvas.drawPixel(rx, ry, Color::Blue);
        }
    }
}

/// ----------------------------------------------------------------------------
/// Class CControl

/// ----------------------------------------------------------------------------
CControl::CControl(CMapGrid &map) : quit(false), map(map) {
}

/// ----------------------------------------------------------------------------
CControl::~CControl() {
    stop();
}

/// ----------------------------------------------------------------------------
void CControl::stop(void) {
    std::lock_guard<std::mutex> lk(mtx);
    quit = true;
}

/// - public method ---------------------------------------------------------
void CControl::main(void) {
    CRobotClientConfiguration cfg;
    cfg.waitForInitialization = true;

    if (kIsSimulation) {
        robot.enableRequestResponseServices();
    } else {
        robot.setAsyncMode();
    }

    if (!robot.initialize(&cfg)) {
        std::cerr << "Failed to initialize robot!" << std::endl;
        return;
    }

    std::cerr << "Robot initialized." << std::endl;

    const bool result = robot.getLaserSensorConfiguration(laserSensorConfiguration);

    printConfiguration(laserSensorConfiguration, result);

    imr::CCanvas &canvas = imr::CCanvas::getInstance();

    {
        std::lock_guard<std::mutex> mapLk(map.getMutex());
        canvas.draw(map);
    }

    bool active = !quit;
    bool hasPose = false;

    CPose pose;
    CLaserScan scan;
    SNDNavigation snd(robot);

    // TODO: retrieve nearest goal from planner, set goal to snd, check proximity to goal

    while (active) {
        bool fresh = false;
        if (robot.isFresh(ROBOT_DATA_ODOMETRY)) {
            if (robot.getOdometry(pose)) {
                hasPose = true;
                std::cout << "odometry: [" << pose.x << ", " << pose.y << ", " << pose.heading << "]" << std::endl;
                drawRobotPose(canvas, map, pose);
            }
            fresh = true;
        }
        if (robot.isFresh(ROBOT_DATA_LASER)) {
            if (robot.getLaserSensorData(scan)) {
                std::cout << "scan " << scan.range.size() << std::endl;
                if (hasPose) {
                    updateMap(pose, scan);
                    {
                        std::lock_guard<std::mutex> mapLk(map.getMutex());
                        canvas.draw(map);
                    }
                    drawRobotPose(canvas, map, pose);
                }
            }
            fresh = true;

            // snd.GoTo(1, 1, 3.14 / 2, true);
            canvas.redraw();
        }
        if (!fresh) {
            usleep(100000);
        }

        std::lock_guard<std::mutex> lk(mtx);
        active = !quit;
    }
}

/// ----------------------------------------------------------------------------
void CControl::updateMap(const CPose &pose, const CLaserScan &scan) {
    if (!scan.valid || scan.range.empty() || !laserSensorConfiguration.valid) return;

    const double cosHeading = std::cos(pose.heading);
    const double sinHeading = std::sin(pose.heading);

    const double sensorX = pose.x + laserSensorConfiguration.x * cosHeading - laserSensorConfiguration.y * sinHeading;
    const double sensorY = pose.y + laserSensorConfiguration.x * sinHeading + laserSensorConfiguration.y * cosHeading;

    const int sensorGridX = map.worldToGridX(sensorX);
    const int sensorGridY = map.worldToGridY(sensorY);

    std::vector<RayEndpoint> rays;
    rays.reserve(scan.range.size());

    const double maxHitRange = laserSensorConfiguration.maxRange - kMaxRangeMargin;

    for (std::size_t i = 0; i < scan.range.size(); ++i) {
        double range = scan.range[i];
        if (!std::isfinite(range) || range <= kMinLaserRange) continue;

        const bool isHit = (range < maxHitRange);

        if (!isHit) range = laserSensorConfiguration.maxRange;

        const double angle = pose.heading + laserSensorConfiguration.minAngle +
                             static_cast<double>(i) * laserSensorConfiguration.angularResolution;

        const double endX = sensorX + range * std::cos(angle);
        const double endY = sensorY + range * std::sin(angle);

        rays.push_back(RayEndpoint(map.worldToGridX(endX), map.worldToGridY(endY), isHit));
    }

    std::lock_guard<std::mutex> mapLock(map.getMutex());
    map.beginScan();

    // Pass 1: mark obstacle hit endpoints first so they take priority over grazing free rays
    for (std::size_t i = 0; i < rays.size(); ++i) {
        if (!rays[i].isHit) continue;
        map.markOccupiedCell(rays[i].hitX, rays[i].hitY);
    }

    // Pass 2: clear free space along every ray
    for (std::size_t i = 0; i < rays.size(); ++i) {
        map.updateCells(sensorGridX, sensorGridY, rays[i].hitX, rays[i].hitY, 0.0);
    }
}

/* end of robot.cc */
