/*
 * File name: control.h
 * Date:      2018-11-27
 * Author:    Miroslav Kulich
 */

#ifndef __ROBOT_H__
#define __ROBOT_H__

#include <mutex>
#include <utility>
#include <vector>
#include "snd.h"
#include "canvas.h"

#include "map_grid.h"
#include "robot_client/robot_client.h"

/**
    Class CControl provides communication with the robot (in simulator or the
    real one). Position and other sensor data are available here. Also the
    commands for SND driver (robot motion controller) are send from here.
*/

namespace imr {
    enum class MissionState {
        EXPLORE,
        APPROACH_CYLINDER,
        ALIGN_BEHIND,
        PUSH,
        DONE
    };

    class CControl {
    public:
        /**
            Constructor. Initialze all sensors and drivers. After initialization
            the variables are checked, if everything was successful.
        */
        CControl(CMapGrid &map);

        /**
            Destructor.
        */
        ~CControl();

        /**
            Request to stop the control loop. Flag quit is set to true. When this
            is recognized in navigation loop, it stops.
        */
        void stop(void);


        /**
            Thread execution method. Whenever the execution of the thread (robot)
            is called, this method is raised. In this case threadBody calls a
            navigation method where the robot is controlled.

            Main control loop. Position and sensors are read here and robot motion
            is driven from here.

            Implement YOUR own control law here.
            The main idea what happens in this method is following:
                - Read and update robot's position
                - Read laser data and update your map (occupancy grid)
                - The first two steps provide new data for planner
                - Read current plan (output from the planner)
                - Drive robot to next node from the plan
        */
        void main(void);

        /**
            Thread-safe getter and setter for the current mission state.
        */
        MissionState getMissionState();
        void setMissionState(MissionState newState);

        /**
            Thread-safe getter and setter for the detected cylinder world coordinates.
        */
        void setCylinderPosition(double worldX, double worldY);
        bool getCylinderPosition(double &worldX, double &worldY);

        /**
            Computes the staging point P_behind behind the cylinder opposite the push direction.
            Returns false if the cylinder is already within kCylinderGoalTolerance of the target.
        */
        static bool computeApproachTarget(double cylinderWorldX,
                                          double cylinderWorldY,
                                          double &stagingWorldX,
                                          double &stagingWorldY);

        /**
            Thread-safe getter for the latest odometry pose.
            @return true once at least one odometry reading has been received.
        */
        bool getLatestPose(CPose &outPose);

        /**
            Thread-safe setter called by CExploration to publish a new smoothed path and frontier cells.
            Ignored if the current mission state does not match expectedState.
        */
        void setPlan(const std::vector<std::pair<int, int> > &plan,
                     const std::vector<std::pair<int, int> > &frontiers,
                     bool explorationDone,
                     MissionState expectedState);

        /**
            Checks whether a newer plan has been published since lastVersion and copies it.
        */
        bool consumePlanUpdate(std::vector<std::pair<int, int> > &outPlan,
                               std::vector<std::pair<int, int> > &outFrontiers,
                               unsigned long &lastVersion,
                               bool &done);

    private:
        struct RayEndpoint {
            int cellX;
            int cellY;
            bool isObstacleHit;

            RayEndpoint(int x, int y, bool obstacleHit)
                : cellX(x), cellY(y), isObstacleHit(obstacleHit) {}
        };

        /**
            Updates the occupancy grid from a laser scan and robot pose using a
            two-pass per-scan Bresenham log-odds update.
        */
        void updateMap(const CPose &pose, const CLaserScan &scan);

        /**
            Converts valid laser scan ranges into grid endpoint coordinates and hit flags.
        */
        void extractRayEndpoints(const CPose &pose,
                                 const CLaserScan &scan,
                                 int &sensorGridX,
                                 int &sensorGridY,
                                 std::vector<RayEndpoint> &rays) const;

        /**
            Advances along the active path and sends the current waypoint to SNDNavigation.
        */
        void followCurrentPath(SNDNavigation &snd,
                               const CPose &pose,
                               const std::vector<std::pair<int, int> > &path,
                               std::size_t &waypointIndex,
                               double goalProximity,
                               bool explorationDone,
                               bool &stoppedAtEnd);

        /**
            Detects a cylinder of known radius kCylinderRadius from fresh laser data.
            Returns true and writes world coordinates when a valid cluster is found.
        */
        bool detectCylinder(const CPose &pose,
                            const CLaserScan &scan,
                            double &worldX,
                            double &worldY) const;

        /**
            Updates cylinder confirmation counter during EXPLORE and transitions to
            APPROACH_CYLINDER once confirmed.
        */
        bool tryConfirmAndStartApproach(const CPose &pose,
                                        const CLaserScan &scan,
                                        CCanvas &canvas,
                                        int &confirmCount,
                                        double &lastCandidateX,
                                        double &lastCandidateY);

        /**
            Handles map updates, cylinder tracking, path following, and transition to
            ALIGN_BEHIND during APPROACH_CYLINDER.
        */
        void handleApproachState(SNDNavigation &snd,
                                 const CPose &pose,
                                 const CLaserScan &scan,
                                 bool gotScan,
                                 CCanvas &canvas,
                                 std::vector<std::pair<int, int> > &currentPath,
                                 std::vector<std::pair<int, int> > &currentFrontiers,
                                 unsigned long &seenPlanVersion,
                                 std::size_t &waypointIndex,
                                 bool &explorationDone,
                                 bool &stoppedAtEnd);

        /**
            Rotates the robot in place behind the cylinder to align with the push line,
            then transitions to PUSH.
        */
        void handleAlignBehindState(const CPose &pose,
                                    const CLaserScan &scan,
                                    bool gotScan,
                                    CCanvas &canvas,
                                    const std::vector<std::pair<int, int> > &currentPath,
                                    const std::vector<std::pair<int, int> > &currentFrontiers);

        /**
            Drives straight into the cylinder and tracks its progress toward the target
            until it reaches kCylinderGoalTolerance (DONE) or slips off-line (APPROACH_CYLINDER).
        */
        void handlePushState(const CPose &pose,
                             const CLaserScan &scan,
                             bool gotScan,
                             CCanvas &canvas,
                             const std::vector<std::pair<int, int> > &currentPath,
                             const std::vector<std::pair<int, int> > &currentFrontiers);

        /**
            Detects and updates the tracked cylinder position and magenta overlay from a scan.
            When restrictToTracked is true, rejects detections farther than kPushCylinderTrackMargin
            from the current tracked position.
        */
        bool trackCylinderFromScan(const CPose &pose,
                                   const CLaserScan &scan,
                                   CCanvas &canvas,
                                   bool restrictToTracked);

        /**
            Computes the desired robot heading and signed offsets relative to the push line C -> T.
            Returns false if the cylinder is already within kCylinderGoalTolerance of the target.
        */
        static bool computePushControlHeading(double robotX,
                                              double robotY,
                                              double cylinderX,
                                              double cylinderY,
                                              double &outDesiredHeading,
                                              double &outAlongOffset,
                                              double &outLateralOffset);

        /**
            Clears active path/frontiers on canvas and stops robot velocities.
        */
        void clearActivePlanAndStop(CCanvas &canvas,
                                    std::vector<std::pair<int, int> > &currentPath,
                                    std::vector<std::pair<int, int> > &currentFrontiers,
                                    std::size_t &waypointIndex);

        /**
            Stops robot motion once when exploration finishes.
        */
        void stopRobotOnce(bool &stoppedAtEnd, const char *message);

        bool quit; // Flag of quit request
        CMapGrid &map; // map used during exploration
        std::mutex mtx; // mutex to lock the quit variable
        std::mutex stateMtx; // mutex for shared pose, plan, and frontiers
        CPose latestPose;
        bool hasLatestPose;
        std::vector<std::pair<int, int> > sharedPlan;
        std::vector<std::pair<int, int> > sharedFrontiers;
        unsigned long planVersion;
        bool explorationFinished;
        MissionState missionState;
        bool hasCylinderPosition;
        double cylinderWorldX;
        double cylinderWorldY;
        CRobotClient robot;
        CLaserSensorConfiguration laserSensorConfiguration;
    };
} //end namespace imr

#endif

/* end of robot.h */
