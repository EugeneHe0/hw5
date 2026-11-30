/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <vector>

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

SearchResult Search::findShipwreck()
{
    const int robotCount = mothership.getRobotCount();
    const std::vector<Location> &abysses = mothership.getAbysses();

    // Furthest safe segment each robot can reach.
    std::vector<int> lastSegment(robotCount, TETHER_LENGTH);

    for (const Location &abyss : abysses)
    {
        if (abyss.robot >= 0 && abyss.robot < robotCount)
        {
            int safeEnd = std::max(0, abyss.segment - 1);
            lastSegment[abyss.robot] =
                std::min(lastSegment[abyss.robot], safeEnd);
        }
    }

    /*
     * Stay with one robot for a while before switching.
     *
     * driveActiveRobot() can move at most 100 segments,
     * but switching robots costs 200 ticks.
     *
     * So we perform many drives on the same robot before
     * switching to the next robot.
     */
    constexpr int BATCH_DISTANCE = 10000;

    std::vector<bool> finished(robotCount, false);
    int robotsRemaining = robotCount;

    while (robotsRemaining > 0)
    {
        for (int robot = 0; robot < robotCount; ++robot)
        {
            if (finished[robot])
            {
                continue;
            }

            int position = mothership.getRobotPosition(robot);

            if (position >= lastSegment[robot])
            {
                finished[robot] = true;
                --robotsRemaining;
                continue;
            }

            if (mothership.getActiveRobot() != robot)
            {
                mothership.switchToRobot(robot);
            }

            const int target =
                std::min(lastSegment[robot],
                         position + BATCH_DISTANCE);

            while (mothership.getRobotPosition(robot) < target)
            {
                position = mothership.getRobotPosition(robot);

                const int distance =
                    std::min(MAX_SEGMENTS_PER_DRIVE,
                             target - position);

                DriveResult result =
                    mothership.driveActiveRobot(distance);

                if (result.reason == DriveStopReason::ShipwreckFound)
                {
                    return SearchResult{
                        true,
                        Location{
                            robot,
                            mothership.getRobotPosition(robot)
                        }
                    };
                }

                if (result.reason == DriveStopReason::DebrisFound)
                {
                    seafloorSurvey.recordDebris(
                        Location{
                            robot,
                            mothership.getRobotPosition(robot)
                        });
                }
            }

            if (mothership.getRobotPosition(robot) >=
                lastSegment[robot])
            {
                finished[robot] = true;
                --robotsRemaining;
            }
        }
    }

    return SearchResult{false, Location{}};
}