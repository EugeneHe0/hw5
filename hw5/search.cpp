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

    std::vector<int> lastSegment(robotCount, TETHER_LENGTH);

    for (const Location &abyss : abysses)
    {
        if (abyss.robot >= 0 && abyss.robot < robotCount)
        {
            const int safeEnd = std::max(0, abyss.segment - 1);
            lastSegment[abyss.robot] = std::min(lastSegment[abyss.robot], safeEnd);
        }
    }

    constexpr int BATCH_DISTANCE = 10000;

    std::vector<bool> finished(robotCount, false);

    // Higher value = investigate this robot earlier next round.
    std::vector<int> priority(robotCount, 0);

    int robotsRemaining = robotCount;

    while (robotsRemaining > 0)
    {
        std::vector<int> order;

        for (int robot = 0; robot < robotCount; ++robot)
        {
            if (!finished[robot]) order.push_back(robot);
        }

        std::stable_sort(order.begin(), order.end(), [&](int a, int b){return priority[a] > priority[b];});

        // Priority is only for this next choice/round.
        std::fill(priority.begin(), priority.end(), 0);

        for (int robot : order)
        {
            if (finished[robot]) continue;

            int position = mothership.getRobotPosition(robot);

            if (position >= lastSegment[robot])
            {
                finished[robot] = true;
                --robotsRemaining;
                continue;
            }

            if (mothership.getActiveRobot() != robot) mothership.switchToRobot(robot);

            const int target = std::min(lastSegment[robot], position + BATCH_DISTANCE);

            while (mothership.getRobotPosition(robot) < target)
            {
                position = mothership.getRobotPosition(robot);

                const int distance =
                    std::min(
                        MAX_SEGMENTS_PER_DRIVE,
                        target - position);

                DriveResult result = mothership.driveActiveRobot(distance);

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
                    const Location debris{
                        robot,
                        mothership.getRobotPosition(robot)
                    };

                    seafloorSurvey.recordDebris(debris);

                    if (robot > 0) ++priority[robot - 1];

                    ++priority[robot];

                    if (robot + 1 < robotCount) ++priority[robot + 1];
                }
            }

            if (mothership.getRobotPosition(robot) >= lastSegment[robot])
            {
                finished[robot] = true;
                --robotsRemaining;
            }
        }
    }

    return SearchResult{false, Location{}};
}