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

    // Last safe segment for each robot.
    std::vector<int> lastSegment(robotCount, TETHER_LENGTH);

    for (const Location &abyss : abysses)
    {
        if (abyss.robot >= 0 && abyss.robot < robotCount)
        {
            const int safeEnd = std::max(0, abyss.segment - 1);
            lastSegment[abyss.robot] =
                std::min(lastSegment[abyss.robot], safeEnd);
        }
    }

    // Normal exploration distance before moving to another robot.
    constexpr int BASE_BATCH = 20000;

    // When debris is found, briefly investigate the same path
    // and its immediate neighbors.
    constexpr int DEBRIS_PROBE = 20000;

    // Prevent repeatedly probing exactly the same region.
    std::vector<int> probedUntil(robotCount, 0);

    /*
     * Drives one robot up to target.
     *
     * sawDebris/latestDebris are used by the caller to decide
     * whether nearby paths should be investigated.
     */
    auto driveTo =
        [&](int robot,
            int target,
            bool &sawDebris,
            int &latestDebris) -> SearchResult
    {
        target = std::min(target, lastSegment[robot]);

        if (mothership.getRobotPosition(robot) >= target)
        {
            return SearchResult{false, Location{}};
        }

        if (mothership.getActiveRobot() != robot)
        {
            mothership.switchToRobot(robot);
        }

        while (mothership.getRobotPosition(robot) < target)
        {
            const int position =
                mothership.getRobotPosition(robot);

            const int distance =
                std::min(
                    MAX_SEGMENTS_PER_DRIVE,
                    target - position);

            DriveResult result =
                mothership.driveActiveRobot(distance);

            if (result.reason ==
                DriveStopReason::ShipwreckFound)
            {
                return SearchResult{
                    true,
                    Location{
                        robot,
                        mothership.getRobotPosition(robot)
                    }
                };
            }

            if (result.reason ==
                DriveStopReason::DebrisFound)
            {
                const int debrisSegment =
                    mothership.getRobotPosition(robot);

                seafloorSurvey.recordDebris(
                    Location{robot, debrisSegment});

                sawDebris = true;
                latestDebris =
                    std::max(latestDebris, debrisSegment);
            }
        }

        return SearchResult{false, Location{}};
    };

    while (true)
    {
        bool allFinished = true;

        for (int robot = 0;
             robot < robotCount;
             ++robot)
        {
            const int position =
                mothership.getRobotPosition(robot);

            if (position >= lastSegment[robot])
            {
                continue;
            }

            allFinished = false;

            bool sawDebris = false;
            int latestDebris = -1;

            const int target =
                std::min(
                    lastSegment[robot],
                    position + BASE_BATCH);

            SearchResult result =
                driveTo(
                    robot,
                    target,
                    sawDebris,
                    latestDebris);

            if (result.isFound)
            {
                return result;
            }

            /*
             * A debris hit makes this local group interesting.
             *
             * Probe only a limited distance so a false lead
             * cannot consume the entire search.
             */
            if (sawDebris)
            {
                const int firstRobot =
                    std::max(0, robot - 1);

                const int lastRobot =
                    std::min(robotCount - 1, robot + 1);

                for (int nearby = firstRobot;
                     nearby <= lastRobot;
                     ++nearby)
                {
                    const int probeTarget =
                        std::min(
                            lastSegment[nearby],
                            latestDebris + DEBRIS_PROBE);

                    if (probeTarget <=
                        mothership.getRobotPosition(nearby))
                    {
                        continue;
                    }

                    if (probeTarget <=
                        probedUntil[nearby])
                    {
                        continue;
                    }

                    probedUntil[nearby] = probeTarget;

                    bool ignoredDebris = false;
                    int ignoredSegment = -1;

                    result =
                        driveTo(
                            nearby,
                            probeTarget,
                            ignoredDebris,
                            ignoredSegment);

                    if (result.isFound)
                    {
                        return result;
                    }
                }
            }
        }

        if (allFinished)
        {
            break;
        }
    }

    return SearchResult{false, Location{}};
}