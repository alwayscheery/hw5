/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <queue>
#include <vector>

Search::Search(Mothership &mothership)
    : mothership(mothership)
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}

SearchResult Search::findShipwreck()
{
  /* TOY APPROACH - Depth First Search - (CHANGE OR REPLACE) */
  const int n = mothership.getRobotCount();
    if (n == 0)
    {
        return SearchResult{false, Location{}};
    }

    std::vector<int> lastSegment(n, TETHER_LENGTH);
    std::vector<int> position(n);
    std::vector<unsigned long long> version(n, 0);

    // Each robot's discoveries stay sorted because it only moves forward.
    std::vector<std::vector<int>> debris(n);

    for (const Location &abyss : mothership.getAbysses())
    {
        lastSegment[abyss.robot] =
            std::min(lastSegment[abyss.robot], abyss.segment - 1);
    }

    for (int robot = 0; robot < n; ++robot)
    {
        position[robot] = mothership.getRobotPosition(robot);
    }

    auto nearbyPaths = [n](int robot)
    {
        std::vector<int> paths{robot};

        const int left = (robot + n - 1) % n;
        const int right = (robot + 1) % n;

        if (left != robot)
        {
            paths.push_back(left);
        }
        if (right != robot && right != left)
        {
            paths.push_back(right);
        }

        return paths;
    };

    auto signalStrength = [&](int robot)
    {
        int count = 0;
        const int low = position[robot] - SIGNAL_RANGE;
        const int high = position[robot] + SIGNAL_RANGE;

        for (int path : nearbyPaths(robot))
        {
            const auto &discoveries = debris[path];

            const auto first = std::lower_bound(
                discoveries.begin(), discoveries.end(), low);
            const auto last = std::upper_bound(
                first, discoveries.end(), high);

            count += static_cast<int>(last - first);
        }

        return count;
    };

    struct Candidate
    {
        long long priority;
        int robot;
        unsigned long long version;

        bool operator<(const Candidate &other) const
        {
            // priority_queue normally puts the largest item first.
            // Smaller priority means a more promising robot here.
            if (priority != other.priority)
            {
                return priority > other.priority;
            }
            return robot > other.robot;
        }
    };

    std::priority_queue<Candidate> candidates;

    // Heuristic choices, which can be tuned after testing.
    constexpr int BATCH_DISTANCE = 1000;
    constexpr int SIGNAL_WEIGHT = 2000;

    auto enqueue = [&](int robot)
    {
        ++version[robot];

        if (position[robot] < lastSegment[robot])
        {
            const long long priority =
                static_cast<long long>(position[robot]) -
                static_cast<long long>(SIGNAL_WEIGHT) *
                    signalStrength(robot);

            candidates.push(
                Candidate{priority, robot, version[robot]});
        }
    };

    for (int robot = 0; robot < n; ++robot)
    {
        enqueue(robot);
    }

    while (!candidates.empty())
    {
        const Candidate next = candidates.top();
        candidates.pop();

        if (next.version != version[next.robot])
        {
            continue;
        }

        const int robot = next.robot;
        mothership.switchToRobot(robot);

        const int batchEnd = static_cast<int>(
            std::min<long long>(
                lastSegment[robot],
                static_cast<long long>(position[robot]) +
                    BATCH_DISTANCE));

        bool foundDebris = false;

        while (position[robot] < batchEnd)
        {
            const int distance = std::min(
                MAX_SEGMENTS_PER_DRIVE,
                batchEnd - position[robot]);

            const DriveResult result =
                mothership.driveActiveRobot(distance);

            position[robot] = mothership.getRobotPosition(robot);

            if (result.reason == DriveStopReason::ShipwreckFound)
            {
                return SearchResult{
                    true, Location{robot, position[robot]}};
            }

            if (result.reason == DriveStopReason::DebrisFound)
            {
                debris[robot].push_back(position[robot]);
                foundDebris = true;
            }
        }

        // Moving changes this robot's signal window.
        enqueue(robot);

        // New discoveries can also change its neighbors' signals.
        if (foundDebris)
        {
            for (int neighbor : nearbyPaths(robot))
            {
                if (neighbor != robot)
                {
                    enqueue(neighbor);
                }
            }
        }

        // Debris behind all three relevant robots can never
        // contribute to any future signal.
        for (int path : nearbyPaths(robot))
        {
            int earliestPosition = position[path];

            for (int observer : nearbyPaths(path))
            {
                earliestPosition =
                    std::min(earliestPosition, position[observer]);
            }

            auto &discoveries = debris[path];
            const auto firstUseful = std::lower_bound(
                discoveries.begin(),
                discoveries.end(),
                earliestPosition - SIGNAL_RANGE);

            discoveries.erase(discoveries.begin(), firstUseful);
        }

        // Remove outdated entries periodically to bound queue memory.
        if (candidates.size() > 3 * static_cast<std::size_t>(n))
        {
            std::priority_queue<Candidate> fresh;
            candidates.swap(fresh);

            for (int candidate = 0; candidate < n; ++candidate)
            {
                enqueue(candidate);
            }
        }
    }

    return SearchResult{false, Location{}};
}
