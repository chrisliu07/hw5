/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <queue>
#include <vector>

struct RobotPriority {
  int robot;
  int priority;
  int version;

  bool operator<(const RobotPriority &other) const {
    if (priority != other.priority) {
      return priority > other.priority;
    }

    return robot > other.robot;
  }
};

int countNearbyDebris(const std::vector<int> &debris, int segment, int range = SIGNAL_RANGE) {
  auto first = std::lower_bound(debris.begin(), debris.end(), segment - range);
  auto last = std::upper_bound(debris.begin(), debris.end(), segment + range);

  return last - first;
}

int getSignalStrength(const std::vector<std::vector<int>> &debris, int robot, int segment, int n, int range = SIGNAL_RANGE) {
  int left = (robot + n - 1) % n;
  int right = (robot + 1) % n;

  int signal = countNearbyDebris(debris[robot], segment, range);

  if (left != robot) {
    signal += countNearbyDebris(debris[left], segment, range);
  }

  if (right != robot && right != left) {
    signal += countNearbyDebris(debris[right], segment, range);
  }

  return signal;
}

int calculatePriority(const std::vector<std::vector<int>> &debris, int robot, int position, int limit, int n) {
  int signal = getSignalStrength(debris, robot, position, n);

  int aheadSignal = getSignalStrength(debris, robot, std::min(position + SIGNAL_RANGE, limit), n);

  int lead = getSignalStrength(debris, robot, position, n, 250000);

  int bonus = 50000 * std::min(lead, 20) + 10000 * std::min(std::max(signal, aheadSignal), 20);

  return position - bonus;
}

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

SearchResult Search::findShipwreck()
{
  int n = mothership.getRobotCount();
  
  if (n == 0) return SearchResult{false, Location{}};

  std::vector<int> positions(n, 0);
  std::vector<int> limits(n, TETHER_LENGTH);
  std::vector<int> versions(n, 0);
  std::vector<std::vector<int>> debris(n);

  std::priority_queue<RobotPriority> robots;

  for (const Location &abyss : mothership.getAbysses()) {
    limits[abyss.robot] = std::min(limits[abyss.robot], abyss.segment - 1);
  }

  for (int robot = 0; robot < n; robot++) {
    positions[robot] = mothership.getRobotPosition(robot);

    if (positions[robot] < limits[robot]) {
      robots.push(RobotPriority{robot, positions[robot], versions[robot]});
    }
  }

  while (!robots.empty()) {
    RobotPriority next = robots.top();
    robots.pop();

    int robot = next.robot;

    if (next.version != versions[robot]) continue;
    if (positions[robot] >= limits[robot]) continue;
    if (mothership.getActiveRobot() != robot) mothership.switchToRobot(robot);

    int batchSize = 10000;

    if (positions[robot] < 1000) batchSize = 1000;
    else if (positions[robot] < 10000) batchSize = 5000;

    int target = std::min(positions[robot] + batchSize, limits[robot]);

    bool foundDebris = false;

    while (positions[robot] < target) {
      int distance = std::min(MAX_SEGMENTS_PER_DRIVE, target - positions[robot]);

      DriveResult result = mothership.driveActiveRobot(distance);

      positions[robot] = mothership.getRobotPosition(robot);

      if (result.reason == DriveStopReason::ShipwreckFound) {
        return SearchResult{true, Location{robot, positions[robot]}};
      }

      if (result.reason == DriveStopReason::DebrisFound) {
        debris[robot].push_back(positions[robot]);

        if (!foundDebris) {
          target = std::min(target, positions[robot] + SIGNAL_RANGE);
        }

        foundDebris = true;
      }
    }

    if (positions[robot] < limits[robot]) {
      versions[robot]++;
      int priority = calculatePriority(debris, robot, positions[robot], limits[robot], n);
      robots.push(RobotPriority{robot, priority, versions[robot]});
    }

    if (foundDebris) {
      int left = (robot + n - 1) % n;
      int right = (robot + 1) % n;

      if (left != robot && positions[left] < limits[left]) {
        versions[left]++;
        int priority = calculatePriority(debris, left, positions[left], limits[left], n);
        robots.push(RobotPriority{left, priority, versions[left]});
      } 

      if (right != robot && right != left && positions[right]<limits[right]) {
        versions[right]++;
        int priority = calculatePriority(debris, right, positions[right], limits[right], n);
        robots.push(RobotPriority{right, priority, versions[right]});
      }
    }

    if (robots.size() > 2 * static_cast<std::size_t>(n)) {
      std::priority_queue<RobotPriority> rebuilt;

      for (int i = 0; i < n; i++) {
        if (positions[i] < limits[i]) {
          int priority = calculatePriority(debris, i, positions[i], limits[i], n);
          rebuilt.push(RobotPriority{i, priority, versions[i]});
        }
      }
      robots.swap(rebuilt);
    }
  }

  return SearchResult{false, Location{}};
}
