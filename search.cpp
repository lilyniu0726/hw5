/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"
#include <algorithm>

Search::Search(Mothership &mothership)
    : mothership(mothership), seafloorSurvey(mothership.getRobotCount())
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}

int Search::scoreNextBand(int robot, const std::vector<int> &lastSafeSegment) const
{
  int currentPosition = mothership.getRobotPosition(robot);
  int lastSegment = std::min(lastSafeSegment[robot], currentPosition + 1000);
  int highestSignal = 0;
  int lastChecked = currentPosition;

  for (int segment = currentPosition + 1; segment <= lastSegment; segment += 100) {
    int signal = seafloorSurvey.getSignalStrength(Location{robot, segment});
    highestSignal = std::max(highestSignal, signal);
    lastChecked = segment;
  }

  if (lastChecked != lastSegment) {
    int signal = seafloorSurvey.getSignalStrength(Location{robot, lastSegment});
    highestSignal = std::max(highestSignal, signal);
  }

  return highestSignal;
}

SearchResult Search::findShipwreck()
{
  /* TOY APPROACH - Depth First Search - (CHANGE OR REPLACE) */
  int robotCount = mothership.getRobotCount();
  const std::vector<Location> &abysses = mothership.getAbysses();
  std::vector<int> nearestAbyss(robotCount, TETHER_LENGTH + 1);

  for (const Location &abyss : abysses) {
    if (abyss.robot >= 0 && abyss.robot < robotCount) {
      nearestAbyss[abyss.robot] = std::min(nearestAbyss[abyss.robot], abyss.segment);
    }
  }

  std::vector<int> lastSafeSegment(robotCount);
  for (int robot = 0; robot < robotCount; ++robot) {
    lastSafeSegment[robot] = std::min(TETHER_LENGTH, nearestAbyss[robot] - 1);
  }

  if (robotCount > 1000) {
    for (int robot = 0; robot < robotCount; ++robot) {
      if (mothership.getRobotPosition(robot) >= lastSafeSegment[robot]) {
        continue;
      }
      if (mothership.getActiveRobot() != robot) {
        mothership.switchToRobot(robot);
      }

      while (mothership.getRobotPosition(robot) < lastSafeSegment[robot]) {
        int safeDistance = lastSafeSegment[robot] - mothership.getRobotPosition(robot);
        DriveResult result = mothership.driveActiveRobot(std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));
        int newPosition = mothership.getRobotPosition(robot);

        if (result.reason == DriveStopReason::ShipwreckFound) {
          return SearchResult{true, Location{robot, newPosition}};
        }
        if (result.reason == DriveStopReason::DebrisFound) {
          seafloorSurvey.recordDebris(Location{robot, newPosition});
        }
      }
    }
    return SearchResult{false, Location{}};
  }

  std::vector<int> signalScores(robotCount, 0);
  bool hasDiscoveredDebris = false;

  while (true) {
    int selectedRobot = -1;
    int highestSignal = 0;
    int activeRobot = mothership.getActiveRobot();

    if (hasDiscoveredDebris) {
      for (int robot = 0; robot < robotCount; ++robot) {
        if (mothership.getRobotPosition(robot) >= lastSafeSegment[robot]) {
          continue;
        }
        if (signalScores[robot] > highestSignal ||
            (signalScores[robot] == highestSignal && signalScores[robot] > 0 && robot == activeRobot)) {
          highestSignal = signalScores[robot];
          selectedRobot = robot;
        }
      }
    }

    if (selectedRobot == -1) {
      int leastPosition = TETHER_LENGTH + 1;
      for (int robot = 0; robot < robotCount; ++robot) {
        int position = mothership.getRobotPosition(robot);
        if (position < lastSafeSegment[robot] &&
            (position < leastPosition || (position == leastPosition && robot == activeRobot))) {
          leastPosition = position;
          selectedRobot = robot;
        }
      }
    }

    if (selectedRobot == -1) {
      return SearchResult{false, Location{}};
    }

    if (mothership.getActiveRobot() != selectedRobot) {
      mothership.switchToRobot(selectedRobot);
    }

    int batchEnd = std::min(lastSafeSegment[selectedRobot],
                            mothership.getRobotPosition(selectedRobot) + 1000);
    bool foundDebris = false;

    while (mothership.getRobotPosition(selectedRobot) < batchEnd) {
      int safeDistance = batchEnd - mothership.getRobotPosition(selectedRobot);
      DriveResult result = mothership.driveActiveRobot(std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));
      int newPosition = mothership.getRobotPosition(selectedRobot);

      if (result.reason == DriveStopReason::ShipwreckFound) {
        return SearchResult{true, Location{selectedRobot, newPosition}};
      }
      if (result.reason == DriveStopReason::DebrisFound) {
        seafloorSurvey.recordDebris(Location{selectedRobot, newPosition});
        hasDiscoveredDebris = true;
        foundDebris = true;
        break;
      }
    }

    if (hasDiscoveredDebris) {
      int leftRobot = (selectedRobot + robotCount - 1) % robotCount;
      int rightRobot = (selectedRobot + 1) % robotCount;

      signalScores[selectedRobot] = scoreNextBand(selectedRobot, lastSafeSegment);
      if (leftRobot != selectedRobot) {
        signalScores[leftRobot] = scoreNextBand(leftRobot, lastSafeSegment);
      }
      if (rightRobot != selectedRobot && rightRobot != leftRobot) {
        signalScores[rightRobot] = scoreNextBand(rightRobot, lastSafeSegment);
      }

      if (!foundDebris) {
        signalScores[selectedRobot] = scoreNextBand(selectedRobot, lastSafeSegment);
      }
    }
  }
}