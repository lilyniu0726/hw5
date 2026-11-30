/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#include "seafloor_survey.h"
#include <algorithm>

SeafloorSurvey::SeafloorSurvey(int robotCount)
    : debrisLocations(robotCount)
{
}

void SeafloorSurvey::recordDebris(Location location)
{
  if (location.robot >= 0 && location.robot < static_cast<int>(debrisLocations.size())) {
    debrisLocations[location.robot].push_back(location.segment);
  }
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
  int robotCount = static_cast<int>(debrisLocations.size());
  if (robotCount == 0 || location.robot < 0 || location.robot >= robotCount) {
    return 0;
  }

  int firstSegment = std::max(0, location.segment - SIGNAL_RANGE);
  int lastSegment = std::min(TETHER_LENGTH, location.segment + SIGNAL_RANGE);
  int robot_num = location.robot;
  int signalStrength = 0;

  int robotsToCheck[3] = {robot_num, (robot_num + robotCount - 1) % robotCount, 
    (robot_num + 1) % robotCount};
  int pathsToCheck = 3;

  if (robotCount == 1) {
    pathsToCheck = 1;
  } else if (robotCount == 2) {
    pathsToCheck = 2;
    robotsToCheck[1] = 1 - robot_num;
  }

  for (int i = 0; i < pathsToCheck; ++i) {
    const std::vector<int> &path = debrisLocations[robotsToCheck[i]];
    std::vector<int>::const_iterator first = std::lower_bound(path.begin(), path.end(), firstSegment);
    std::vector<int>::const_iterator afterLast = std::upper_bound(path.begin(), path.end(), lastSegment);
    signalStrength += static_cast<int>(afterLast - first);
  }

  return signalStrength;
}

/* EXAMPLE
bool SeafloorSurvey::hasDebris() const
{
  return !debrisLocations.empty();
}
*/