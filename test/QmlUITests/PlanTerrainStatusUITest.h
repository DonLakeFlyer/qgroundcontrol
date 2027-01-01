#pragma once

#include "PlanPanelUITestBase.h"

class QGeoCoordinate;

/// UI test for the terrain panel of the Plan View, and what the map shows of it. Tests are offline.
class PlanTerrainStatusUITest : public PlanPanelUITestBase
{
    Q_OBJECT

public:
    PlanTerrainStatusUITest() = default;

private slots:
    void _headlineGoesToThePlaceOnTheMap();
    void _patternAreaKeepsItsColor_data();
    void _patternAreaKeepsItsColor();
    void _closedPanelWarns();
    void _waypointRowSelects();
    void _zoomedChartFollowsTheSelection();
    void _dragScrollsTheZoomedChart();
    void _cursorFollowsTheMouse();
    void _clickOnTheChartSelects();
    void _resizeLeavesTheMapAlone();
    void _touchesLeaveTheMapAlone();

private:
    /// A level mission over the hill of the test terrain: waypoints 1 to 4, which hits the hill between 2 and 3
    void _loadHillMission();
    QGeoCoordinate _cursorOnMap();
};
