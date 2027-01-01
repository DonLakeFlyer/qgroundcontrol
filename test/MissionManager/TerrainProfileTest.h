#pragma once

#include <QtCore/QVariantMap>
#include <QtPositioning/QGeoCoordinate>

#include "MissionControllerTestBase.h"

class SimpleMissionItem;
class TerrainProfile;

class TerrainProfileTest : public MissionControllerTestBase
{
    Q_OBJECT

private slots:
    void _ridgeBetweenTwoWaypointsIsAHit();
    void _minimumClearanceSettingDecidesWhatIsLow();
    void _checksDependOnTheLeg_data();
    void _checksDependOnTheLeg();
    void _surveyLegsAreChecked();
    void _landingPatternIsApproachedInTheAir();
    void _vehiclesWhichDontFlyHaveNoClearance_data();
    void _vehiclesWhichDontFlyHaveNoClearance();
    void _failedTerrainQueryIsMissingNotLoading();
    void _flyViewHasNoProfile();

private:
    SimpleMissionItem* _addWaypoint(const QGeoCoordinate& coordinate, double altitude, int altitudeFrame);
    TerrainProfile* _profile() const;
    bool _waitForProfile(double totalDistance);
};
