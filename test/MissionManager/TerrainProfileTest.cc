#include "TerrainProfileTest.h"

#include "Fact.h"
#include "MissionController.h"
#include "MissionSettingsItem.h"
#include "PlanMasterController.h"
#include "PlanViewSettings.h"
#include "QGroundControlQmlGlobal.h"
#include "QmlObjectListModel.h"
#include "SettingsManager.h"
#include "SimpleMissionItem.h"
#include "SurveyComplexItem.h"
#include "TerrainProfile.h"
#include "TerrainTest.h"

namespace {

using Frame = QGroundControlQmlGlobal;

constexpr double kFlat = UnitTestTerrainData::Flat10Region::amslElevation;

/// "hit between 1 and 2, low in Survey"
QString describePlaces(const TerrainProfile* profile)
{
    QStringList parts;
    for (const QVariant& place : profile->places()) {
        const QVariantMap map = place.toMap();
        parts.append((map[QStringLiteral("hit")].toBool() ? QStringLiteral("hit ") : QStringLiteral("low ")) + map[QStringLiteral("location")].toString());
    }
    return parts.join(QStringLiteral(", "));
}

}  // namespace

SimpleMissionItem* TerrainProfileTest::_addWaypoint(const QGeoCoordinate& coordinate, double altitude, int altitudeFrame)
{
    auto* const waypoint = qobject_cast<SimpleMissionItem*>(_missionController->insertSimpleMissionItem(coordinate, -1));
    if (waypoint) {
        waypoint->setAltitudeFrame(static_cast<Frame::AltitudeFrame>(altitudeFrame));
        waypoint->altitude()->setRawValue(altitude);
    }
    return waypoint;
}

TerrainProfile* TerrainProfileTest::_profile() const
{
    return _missionController->terrainProfile();
}

bool TerrainProfileTest::_waitForProfile(double totalDistance)
{
    return QTest::qWaitFor([&] { return (qAbs(_profile()->totalDistance() - totalDistance) < 1.0) && !_profile()->loading(); }, TestTimeout::longMs());
}

void TerrainProfileTest::_ridgeBetweenTwoWaypointsIsAHit()
{
    _initForFirmwareType(MAV_AUTOPILOT_PX4);

    // Both waypoints are 90 m above the ground, on either side of a hill 360 m high
    const QGeoCoordinate hill = TerrainTest::hillRegion().center();
    SimpleMissionItem* const first = _addWaypoint(hill.atDistanceAndAzimuth(1000, 270), 100, Frame::AltitudeFrameAbsolute);
    QVERIFY(first);
    QVERIFY(_addWaypoint(hill.atDistanceAndAzimuth(1000, 90), 100, Frame::AltitudeFrameAbsolute));
    QVERIFY(_waitForProfile(2000));

    QTRY_COMPARE_WITH_TIMEOUT(describePlaces(_profile()), QStringLiteral("hit between 1 and 2"), TestTimeout::mediumMs());
    const QVariantMap place = _profile()->places().first().toMap();
    QCOMPARE_LT(qAbs(place[QStringLiteral("lowest")].toDouble() + 260), 5.);
    QCOMPARE_LT(qAbs(place[QStringLiteral("lowestDistance")].toDouble() - 1000), 30.);

    const QVariantMap top = _profile()->at(1000);
    QCOMPARE_LT(top[QStringLiteral("coordinate")].value<QGeoCoordinate>().distanceTo(hill), 5.);
    QCOMPARE(top[QStringLiteral("flightAlt")].toDouble(), 100.);
    QVERIFY(_profile()->at(2100).isEmpty());

    // The map colors the leg from the same result
    const QVariantList stretches = _profile()->legStretches(first);
    QVERIFY(!stretches.isEmpty());
    const double begin = stretches.first().toMap()[QStringLiteral("begin")].toDouble() * 2000;
    QCOMPARE_LT(qAbs(begin - place[QStringLiteral("begin")].toDouble()), 1.);
}

void TerrainProfileTest::_minimumClearanceSettingDecidesWhatIsLow()
{
    _initForFirmwareType(MAV_AUTOPILOT_PX4);

    const QGeoCoordinate start = TerrainTest::flat10Region().center();
    QVERIFY(_addWaypoint(start, kFlat + 30, Frame::AltitudeFrameAbsolute));
    QVERIFY(_addWaypoint(start.atDistanceAndAzimuth(500, 0), kFlat + 30, Frame::AltitudeFrameAbsolute));
    QVERIFY(_waitForProfile(500));

    QTRY_COMPARE_WITH_TIMEOUT(_profile()->lowest()[QStringLiteral("lowest")].toDouble(), 30., TestTimeout::mediumMs());
    QCOMPARE(describePlaces(_profile()), QString());

    SettingsManager::instance()->planViewSettings()->minimumTerrainClearance()->setRawValue(50);
    QTRY_COMPARE_WITH_TIMEOUT(describePlaces(_profile()), QStringLiteral("low between 1 and 2"), TestTimeout::mediumMs());
}

void TerrainProfileTest::_checksDependOnTheLeg_data()
{
    QTest::addColumn<int>("lastCommand");
    QTest::addColumn<double>("lastHeight");
    QTest::addColumn<int>("frame");
    QTest::addColumn<QString>("places");

    QTest::newRow("waypoint") << int(MAV_CMD_NAV_WAYPOINT) << 5. << int(Frame::AltitudeFrameRelative) << "low between 2 and 3";
    QTest::newRow("waypoint on the ground") << int(MAV_CMD_NAV_WAYPOINT) << -5. << int(Frame::AltitudeFrameRelative) << "hit between 2 and 3";
    QTest::newRow("following the terrain") << int(MAV_CMD_NAV_WAYPOINT) << 5. << int(Frame::AltitudeFrameTerrain) << "low between 2 and 3";
    QTest::newRow("landing") << int(MAV_CMD_NAV_LAND) << 0. << int(Frame::AltitudeFrameRelative) << "";
    QTest::newRow("return to launch") << int(MAV_CMD_NAV_RETURN_TO_LAUNCH) << 0. << int(Frame::AltitudeFrameRelative) << "";
}

void TerrainProfileTest::_checksDependOnTheLeg()
{
    QFETCH(int, lastCommand);
    QFETCH(double, lastHeight);
    QFETCH(int, frame);
    QFETCH(QString, places);

    // A fixed wing takes off from the ground and returns down to it
    _initForVehicleType(MAV_AUTOPILOT_ARDUPILOTMEGA, MAV_TYPE_FIXED_WING);

    const QGeoCoordinate home = TerrainTest::flat10Region().center();
    _missionController->setHomePosition(QGeoCoordinate(home.latitude(), home.longitude(), kFlat));
    QVERIFY(_missionController->insertTakeoffItem(home.atDistanceAndAzimuth(300, 0), 1));
    QVERIFY(_addWaypoint(home.atDistanceAndAzimuth(600, 0), 50, Frame::AltitudeFrameRelative));
    SimpleMissionItem* const last = _addWaypoint(home.atDistanceAndAzimuth(900, 0), lastHeight, frame);
    QVERIFY(last);
    last->setCommand(static_cast<MAV_CMD>(lastCommand));
    last->altitude()->setRawValue(lastHeight);

    QTRY_VERIFY_WITH_TIMEOUT(!_profile()->loading() && (_profile()->waypoints().count() >= 3), TestTimeout::longMs());
    QTRY_COMPARE_WITH_TIMEOUT(_profile()->missingDistance(), 0., TestTimeout::longMs());
    QTRY_COMPARE_WITH_TIMEOUT(describePlaces(_profile()), places, TestTimeout::mediumMs());
}

void TerrainProfileTest::_surveyLegsAreChecked()
{
    _initForFirmwareType(MAV_AUTOPILOT_PX4);

    const QGeoCoordinate center = TerrainTest::flat10Region().center();
    _missionController->setHomePosition(QGeoCoordinate(center.latitude(), center.longitude(), kFlat));
    auto* const survey = qobject_cast<SurveyComplexItem*>(_missionController->insertComplexMissionItem(SurveyComplexItem::canonicalName, center, 1));
    QVERIFY(survey);
    survey->surveyAreaPolygon()->appendVertices(QList<QGeoCoordinate>{
        center.atDistanceAndAzimuth(200, 315), center.atDistanceAndAzimuth(200, 45), center.atDistanceAndAzimuth(200, 135), center.atDistanceAndAzimuth(200, 225)});
    survey->cameraCalc()->distanceToSurface()->setRawValue(12);

    QTRY_COMPARE_WITH_TIMEOUT(describePlaces(_profile()), QStringLiteral("low in Survey"), TestTimeout::longMs());
    QVERIFY(!_profile()->patternLowPath().isEmpty());
    QVERIFY(_profile()->patternHitPath().isEmpty());

    const QVariantMap waypoint = _profile()->waypoints().last().toMap();
    QCOMPARE(waypoint[QStringLiteral("patternName")].toString(), survey->patternName());
    QCOMPARE(waypoint[QStringLiteral("end")].toDouble(), _profile()->totalDistance());
}

void TerrainProfileTest::_landingPatternIsApproachedInTheAir()
{
    _initForVehicleType(MAV_AUTOPILOT_PX4, MAV_TYPE_FIXED_WING);

    // The approach starts 5 m above the ground: too low on the way there, while the way down from it isn't
    const QGeoCoordinate home = TerrainTest::flat10Region().center();
    _missionController->setHomePosition(QGeoCoordinate(home.latitude(), home.longitude(), kFlat));
    QVERIFY(_addWaypoint(home.atDistanceAndAzimuth(300, 0), 50, Frame::AltitudeFrameRelative));
    VisualMissionItem* const landing = _missionController->insertLandItem(home.atDistanceAndAzimuth(1500, 0), 2);
    QVERIFY(landing);
    landing->applyNewAltitude(5);

    QTRY_COMPARE_WITH_TIMEOUT(describePlaces(_profile()), QStringLiteral("low between 1 and 2"), TestTimeout::longMs());
}

void TerrainProfileTest::_vehiclesWhichDontFlyHaveNoClearance_data()
{
    QTest::addColumn<int>("vehicleType");
    QTest::addColumn<bool>("hasPath");

    QTest::newRow("rover") << int(MAV_TYPE_GROUND_ROVER) << false;
    QTest::newRow("submarine") << int(MAV_TYPE_SUBMARINE) << true;
}

void TerrainProfileTest::_vehiclesWhichDontFlyHaveNoClearance()
{
    QFETCH(int, vehicleType);
    QFETCH(bool, hasPath);

    _initForVehicleType(MAV_AUTOPILOT_ARDUPILOTMEGA, static_cast<MAV_TYPE>(vehicleType));

    const QGeoCoordinate start = TerrainTest::flat10Region().center();
    QVERIFY(_addWaypoint(start, 0, Frame::AltitudeFrameAbsolute));
    QVERIFY(_addWaypoint(start.atDistanceAndAzimuth(500, 0), 0, Frame::AltitudeFrameAbsolute));

    // A rover's path starts at home, which adds to its length
    QTRY_VERIFY_WITH_TIMEOUT(_profile()->hasTerrain() && !_profile()->loading() && (_profile()->totalDistance() > 499), TestTimeout::longMs());
    QVERIFY(!_profile()->clearanceSupported());
    QCOMPARE(describePlaces(_profile()), QString());
    QCOMPARE(!qIsNaN(_profile()->at(_profile()->totalDistance() - 250)[QStringLiteral("flightAlt")].toDouble()), hasPath);
}

void TerrainProfileTest::_failedTerrainQueryIsMissingNotLoading()
{
    _initForFirmwareType(MAV_AUTOPILOT_PX4);

    // Beyond the latitude which the terrain data covers
    const QGeoCoordinate start(87, 10);
    QVERIFY(_addWaypoint(start, 100, Frame::AltitudeFrameAbsolute));
    QVERIFY(_addWaypoint(start.atDistanceAndAzimuth(500, 90), 100, Frame::AltitudeFrameAbsolute));
    QVERIFY(_waitForProfile(500));

    QTRY_COMPARE_WITH_TIMEOUT(_profile()->missingDistance(), _profile()->totalDistance(), TestTimeout::mediumMs());
    QVERIFY(!_profile()->hasTerrain());
    QVERIFY(_profile()->lowest().isEmpty());
}

void TerrainProfileTest::_flyViewHasNoProfile()
{
    PlanMasterController flyViewController;
    flyViewController.setFlyView(true);
    flyViewController.start();
    QVERIFY(!flyViewController.missionController()->terrainProfile());
}

UT_REGISTER_TEST(TerrainProfileTest)
