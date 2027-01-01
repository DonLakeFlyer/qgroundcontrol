#include "PlanTerrainStatusUITest.h"

#include <algorithm>

#include <QtCore/QUrl>
#include <QtGui/QColor>
#include <QtPositioning/QGeoCoordinate>
#include <QtQuick/QQuickItem>
#include <QtQuick/QQuickWindow>
#include <QtTest/QTest>

#include "Fact.h"
#include "GeoMapCamera.h"
#include "MissionController.h"
#include "PlanViewSettings.h"
#include "QGCMapPolygon.h"
#include "QGCPalette.h"
#include "QGroundControlQmlGlobal.h"
#include "QmlObjectListModel.h"
#include "SettingsManager.h"
#include "SimpleMissionItem.h"
#include "TerrainProfile.h"
#include "TerrainTest.h"
#include "VisualMissionItem.h"

UT_REGISTER_TEST(PlanTerrainStatusUITest)

namespace {

constexpr double kLegLength = 1000;
const QString kPanel = QStringLiteral("terrainStatus_chart");
const QString kHitHeadline = QStringLiteral("terrainStatus_headline_hit");
const QString kFitButton = QStringLiteral("terrainStatus_fitButton");

}  // namespace

void PlanTerrainStatusUITest::_loadHillMission()
{
    QVERIFY_NO_FAILURE(_startPlanPanel());
    QVERIFY_NO_FAILURE(_setHomeAndOpenMission());

    MissionController* const controller = planView().missionController();
    const QGeoCoordinate start = TerrainTest::hillRegion().center().atDistanceAndAzimuth(kLegLength * 1.5, 270);
    for (int i = 0; i < 4; i++) {
        auto* const waypoint = qobject_cast<SimpleMissionItem*>(controller->insertSimpleMissionItem(start.atDistanceAndAzimuth(kLegLength * i, 90), -1));
        QVERIFY(waypoint);
        waypoint->setAltitudeFrame(QGroundControlQmlGlobal::AltitudeFrameAbsolute);
        waypoint->altitude()->setRawValue(100);
    }

    TerrainProfile* const profile = controller->terrainProfile();
    QVERIFY(profile);
    QVERIFY2(waitForCondition([&] { return !profile->loading() && (profile->places().count() == 1); }, TestTimeout::longMs(), QStringLiteral("hill found")),
             "The mission does not hit the hill");
    QVERIFY(findVisibleItem(_rootItem, kPanel));
}

QGeoCoordinate PlanTerrainStatusUITest::_cursorOnMap()
{
    const QQuickItem* const cursor = findItem(_rootItem, QStringLiteral("planView_terrainCursor"));
    return cursor ? cursor->property("coordinate").value<QGeoCoordinate>() : QGeoCoordinate();
}

void PlanTerrainStatusUITest::_headlineGoesToThePlaceOnTheMap()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    const QGeoCoordinate hill = TerrainTest::hillRegion().center();
    QVERIFY(!_cursorOnMap().isValid());

    QVERIFY(clickButton(kHitHeadline));
    QVERIFY2(waitForCondition([&] { return _cursorOnMap().isValid() && (_cursorOnMap().distanceTo(hill) < 50); }, TestTimeout::mediumMs(), QStringLiteral("place marked")),
             "The place where the mission hits the hill is not marked on the map");
    const PlanViewItems::GeoMap map = planView().geoMap();
    QVERIFY(map.camera);
    QVERIFY2(map.camera->center().distanceTo(hill) < 50, "The map did not go to where the mission hits the hill");
}

void PlanTerrainStatusUITest::_patternAreaKeepsItsColor_data()
{
    QTest::addColumn<QString>("itemName");
    QTest::addColumn<QString>("polygonProperty");
    QTest::addColumn<QString>("visualsName");

    QTest::newRow("survey") << QStringLiteral("Survey") << QStringLiteral("surveyAreaPolygon") << QStringLiteral("geoMapTransectStyleVisuals");
    QTest::newRow("structure scan") << QStringLiteral("Structure Scan") << QStringLiteral("structurePolygon") << QStringLiteral("geoMapStructureScanVisual");
}

void PlanTerrainStatusUITest::_patternAreaKeepsItsColor()
{
    QFETCH(const QString, itemName);
    QFETCH(const QString, polygonProperty);
    QFETCH(const QString, visualsName);

    QVERIFY_NO_FAILURE(_loadHillMission());

    const QGeoCoordinate hill = TerrainTest::hillRegion().center();
    const VisualMissionItem* const item = planView().missionController()->insertComplexMissionItem(itemName, hill, -1);
    QVERIFY(item);
    auto* const polygon = item->property(qPrintable(polygonProperty)).value<QGCMapPolygon*>();
    QVERIFY(polygon);
    PlanPanelUI::setSquareArea(polygon, hill, 200);
    QTRY_VERIFY_WITH_TIMEOUT(polygon->showAltColor(), TestTimeout::longMs());

    QQuickItem* visuals = nullptr;
    QTRY_VERIFY_WITH_TIMEOUT((visuals = findItem(_rootItem, visualsName)), TestTimeout::mediumMs());
    const auto areaHasColor = [&](QColor color) {
        color.setAlphaF(0.5F);
        const QList<QQuickItem*> children = visuals->findChildren<QQuickItem*>();
        return std::any_of(children.cbegin(), children.cend(), [&](const QQuickItem* child) { return child->property("fillColor").value<QColor>().rgba() == color.rgba(); });
    };
    QGCPalette palette;
    QVERIFY(areaHasColor(palette.surveyPolygonInterior()));
    QVERIFY(!areaHasColor(palette.surveyPolygonTerrainCollision()));

    // As in the Fly View, which doesn't mark the stretches
    QVERIFY(visuals->setProperty("areaShowsTerrainCollision", true));
    QVERIFY(areaHasColor(palette.surveyPolygonTerrainCollision()));
}

void PlanTerrainStatusUITest::_closedPanelWarns()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    SettingsManager::instance()->planViewSettings()->showMissionItemStatus()->setRawValue(false);
    const QString statsButton = QStringLiteral("planToolStrip_statsButton");
    QQuickItem* const button = findVisibleItem(_rootItem, statsButton);
    QVERIFY(button);
    const auto warns = [&] { return button->property("imageSource").toUrl().toString().contains(QStringLiteral("Yield")); };
    QVERIFY(warns());

    // High enough to clear the hill
    MissionController* const controller = planView().missionController();
    for (int i = 1; i < controller->visualItems()->count(); i++) {
        controller->visualItems()->value<SimpleMissionItem*>(i)->altitude()->setRawValue(500);
    }
    QVERIFY2(waitForCondition([&] { return !warns(); }, TestTimeout::mediumMs(), QStringLiteral("warning gone")), "The button still warns about a mission which is clear");

    QVERIFY(clickButton(statsButton));
    QVERIFY(findVisibleItem(_rootItem, kPanel));
}

void PlanTerrainStatusUITest::_waypointRowSelects()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    MissionController* const controller = planView().missionController();
    controller->setCurrentPlanViewSeqNum(1, true);
    // Nearer to waypoint 3, at two thirds of the way, than to any other
    QVERIFY(clickItemFraction(QStringLiteral("terrainStatus_waypointRow"), 0.6, 0.5));
    QTRY_COMPARE_WITH_TIMEOUT(controller->currentPlanViewSeqNum(), 3, TestTimeout::mediumMs());
}

void PlanTerrainStatusUITest::_zoomedChartFollowsTheSelection()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    MissionController* const controller = planView().missionController();
    controller->setCurrentPlanViewSeqNum(1, true);
    QQuickItem* const chart = findVisibleItem(_rootItem, kPanel);
    QVERIFY(chart);
    const auto viewBegin = [&] { return chart->property("viewBegin").toDouble(); };
    const auto viewEnd = [&] { return chart->property("viewEnd").toDouble(); };
    QVERIFY(!findItem(_rootItem, kFitButton)->isVisible());

    // At the left edge, which stays where it is
    const QPointF leftEdge = chart->mapToScene(QPointF(1, chart->height() / 2));
    for (int i = 0; i < 10; i++) {
        QTest::wheelEvent(_window, leftEdge, QPoint(0, 120));
    }
    QTRY_VERIFY_WITH_TIMEOUT(viewEnd() < kLegLength, TestTimeout::mediumMs());

    controller->setCurrentPlanViewSeqNum(3, true);
    QTRY_VERIFY_WITH_TIMEOUT((viewBegin() < kLegLength * 2) && (viewEnd() > kLegLength * 2), TestTimeout::mediumMs());

    QVERIFY(clickButton(kFitButton));
    QTRY_COMPARE_WITH_TIMEOUT(viewBegin(), 0., TestTimeout::mediumMs());
    QCOMPARE_GT(viewEnd(), kLegLength * 2.9);
}

void PlanTerrainStatusUITest::_dragScrollsTheZoomedChart()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    QQuickItem* const chart = findVisibleItem(_rootItem, kPanel);
    QVERIFY(chart);
    const PlanViewItems::GeoMap map = planView().geoMap();
    QVERIFY(map.camera);
    const QGeoCoordinate mapCenter = map.camera->center();
    const auto viewBegin = [&] { return chart->property("viewBegin").toDouble(); };
    const auto viewEnd = [&] { return chart->property("viewEnd").toDouble(); };
    const QPoint right = chart->mapToScene(QPointF(chart->width() * 0.75, chart->height() / 2)).toPoint();
    const QPoint left = chart->mapToScene(QPointF(chart->width() * 0.25, chart->height() / 2)).toPoint();

    // Nothing to scroll to with the whole mission in view
    dragMouse(right, left);
    QCOMPARE(viewBegin(), 0.);
    QCOMPARE_LT(map.camera->center().distanceTo(mapCenter), 1.);

    for (int i = 0; i < 5; i++) {
        QTest::wheelEvent(_window, chart->mapToScene(QPointF(1, chart->height() / 2)), QPoint(0, 120));
    }
    QTRY_VERIFY_WITH_TIMEOUT(viewEnd() < kLegLength * 2, TestTimeout::mediumMs());
    const double viewLength = viewEnd() - viewBegin();

    dragMouse(right, left);
    QCOMPARE_LT(map.camera->center().distanceTo(mapCenter), 1.);
    QCOMPARE_LT(qAbs(viewBegin() - (viewLength / 2)), viewLength * 0.05);
    QCOMPARE_LT(qAbs(viewEnd() - viewBegin() - viewLength), 1.);
}

void PlanTerrainStatusUITest::_cursorFollowsTheMouse()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    const QQuickItem* const chart = findVisibleItem(_rootItem, kPanel);
    QVERIFY(chart);
    const TerrainProfile* const profile = planView().missionController()->terrainProfile();
    const auto pointAt = [&](double fraction) { return chart->mapToScene(QPointF(chart->width() * fraction, chart->height() / 2)).toPoint(); };
    const auto cursorIsAt = [&](double fraction) {
        const QGeoCoordinate expected = profile->at(profile->totalDistance() * fraction)[QStringLiteral("coordinate")].value<QGeoCoordinate>();
        return _cursorOnMap().isValid() && (_cursorOnMap().distanceTo(expected) < profile->totalDistance() * 0.01);
    };

    for (const double fraction : {0.3, 0.5, 0.8}) {
        QTest::mouseMove(_window, pointAt(fraction));
        QTRY_VERIFY2_WITH_TIMEOUT(cursorIsAt(fraction), qPrintable(QString::number(fraction)), TestTimeout::shortMs());
    }

    // A click doesn't stop it
    QTest::mouseClick(_window, Qt::LeftButton, {}, pointAt(0.8));
    QTest::mouseMove(_window, pointAt(0.4));
    QTRY_VERIFY_WITH_TIMEOUT(cursorIsAt(0.4), TestTimeout::shortMs());

    QTest::mouseMove(_window, pointAt(0.4) - QPoint(0, 400));
    QTRY_VERIFY_WITH_TIMEOUT(!_cursorOnMap().isValid(), TestTimeout::shortMs());
}

void PlanTerrainStatusUITest::_clickOnTheChartSelects()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    MissionController* const controller = planView().missionController();
    controller->setCurrentPlanViewSeqNum(1, true);
    // Nearer to waypoint 3, at two thirds of the way, than to any other
    QVERIFY(clickItemFraction(kPanel, 0.6, 0.5));
    QTRY_COMPARE_WITH_TIMEOUT(controller->currentPlanViewSeqNum(), 3, TestTimeout::mediumMs());

    // A drag is no click, wherever it ends
    const QQuickItem* const chart = findVisibleItem(_rootItem, kPanel);
    QVERIFY(chart);
    dragMouse(chart->mapToScene(QPointF(chart->width() * 0.6, chart->height() / 2)).toPoint(), chart->mapToScene(QPointF(5, chart->height() / 2)).toPoint());
    QCOMPARE(controller->currentPlanViewSeqNum(), 3);
}

void PlanTerrainStatusUITest::_resizeLeavesTheMapAlone()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    const QQuickItem* const handle = findVisibleItem(_rootItem, QStringLiteral("terrainStatus_resizeHandle"));
    const QQuickItem* const chart = findVisibleItem(_rootItem, kPanel);
    QVERIFY(handle && chart);
    const PlanViewItems::GeoMap map = planView().geoMap();
    QVERIFY(map.camera);
    const QGeoCoordinate mapCenter = map.camera->center();
    const double height = chart->height();
    const QPoint start = handle->mapToScene(QPointF(handle->width() / 2, handle->height() / 2)).toPoint();

    dragMouse(start, start - QPoint(0, 80));
    QTRY_COMPARE_LT_WITH_TIMEOUT(qAbs(chart->height() - height - 80), 5., TestTimeout::mediumMs());
    QCOMPARE_LT(map.camera->center().distanceTo(mapCenter), 1.);
}

void PlanTerrainStatusUITest::_touchesLeaveTheMapAlone()
{
    QVERIFY_NO_FAILURE(_loadHillMission());

    MissionController* const controller = planView().missionController();
    controller->setCurrentPlanViewSeqNum(1, true);
    const QQuickItem* const chart = findVisibleItem(_rootItem, kPanel);
    QVERIFY(chart);
    const PlanViewItems::GeoMap map = planView().geoMap();
    QVERIFY(map.camera);
    const QGeoCoordinate mapCenter = map.camera->center();
    const double mapDistance = map.camera->distance();
    const auto viewLength = [&] { return chart->property("viewEnd").toDouble() - chart->property("viewBegin").toDouble(); };
    const double missionLength = viewLength();
    const auto pointAt = [&](double fraction) { return chart->mapToScene(QPointF(chart->width() * fraction, chart->height() / 2)).toPoint(); };
    QPointingDevice* const touchScreen = QTest::createTouchDevice();

    // One finger moves the cursor
    {
        QTest::QTouchEventSequence touch = QTest::touchEvent(_window, touchScreen, false);
        touch.press(0, pointAt(0.2)).commit();
        for (int i = 1; i <= 6; i++) {
            touch.move(0, pointAt(0.2 + (i * 0.05))).commit();
        }
        touch.release(0, pointAt(0.5)).commit();
    }
    const QGeoCoordinate middle = controller->terrainProfile()->at(missionLength / 2)[QStringLiteral("coordinate")].value<QGeoCoordinate>();
    QTRY_VERIFY_WITH_TIMEOUT(_cursorOnMap().isValid() && (_cursorOnMap().distanceTo(middle) < missionLength * 0.02), TestTimeout::mediumMs());
    QCOMPARE(viewLength(), missionLength);
    QCOMPARE(controller->currentPlanViewSeqNum(), 1);

    // Two fingers zoom
    {
        QTest::QTouchEventSequence touch = QTest::touchEvent(_window, touchScreen, false);
        touch.press(0, pointAt(0.4)).commit();
        touch.stationary(0).press(1, pointAt(0.6)).commit();
        for (int i = 1; i <= 5; i++) {
            touch.move(0, pointAt(0.4 - (i * 0.04))).move(1, pointAt(0.6 + (i * 0.04))).commit();
        }
        touch.release(0, pointAt(0.2)).release(1, pointAt(0.8)).commit();
    }
    QTRY_COMPARE_LT_WITH_TIMEOUT(qAbs(viewLength() - (missionLength / 3)), missionLength * 0.05, TestTimeout::mediumMs());
    QCOMPARE(controller->currentPlanViewSeqNum(), 1);

    QCOMPARE_LT(map.camera->center().distanceTo(mapCenter), 1.);
    QCOMPARE(map.camera->distance(), mapDistance);

    // A tap selects like a click. Only the leg from waypoint 2 to 3 is in view now
    QTest::touchEvent(_window, touchScreen).press(0, pointAt(0.8));
    QTest::touchEvent(_window, touchScreen).release(0, pointAt(0.8));
    QTRY_COMPARE_WITH_TIMEOUT(controller->currentPlanViewSeqNum(), 3, TestTimeout::mediumMs());
}
