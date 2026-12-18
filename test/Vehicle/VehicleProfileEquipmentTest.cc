#include "VehicleProfileEquipmentTest.h"

#include <QtTest/QTest>

#include "Gimbal.h"
#include "GimbalController.h"
#include "LinkManager.h"
#include "MavlinkCameraControlInterface.h"
#include "MockConfiguration.h"
#include "MockLink.h"
#include "MultiVehicleManager.h"
#include "QGCCameraManager.h"
#include "QmlObjectListModel.h"
#include "SimulatedCameraControl.h"
#include "Vehicle.h"
#include "VehicleProfileManager.h"

namespace {

QString profileId(Vehicle* vehicle)
{
    return MultiVehicleManager::instance()->vehicleProfileManager()->infoForVehicle(vehicle).value(QStringLiteral("profileId")).toString();
}

QVariantList items(const QVariantMap& equipment, const char* group)
{
    return equipment.value(QString::fromLatin1(group)).toMap().value(QStringLiteral("items")).toList();
}

/// MockLink simulates two cameras; the first is mounted on the gimbal
QVariantMap firstCamera(const QVariantMap& equipment)
{
    for (const QVariant& camera : items(equipment, "cameras")) {
        if (camera.toMap().value(QStringLiteral("detectedKey")).toString() == QLatin1String("camera:MockLink|MockCam 1")) {
            return camera.toMap();
        }
    }
    return {};
}

QString presence(const QVariantMap& equipment, const char* group)
{
    return equipment.value(QString::fromLatin1(group)).toMap().value(QStringLiteral("presence")).toString();
}

bool equipmentDiscovered(Vehicle* vehicle)
{
    QGCCameraManager* const cameraManager = vehicle->cameraManager();
    if (!cameraManager || (cameraManager->cameras()->count() == 0) || qobject_cast<SimulatedCameraControl*>(cameraManager->cameras()->get(0))) {
        return false;
    }
    QmlObjectListModel* const gimbals = vehicle->gimbalController()->gimbals();
    return (gimbals->count() == 1) && !qobject_cast<Gimbal*>(gimbals->get(0))->deviceName().isEmpty();
}

}  // namespace

void VehicleProfileEquipmentTest::cleanup()
{
    _disconnectVehicle();
    VehicleTestManualConnect::cleanup();
}

Vehicle* VehicleProfileEquipmentTest::_connectVehicle(MAV_TYPE vehicleType, bool withEquipment)
{
    LinkManager::instance()->setConnectionsAllowed();
    auto* const mockConfig = new MockConfiguration(QStringLiteral("Profile equipment"));
    mockConfig->setFirmwareType(MAV_AUTOPILOT_PX4);
    mockConfig->setVehicleType(vehicleType);
    mockConfig->setEnableCamera(withEquipment);
    mockConfig->setEnableGimbal(withEquipment);
    if (!MockLink::startMockLink(mockConfig)) {
        return nullptr;
    }

    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    const bool connected = QTest::qWaitFor(
        [multiVehicleManager]() { return multiVehicleManager->activeVehicle() && multiVehicleManager->activeVehicle()->isInitialConnectComplete(); }, TestTimeout::longMs());
    if (!connected) {
        return nullptr;
    }
    Vehicle* const vehicle = multiVehicleManager->activeVehicle();
    if (withEquipment && !QTest::qWaitFor([vehicle]() { return equipmentDiscovered(vehicle); }, TestTimeout::longMs())) {
        return nullptr;
    }
    return vehicle;
}

void VehicleProfileEquipmentTest::_disconnectVehicle()
{
    LinkManager::instance()->disconnectAll();
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    QTRY_VERIFY_WITH_TIMEOUT(multiVehicleManager->vehicles()->count() == 0 && !multiVehicleManager->activeVehicle(), TestTimeout::mediumMs());
}

QVariantMap VehicleProfileEquipmentTest::_equipment(const QString& profileId)
{
    for (const QVariant& profile : MultiVehicleManager::instance()->vehicleProfileManager()->profiles()) {
        if (profile.toMap().value(QStringLiteral("id")).toString() == profileId) {
            return profile.toMap().value(QStringLiteral("equipment")).toMap();
        }
    }
    return {};
}

void VehicleProfileEquipmentTest::_detectedEquipmentIsRecorded()
{
    VehicleProfileManager* const manager = MultiVehicleManager::instance()->vehicleProfileManager();
    Vehicle* vehicle = _connectVehicle(MAV_TYPE_HEXAROTOR, true);
    QVERIFY(vehicle);
    const QString id = profileId(vehicle);
    QVERIFY(!id.isEmpty());

    QVariantMap equipment = _equipment(id);
    QCOMPARE(presence(equipment, "cameras"), QStringLiteral("present"));
    QCOMPARE(presence(equipment, "gimbals"), QStringLiteral("present"));
    QCOMPARE(items(equipment, "cameras").size(), 2);
    QCOMPARE(items(equipment, "gimbals").size(), 1);
    QVariantMap camera = firstCamera(equipment);
    QVariantMap gimbal = items(equipment, "gimbals").first().toMap();
    QCOMPARE(camera.value(QStringLiteral("make")).toString(), QStringLiteral("MockLink"));
    QCOMPARE(camera.value(QStringLiteral("model")).toString(), QStringLiteral("MockCam 1"));
    QCOMPARE(camera.value(QStringLiteral("imageWidthPx")).toInt(), 1920);
    QCOMPARE(camera.value(QStringLiteral("imageHeightPx")).toInt(), 1080);
    QCOMPARE(camera.value(QStringLiteral("variableZoom")).toString(), QStringLiteral("yes"));
    // MockLink reports the sensor size and focal length as unknown
    QVERIFY(!camera.contains(QStringLiteral("sensorWidthMm")));
    QVERIFY(!camera.contains(QStringLiteral("focalLengthMm")));
    QCOMPARE(gimbal.value(QStringLiteral("model")).toString(), QStringLiteral("MockVendor MockGimbal"));
    QCOMPARE(gimbal.value(QStringLiteral("supportsRetract")).toString(), QStringLiteral("yes"));
    // The camera reports the gimbal it is mounted on
    QCOMPARE(gimbal.value(QStringLiteral("cameraIds")).toList(), QVariantList{camera.value(QStringLiteral("id"))});

    // What the user changes is kept on later connections, and nothing is added twice
    camera.insert(QStringLiteral("model"), QStringLiteral("Edited model"));
    gimbal.insert(QStringLiteral("supportsRetract"), QStringLiteral("no"));
    QVariantMap cameras = equipment.value(QStringLiteral("cameras")).toMap();
    QVariantMap gimbals = equipment.value(QStringLiteral("gimbals")).toMap();
    QVariantList cameraItems = items(equipment, "cameras");
    for (QVariant& cameraItem : cameraItems) {
        if (cameraItem.toMap().value(QStringLiteral("id")) == camera.value(QStringLiteral("id"))) {
            cameraItem = camera;
        }
    }
    cameras.insert(QStringLiteral("items"), cameraItems);
    gimbals.insert(QStringLiteral("items"), QVariantList{gimbal});
    equipment.insert(QStringLiteral("cameras"), cameras);
    equipment.insert(QStringLiteral("gimbals"), gimbals);
    QVERIFY2(manager->saveEquipment(id, equipment), qPrintable(manager->errorMessage()));
    _disconnectVehicle();

    vehicle = _connectVehicle(MAV_TYPE_HEXAROTOR, true);
    QVERIFY(vehicle);
    QCOMPARE(profileId(vehicle), id);
    equipment = _equipment(id);
    QCOMPARE(items(equipment, "cameras").size(), 2);
    QCOMPARE(items(equipment, "gimbals").size(), 1);
    QCOMPARE(firstCamera(equipment).value(QStringLiteral("model")).toString(), QStringLiteral("Edited model"));
    QCOMPARE(items(equipment, "gimbals").first().toMap().value(QStringLiteral("supportsRetract")).toString(), QStringLiteral("no"));
}

void VehicleProfileEquipmentTest::_notInstalledIsRespected()
{
    VehicleProfileManager* const manager = MultiVehicleManager::instance()->vehicleProfileManager();
    Vehicle* vehicle = _connectVehicle(MAV_TYPE_OCTOROTOR, true);
    QVERIFY(vehicle);
    const QString id = profileId(vehicle);
    QVariantMap equipment = _equipment(id);
    QCOMPARE(items(equipment, "cameras").size(), 2);

    // The user marks cameras as not installed
    equipment.insert(QStringLiteral("cameras"), QVariantMap{{QStringLiteral("presence"), QStringLiteral("absent")}, {QStringLiteral("items"), QVariantList{}}});
    QVariantMap gimbals = equipment.value(QStringLiteral("gimbals")).toMap();
    QVariantMap gimbal = gimbals.value(QStringLiteral("items")).toList().first().toMap();
    gimbal.insert(QStringLiteral("cameraIds"), QVariantList{});
    gimbals.insert(QStringLiteral("items"), QVariantList{gimbal});
    equipment.insert(QStringLiteral("gimbals"), gimbals);
    QVERIFY2(manager->saveEquipment(id, equipment), qPrintable(manager->errorMessage()));
    _disconnectVehicle();

    vehicle = _connectVehicle(MAV_TYPE_OCTOROTOR, true);
    QVERIFY(vehicle);
    equipment = _equipment(id);
    QCOMPARE(presence(equipment, "cameras"), QStringLiteral("absent"));
    QVERIFY(items(equipment, "cameras").isEmpty());
    QCOMPARE(manager->infoForVehicle(vehicle).value(QStringLiteral("declinedEquipment")).toStringList(),
             (QStringList{QStringLiteral("MockLink MockCam 1"), QStringLiteral("MockLink MockCam 2")}));

    // One step adds it, linked to its gimbal
    QVERIFY2(manager->addDeclinedEquipment(vehicle), qPrintable(manager->errorMessage()));
    QVERIFY(manager->infoForVehicle(vehicle).value(QStringLiteral("declinedEquipment")).toStringList().isEmpty());
    equipment = _equipment(id);
    QCOMPARE(presence(equipment, "cameras"), QStringLiteral("present"));
    QCOMPARE(items(equipment, "cameras").size(), 2);
    const QVariant cameraId = firstCamera(equipment).value(QStringLiteral("id"));
    QCOMPARE(items(equipment, "gimbals").first().toMap().value(QStringLiteral("cameraIds")).toList(), QVariantList{cameraId});
    QVERIFY(!manager->addDeclinedEquipment(vehicle));
}

void VehicleProfileEquipmentTest::_simulatedCameraIsNotRecorded()
{
    Vehicle* const vehicle = _connectVehicle(MAV_TYPE_TRICOPTER, false);
    QVERIFY(vehicle);
    QVERIFY(qobject_cast<SimulatedCameraControl*>(vehicle->cameraManager()->cameras()->get(0)));
    const QVariantMap equipment = _equipment(profileId(vehicle));
    QVERIFY(items(equipment, "cameras").isEmpty());
    QVERIFY(items(equipment, "gimbals").isEmpty());
    QVERIFY(presence(equipment, "cameras") != QStringLiteral("present"));
}

UT_REGISTER_TEST(VehicleProfileEquipmentTest, TestLabel::Integration, TestLabel::Vehicle)
