#include "ProfileCameraTest.h"

#include <cmath>
#include <limits>

#include <QtCore/QJsonObject>
#include <QtTest/QSignalSpy>

#include "CameraMetaData.h"
#include "ProfileCamera.h"
#include "QGCCameraManager.h"
#include "UnitTestList.h"
#include "VehicleProfileEquipment.h"

void ProfileCameraTest::_valuesStartUnknown()
{
    const ProfileCamera camera(QStringLiteral("camera-1"));

    QCOMPARE(camera.id(), QStringLiteral("camera-1"));
    QCOMPARE(camera.displayName(), QStringLiteral("camera-1"));
    QVERIFY(std::isnan(camera.sensorWidth()->rawValue().toDouble()));
    QVERIFY(std::isnan(camera.imageWidth()->rawValue().toDouble()));
    QVERIFY(std::isnan(camera.focalLength()->rawValue().toDouble()));
    QVERIFY(camera.model()->rawValue().toString().isEmpty());
    QCOMPARE(camera.photoCapture()->rawValue().toInt(), static_cast<int>(ProfileCamera::Unknown));
    QCOMPARE(camera.toJson(), QJsonObject({{QStringLiteral("id"), QStringLiteral("camera-1")}}));
}

void ProfileCameraTest::_jsonRoundTrip()
{
    const QJsonObject json{
        {QStringLiteral("id"), QStringLiteral("camera-2")},
        {QStringLiteral("detectedKey"), QStringLiteral("camera:Sony|A7R")},
        {QStringLiteral("label"), QStringLiteral("Mapping")},
        {QStringLiteral("model"), QStringLiteral("A7R")},
        {QStringLiteral("sensorWidthMm"), 35.9},
        {QStringLiteral("imageWidthPx"), 9504},
        {QStringLiteral("focalLengthMm"), 8.5},
        {QStringLiteral("variableZoom"), QStringLiteral("no")},
        {QStringLiteral("orientation"), QStringLiteral("portrait")},
    };

    ProfileCamera camera(QStringLiteral("camera-2"));
    QSignalSpy displayNameSpy(&camera, &ProfileCamera::displayNameChanged);
    camera.fromJson(json);

    QCOMPARE(camera.displayName(), QStringLiteral("Mapping"));
    QVERIFY(displayNameSpy.count() > 0);
    QCOMPARE(camera.focalLength()->rawValue().toDouble(), 8.5);
    QVERIFY(std::isnan(camera.sensorHeight()->rawValue().toDouble()));
    QCOMPARE(camera.variableZoom()->rawValue().toInt(), static_cast<int>(ProfileCamera::No));
    QCOMPARE(camera.orientation()->rawValue().toInt(), static_cast<int>(ProfileCamera::Portrait));
    QCOMPARE(camera.toJson(), json);

    camera.focalLength()->setRawValue(std::numeric_limits<double>::quiet_NaN());
    QVERIFY(std::isnan(camera.focalLength()->rawValue().toDouble()));
    // A cleared value keeps its entry, so detection does not fill it in again; one that never had a value has none
    QVERIFY(camera.toJson().value(QStringLiteral("focalLengthMm")).isNull());
    QVERIFY(!camera.toJson().contains(QStringLiteral("sensorHeightMm")));
}

void ProfileCameraTest::_invalidJsonValuesAreUnknown()
{
    ProfileCamera camera(QStringLiteral("camera-1"));
    camera.fromJson({
        {QStringLiteral("focalLengthMm"), QStringLiteral("8.5")},
        {QStringLiteral("photoCapture"), QStringLiteral("maybe")},
        {QStringLiteral("orientation"), 1},
    });

    QVERIFY(std::isnan(camera.focalLength()->rawValue().toDouble()));
    QCOMPARE(camera.photoCapture()->rawValue().toInt(), static_cast<int>(ProfileCamera::Unknown));
    QCOMPARE(camera.orientation()->rawValue().toInt(), static_cast<int>(ProfileCamera::OrientationUnknown));
}

void ProfileCameraTest::_knownCameraFillsSpecifications()
{
    VehicleProfileEquipment equipment;
    const QStringList names = equipment.knownCameraNames();
    QVERIFY(!names.isEmpty());
    const CameraMetaData* const known = QGCCameraManager::cameraList().first().value<CameraMetaData*>();
    QVERIFY(known);
    QCOMPARE(names.first(), known->canonicalName);

    const int index = equipment.addCamera();
    equipment.applyKnownCamera(index, 0);
    const ProfileCamera* const camera = equipment.camera(index);
    QVERIFY(camera);

    QCOMPARE(camera->model()->rawValue().toString(), known->model);
    QCOMPARE(camera->catalogName()->rawValue().toString(), known->canonicalName);
    QCOMPARE(camera->sensorWidth()->rawValue().toDouble(), known->sensorWidth);
    QCOMPARE(camera->imageHeight()->rawValue().toDouble(), known->imageHeight);
    QCOMPARE(camera->focalLength()->rawValue().toDouble(), known->focalLength);
    if (known->minTriggerInterval > 0) {
        QCOMPARE(camera->minPhotoInterval()->rawValue().toDouble(), known->minTriggerInterval);
    } else {
        QVERIFY(std::isnan(camera->minPhotoInterval()->rawValue().toDouble()));
    }
    QCOMPARE(camera->orientation()->rawValue().toInt(), static_cast<int>(known->landscape ? ProfileCamera::Landscape : ProfileCamera::Portrait));
}

void ProfileCameraTest::_equipmentRoundTrip()
{
    const QVariantMap document{
        {QStringLiteral("version"), 1},
        {QStringLiteral("cameras"),
         QVariantMap{{QStringLiteral("presence"), QStringLiteral("present")},
                     {QStringLiteral("items"), QVariantList{QVariantMap{{QStringLiteral("id"), QStringLiteral("camera-1")}, {QStringLiteral("focalLengthMm"), 8.5}}}}}},
        {QStringLiteral("gimbals"),
         QVariantMap{{QStringLiteral("presence"), QStringLiteral("present")},
                     {QStringLiteral("items"),
                      QVariantList{QVariantMap{{QStringLiteral("id"), QStringLiteral("gimbal-1")}, {QStringLiteral("cameraIds"), QVariantList{QStringLiteral("camera-1")}}}}}}},
    };

    VehicleProfileEquipment equipment;
    equipment.load(document);
    QCOMPARE(equipment.dirty(), false);
    QCOMPARE(equipment.cameras()->count(), 1);
    QCOMPARE(equipment.toVariantMap(), document);

    equipment.camera(0)->focalLength()->setRawValue(12.0);
    QCOMPARE(equipment.dirty(), true);

    equipment.load({});
    QCOMPARE(equipment.dirty(), false);
    QCOMPARE(equipment.cameras()->count(), 0);
    QCOMPARE(equipment.cameraPresence(), QStringLiteral("unknown"));
}

void ProfileCameraTest::_removingCameraClearsGimbalAssociation()
{
    VehicleProfileEquipment equipment;
    const int first = equipment.addCamera();
    const int second = equipment.addCamera();
    QCOMPARE(equipment.camera(second)->id(), QStringLiteral("camera-2"));
    equipment.setGimbals({
        {QStringLiteral("presence"), QStringLiteral("present")},
        {QStringLiteral("items"),
         QVariantList{
             QVariantMap{{QStringLiteral("id"), QStringLiteral("gimbal-1")}, {QStringLiteral("cameraIds"), QVariantList{QStringLiteral("camera-1"), QStringLiteral("camera-2")}}}}},
    });

    equipment.removeCamera(first);

    QCOMPARE(equipment.cameras()->count(), 1);
    QCOMPARE(equipment.camera(0)->id(), QStringLiteral("camera-2"));
    const QVariantMap gimbal = equipment.gimbals().value(QStringLiteral("items")).toList().first().toMap();
    QCOMPARE(gimbal.value(QStringLiteral("cameraIds")).toList(), QVariantList{QStringLiteral("camera-2")});
    QCOMPARE(equipment.addCamera(), 1);
    QCOMPARE(equipment.camera(1)->id(), QStringLiteral("camera-1"));
}

void ProfileCameraTest::_cameraValidation()
{
    VehicleProfileEquipment equipment;
    const int index = equipment.addCamera();
    ProfileCamera* const camera = equipment.camera(index);
    QVERIFY(equipment.cameraValidationError().isEmpty());

    camera->imageWidth()->setRawValue(4000.5);
    QVERIFY(!equipment.cameraValidationError().isEmpty());
    camera->imageWidth()->setRawValue(4000.0);
    QVERIFY(equipment.cameraValidationError().isEmpty());

    camera->minFocalLength()->setRawValue(24.0);
    QVERIFY(equipment.cameraValidationError().isEmpty());
    camera->maxFocalLength()->setRawValue(12.0);
    QVERIFY(!equipment.cameraValidationError().isEmpty());
}

UT_REGISTER_TEST(ProfileCameraTest, TestLabel::Unit, TestLabel::Vehicle)
