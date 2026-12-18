#include "VehicleProfileManagerTest.h"

#include <algorithm>

#include <QtCore/QDir>
#include <QtCore/QFile>
#include <QtCore/QStandardPaths>
#include <QtCore/QTemporaryDir>
#include <QtSql/QSqlError>
#include <QtSql/QSqlQuery>

#include "MultiVehicleManager.h"
#include "QGCSqlHelper.h"
#include "UnitTestList.h"
#include "Vehicle.h"
#include "VehicleProfileManager.h"

bool VehicleProfileManagerTest::_insertProfile(const QString& databasePath, const QString& id, const QString& name, const QString& uid, const QString& uid2, quint32 systemId)
{
    QGCSqlHelper::ScopedConnection connection(databasePath, false, QStringLiteral("VehicleProfileTest"));
    if (!connection.isValid()) {
        return false;
    }

    QSqlQuery query(connection.database());
    query.prepare(QStringLiteral(
        "INSERT INTO VehicleProfiles (id, name, firmware_type, vehicle_type, uid, uid2, last_seen_system_id) "
        "VALUES (?, ?, 3, 2, ?, ?, ?)"));
    query.addBindValue(id);
    query.addBindValue(name);
    query.addBindValue(uid);
    query.addBindValue(uid2);
    query.addBindValue(systemId);
    if (!query.exec()) {
        qWarning() << "Unable to insert vehicle profile test fixture:" << query.lastError().text();
        return false;
    }
    return true;
}

void VehicleProfileManagerTest::_identityMatching()
{
    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString databasePath = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    {
        VehicleProfileManager manager(databasePath);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }

    const QString uid1 = QStringLiteral("0000000000000001");
    const QString uid3 = QStringLiteral("0000000000000003");
    const QString uid2Exact = QStringLiteral("0102030405060708090A0B0C0D0E0F101112");
    const QString uid2Other = QStringLiteral("1112131415161718191A1B1C1D1E1F202122");
    QVERIFY(_insertProfile(databasePath, QStringLiteral("legacy"), QStringLiteral("Legacy"), uid1, QStringLiteral(""), 7));
    QVERIFY(_insertProfile(databasePath, QStringLiteral("exact"), QStringLiteral("Exact"), uid1, uid2Exact, 8));
    QVERIFY(_insertProfile(databasePath, QStringLiteral("conflict"), QStringLiteral("Conflict"), uid3, uid2Other, 9));

    VehicleProfileManager manager(databasePath);
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));

    const QVariantMap exactMatch = manager.findProfileForIdentity(1, QByteArray::fromHex(uid2Exact.toLatin1()));
    QCOMPARE(exactMatch.value(QStringLiteral("status")).toString(), QStringLiteral("matched"));
    QCOMPARE(exactMatch.value(QStringLiteral("profileId")).toString(), QStringLiteral("exact"));
    QCOMPARE(exactMatch.value(QStringLiteral("matchMethod")).toString(), QStringLiteral("uid2"));

    const QVariantMap legacyFallback = manager.findProfileForIdentity(1, QByteArray::fromHex(QByteArrayLiteral("FF")));
    QCOMPARE(legacyFallback.value(QStringLiteral("profileId")).toString(), QStringLiteral("legacy"));
    QCOMPARE(legacyFallback.value(QStringLiteral("matchMethod")).toString(), QStringLiteral("uid"));

    const QVariantMap conflictingUid2 = manager.findProfileForIdentity(3, QByteArray::fromHex(QStringLiteral("FFFFFFFF").toLatin1()));
    QCOMPARE(conflictingUid2.value(QStringLiteral("status")).toString(), QStringLiteral("unassigned"));

    const QVariantMap missingIdentity = manager.findProfileForIdentity(0, {});
    QCOMPARE(missingIdentity.value(QStringLiteral("status")).toString(), QStringLiteral("unavailable"));
}

void VehicleProfileManagerTest::_profilesPersist()
{
    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString databasePath = tempDir.filePath(QStringLiteral("profiles.sqlite"));

    {
        VehicleProfileManager manager(databasePath);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }

    QVERIFY(_insertProfile(databasePath, QStringLiteral("profile-id"), QStringLiteral("Test Vehicle"), QStringLiteral("0000000000000001"), QStringLiteral(""), 42));

    VehicleProfileManager manager(databasePath);
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    QCOMPARE(manager.profiles().size(), 1);
    const QVariantMap profile = manager.profiles().first().toMap();
    QCOMPARE(profile.value(QStringLiteral("id")).toString(), QStringLiteral("profile-id"));
    QCOMPARE(profile.value(QStringLiteral("name")).toString(), QStringLiteral("Test Vehicle"));
    QCOMPARE(profile.value(QStringLiteral("lastSeenSystemId")).toUInt(), 42U);
}

void VehicleProfileManagerTest::_unmatchedVehicleGetsProfile()
{
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    multiVehicleManager->init();
    Vehicle* const vehicle = multiVehicleManager->offlineEditingVehicle();
    QVERIFY(vehicle);
    QCOMPARE(vehicle->vehicleType(), MAV_TYPE_QUADROTOR);

    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString databasePath = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    {
        VehicleProfileManager manager(databasePath);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }
    // The lowest free number is used, compared without case
    QVERIFY(_insertProfile(databasePath, QStringLiteral("first"), QStringLiteral("quadrotor"), QStringLiteral("00000000000000AA"), QStringLiteral(""), 1));
    QVERIFY(_insertProfile(databasePath, QStringLiteral("third"), QStringLiteral("Quadrotor 3"), QStringLiteral("00000000000000BB"), QStringLiteral(""), 1));

    VehicleProfileManager manager(databasePath);
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    manager.trackVehicle(vehicle);
    QCOMPARE(manager.infoForVehicle(vehicle).value(QStringLiteral("status")).toString(), QStringLiteral("identifying"));
    manager.resolveVehicleWithoutHardwareIdentity(vehicle);

    QVariantMap info = manager.infoForVehicle(vehicle);
    QCOMPARE(info.value(QStringLiteral("status")).toString(), QStringLiteral("matched"));
    QCOMPARE(info.value(QStringLiteral("matchMethod")).toString(), QStringLiteral("auto"));
    QCOMPARE(info.value(QStringLiteral("profileName")).toString(), QStringLiteral("Quadrotor 2"));
    QCOMPARE(manager.profiles().size(), 3);
    const QString profileId = info.value(QStringLiteral("profileId")).toString();

    // The new profile matches the vehicle from now on instead of another being created
    manager.resolveVehicleWithoutHardwareIdentity(vehicle);
    info = manager.infoForVehicle(vehicle);
    QCOMPARE(info.value(QStringLiteral("profileId")).toString(), profileId);
    QCOMPARE(info.value(QStringLiteral("matchMethod")).toString(), QStringLiteral("systemId"));
    QCOMPARE(manager.profiles().size(), 3);
}

void VehicleProfileManagerTest::_profileCanBeRenamed()
{
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    multiVehicleManager->init();
    Vehicle* const vehicle = multiVehicleManager->offlineEditingVehicle();
    QVERIFY(vehicle);

    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString databasePath = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    {
        VehicleProfileManager manager(databasePath);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }
    QVERIFY(_insertProfile(databasePath, QStringLiteral("other"), QStringLiteral("Other"), QStringLiteral("00000000000000AA"), QStringLiteral(""), 1));

    VehicleProfileManager manager(databasePath);
    manager.trackVehicle(vehicle);
    manager.resolveVehicleWithoutHardwareIdentity(vehicle);
    const QString profileId = manager.infoForVehicle(vehicle).value(QStringLiteral("profileId")).toString();
    QVERIFY(!profileId.isEmpty());

    QVERIFY(!manager.renameProfile(profileId, QStringLiteral("   ")));
    QVERIFY(!manager.errorMessage().isEmpty());
    QVERIFY(!manager.renameProfile(profileId, QStringLiteral("other")));
    QVERIFY(!manager.errorMessage().isEmpty());
    QVERIFY(!manager.renameProfile(QStringLiteral("missing"), QStringLiteral("Missing")));

    QVERIFY2(manager.renameProfile(profileId, QStringLiteral("  Survey Quad  ")), qPrintable(manager.errorMessage()));
    QCOMPARE(manager.infoForVehicle(vehicle).value(QStringLiteral("profileName")).toString(), QStringLiteral("Survey Quad"));

    VehicleProfileManager reloaded(databasePath);
    const QVariantList profiles = reloaded.profiles();
    const auto found =
        std::find_if(profiles.cbegin(), profiles.cend(), [&profileId](const QVariant& profile) { return profile.toMap().value(QStringLiteral("id")).toString() == profileId; });
    QVERIFY(found != profiles.cend());
    QCOMPARE(found->toMap().value(QStringLiteral("name")).toString(), QStringLiteral("Survey Quad"));
}

void VehicleProfileManagerTest::_equipmentPersistsOffline()
{
    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString path = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    const QString profileId = QStringLiteral("profile-id");
    const QVariantMap equipment{
        {QStringLiteral("version"), 1},
        {QStringLiteral("cameras"),
         QVariantMap{{QStringLiteral("presence"), QStringLiteral("present")},
                     {QStringLiteral("items"), QVariantList{QVariantMap{{QStringLiteral("id"), QStringLiteral("camera1")}, {QStringLiteral("focalLengthMm"), 8.5}}}}}},
        {QStringLiteral("gimbals"), QVariantMap{{QStringLiteral("presence"), QStringLiteral("absent")}, {QStringLiteral("items"), QVariantList{}}}},
    };
    {
        VehicleProfileManager manager(path);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }
    QVERIFY(_insertProfile(path, profileId, QStringLiteral("Offline"), QStringLiteral(""), QStringLiteral(""), 0));
    {
        VehicleProfileManager manager(path);
        QVERIFY2(manager.saveEquipment(profileId, equipment), qPrintable(manager.errorMessage()));
        QVERIFY(!manager.saveEquipment(QStringLiteral("missing"), equipment));
        QVERIFY(!manager.errorMessage().isEmpty());
    }

    VehicleProfileManager reloaded(path);
    QVERIFY2(reloaded.errorMessage().isEmpty(), qPrintable(reloaded.errorMessage()));
    QCOMPARE(reloaded.profiles().size(), 1);
    const QVariantMap profile = reloaded.profiles().first().toMap();
    QCOMPARE(profile.value(QStringLiteral("id")).toString(), profileId);
    QCOMPARE(profile.value(QStringLiteral("name")).toString(), QStringLiteral("Offline"));
    QCOMPARE(profile.value(QStringLiteral("equipment")).toMap(), equipment);
}

void VehicleProfileManagerTest::_newerSchemaIsRejected()
{
    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString path = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    {
        QGCSqlHelper::ScopedConnection connection(path, false, QStringLiteral("NewerProfileTest"));
        QVERIFY(connection.isValid());
        QSqlDatabase database = connection.database();
        QVERIFY(QGCSqlHelper::setUserVersion(database, 2));
    }
    VehicleProfileManager manager(path);
    QVERIFY(!manager.errorMessage().isEmpty());
    QVERIFY(manager.profiles().isEmpty());

    QGCSqlHelper::ScopedConnection connection(path, false, QStringLiteral("NewerProfileTest"));
    QVERIFY(connection.isValid());
    QSqlDatabase database = connection.database();
    QCOMPARE(QGCSqlHelper::userVersion(database), std::optional<int>(2));
}

void VehicleProfileManagerTest::_unitTestRunUsesTemporaryDatabase()
{
    const QString appDataDatabase = QDir(QStandardPaths::writableLocation(QStandardPaths::AppDataLocation)).filePath(QStringLiteral("VehicleProfiles.sqlite"));
    (void) QFile::remove(appDataDatabase);

    VehicleProfileManager manager;
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    QVERIFY(manager.profiles().isEmpty());
    QVERIFY(!QFile::exists(appDataDatabase));
}

void VehicleProfileManagerTest::_invalidEquipmentIsRejected_data()
{
    QTest::addColumn<QVariantMap>("equipment");
    const QVariantMap absent{{QStringLiteral("presence"), QStringLiteral("absent")}, {QStringLiteral("items"), QVariantList{}}};
    QTest::newRow("version") << QVariantMap{{QStringLiteral("version"), 2}};
    QTest::newRow("missing items") << QVariantMap{
        {QStringLiteral("version"), 1}, {QStringLiteral("cameras"), QVariantMap{{QStringLiteral("presence"), QStringLiteral("present")}}}, {QStringLiteral("gimbals"), absent}};
    const QVariantMap camera{{QStringLiteral("id"), QStringLiteral("camera-1")}};
    QTest::newRow("duplicate camera id") << QVariantMap{
        {QStringLiteral("version"), 1},
        {QStringLiteral("cameras"), QVariantMap{{QStringLiteral("presence"), QStringLiteral("present")}, {QStringLiteral("items"), QVariantList{camera, camera}}}},
        {QStringLiteral("gimbals"), absent}};
    QTest::newRow("unknown camera association") << QVariantMap{
        {QStringLiteral("version"), 1},
        {QStringLiteral("cameras"), absent},
        {QStringLiteral("gimbals"),
         QVariantMap{{QStringLiteral("presence"), QStringLiteral("present")},
                     {QStringLiteral("items"),
                      QVariantList{QVariantMap{{QStringLiteral("id"), QStringLiteral("gimbal-1")}, {QStringLiteral("cameraIds"), QVariantList{QStringLiteral("missing")}}}}}}}};
}

void VehicleProfileManagerTest::_invalidEquipmentIsRejected()
{
    QFETCH(QVariantMap, equipment);
    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString path = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    {
        VehicleProfileManager manager(path);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }
    const QString id = QStringLiteral("profile-id");
    QVERIFY(_insertProfile(path, id, QStringLiteral("Vehicle"), QStringLiteral(""), QStringLiteral(""), 0));
    VehicleProfileManager manager(path);
    QVERIFY(!manager.saveEquipment(id, equipment));
    QVERIFY(!manager.errorMessage().isEmpty());
    QVERIFY(manager.profiles().first().toMap().value(QStringLiteral("equipment")).toMap().isEmpty());
}

UT_REGISTER_TEST(VehicleProfileManagerTest, TestLabel::Unit, TestLabel::Vehicle)
