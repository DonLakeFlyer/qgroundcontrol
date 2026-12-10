#include "VehicleProfileManagerTest.h"

#include <QtCore/QTemporaryDir>
#include <QtSql/QSqlError>
#include <QtSql/QSqlQuery>

#include "MultiVehicleManager.h"
#include "QGCSqlHelper.h"
#include "UnitTestList.h"
#include "Vehicle.h"
#include "VehicleProfileManager.h"

bool VehicleProfileManagerTest::_insertProfile(const QString& databasePath, const QString& id, const QString& name,
                                               const QString& uid, const QString& uid2, quint32 systemId)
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
    const QString uid4 = QStringLiteral("0000000000000004");
    const QString uid2Exact = QStringLiteral("0102030405060708090A0B0C0D0E0F101112");
    const QString uid2Other = QStringLiteral("1112131415161718191A1B1C1D1E1F202122");
    QVERIFY(
        _insertProfile(databasePath, QStringLiteral("legacy"), QStringLiteral("Legacy"), uid1, QStringLiteral(""), 7));
    QVERIFY(_insertProfile(databasePath, QStringLiteral("exact"), QStringLiteral("Exact"), uid1, uid2Exact, 8));
    QVERIFY(_insertProfile(databasePath, QStringLiteral("conflict"), QStringLiteral("Conflict"), uid3, uid2Other, 9));
    QVERIFY(_insertProfile(databasePath, QStringLiteral("duplicate-a"), QStringLiteral("Duplicate A"), uid4,
                           QStringLiteral(""), 10));
    QVERIFY(_insertProfile(databasePath, QStringLiteral("duplicate-b"), QStringLiteral("Duplicate B"), uid4,
                           QStringLiteral(""), 11));

    VehicleProfileManager manager(databasePath);
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));

    const QVariantMap exactMatch = manager.findProfileForIdentity(1, QByteArray::fromHex(uid2Exact.toLatin1()));
    QCOMPARE(exactMatch.value(QStringLiteral("status")).toString(), QStringLiteral("matched"));
    QCOMPARE(exactMatch.value(QStringLiteral("profileId")).toString(), QStringLiteral("exact"));
    QCOMPARE(exactMatch.value(QStringLiteral("matchMethod")).toString(), QStringLiteral("uid2"));

    const QVariantMap legacyFallback = manager.findProfileForIdentity(1, QByteArray::fromHex(QByteArrayLiteral("FF")));
    QCOMPARE(legacyFallback.value(QStringLiteral("profileId")).toString(), QStringLiteral("legacy"));
    QCOMPARE(legacyFallback.value(QStringLiteral("matchMethod")).toString(), QStringLiteral("uid"));

    const QVariantMap conflictingUid2 =
        manager.findProfileForIdentity(3, QByteArray::fromHex(QStringLiteral("FFFFFFFF").toLatin1()));
    QCOMPARE(conflictingUid2.value(QStringLiteral("status")).toString(), QStringLiteral("unassigned"));

    const QVariantMap ambiguousUid = manager.findProfileForIdentity(4, {});
    QCOMPARE(ambiguousUid.value(QStringLiteral("status")).toString(), QStringLiteral("ambiguous"));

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

    QVERIFY(_insertProfile(databasePath, QStringLiteral("profile-id"), QStringLiteral("Test Vehicle"),
                           QStringLiteral("0000000000000001"), QStringLiteral(""), 42));

    VehicleProfileManager manager(databasePath);
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    QCOMPARE(manager.profiles().size(), 1);
    const QVariantMap profile = manager.profiles().first().toMap();
    QCOMPARE(profile.value(QStringLiteral("id")).toString(), QStringLiteral("profile-id"));
    QCOMPARE(profile.value(QStringLiteral("name")).toString(), QStringLiteral("Test Vehicle"));
    QCOMPARE(profile.value(QStringLiteral("lastSeenSystemId")).toUInt(), 42U);
}

void VehicleProfileManagerTest::_createdProfileCanBeAssigned()
{
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    multiVehicleManager->init();
    Vehicle* const vehicle = multiVehicleManager->offlineEditingVehicle();
    QVERIFY(vehicle);

    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    VehicleProfileManager manager(tempDir.filePath(QStringLiteral("profiles.sqlite")));
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));

    manager.trackVehicle(vehicle);
    QVERIFY(!manager.createProfileForVehicle(vehicle, QStringLiteral("Too Soon")));
    QCOMPARE(manager.infoForVehicle(vehicle).value(QStringLiteral("status")).toString(), QStringLiteral("identifying"));
    manager.vehicleIdentityUnavailable(vehicle);
    QVERIFY(manager.createProfileForVehicle(vehicle, QStringLiteral("  Test Vehicle  ")));
    QCOMPARE(manager.profiles().size(), 1);
    const QVariantMap createdProfile = manager.profiles().first().toMap();
    QCOMPARE(createdProfile.value(QStringLiteral("name")).toString(), QStringLiteral("Test Vehicle"));
    QVERIFY(createdProfile.value(QStringLiteral("uid")).toString().isEmpty());
    QVERIFY(createdProfile.value(QStringLiteral("uid2")).toString().isEmpty());

    const QString profileId = createdProfile.value(QStringLiteral("id")).toString();
    QVERIFY(manager.assignVehicleToProfile(vehicle, profileId));
    const QVariantMap vehicleInfo = manager.infoForVehicle(vehicle);
    QCOMPARE(vehicleInfo.value(QStringLiteral("status")).toString(), QStringLiteral("matched"));
    QCOMPARE(vehicleInfo.value(QStringLiteral("profileName")).toString(), QStringLiteral("Test Vehicle"));
    QCOMPARE(vehicleInfo.value(QStringLiteral("matchMethod")).toString(), QStringLiteral("manual"));
}

UT_REGISTER_TEST(VehicleProfileManagerTest, TestLabel::Unit, TestLabel::Vehicle)
