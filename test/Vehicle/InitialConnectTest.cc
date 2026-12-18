#include "InitialConnectTest.h"

#include <memory>
#include <optional>

#include <QtCore/QRegularExpression>
#include <QtCore/QSet>
#include <QtCore/QTemporaryDir>
#include <QtCore/QtEndian>
#include <QtCore/qscopeguard.h>
#include <QtSql/QSqlQuery>
#include <QtTest/QSignalSpy>
#include <QtTest/QTest>

#include "ComponentInformationManager.h"
#include "Fixtures/RAIIFixtures.h"
#include "GeoFenceManager.h"
#include "LinkManager.h"
#include "LogReplayLink.h"
#include "MAVLinkProtocol.h"
#include "MavlinkSettings.h"
#include "MissionManager.h"
#include "MockConfiguration.h"
#include "MockLink.h"
#include "MockLinkFTP.h"
#include "MockLinkMissionItemHandler.h"
#include "MultiVehicleManager.h"
#include "ParameterManager.h"
#include "QGCSqlHelper.h"
#include "QmlObjectListModel.h"
#include "RallyPointManager.h"
#include "SettingsManager.h"
#include "StandardModes.h"
#include "UnitTest.h"
#include "Vehicle.h"
#include "VehicleProfileManager.h"

namespace {

/// A PX4 quadrotor profile with no hardware ID, as if it had been created for another vehicle
bool insertProfile(const QString& databasePath, const QString& id, const QString& name)
{
    QGCSqlHelper::ScopedConnection connection(databasePath, false, QStringLiteral("InitialConnectProfileTest"));
    if (!connection.isValid()) {
        return false;
    }
    QSqlQuery query(connection.database());
    query.prepare(QStringLiteral("INSERT INTO VehicleProfiles (id, name, firmware_type, vehicle_type) VALUES (?, ?, ?, ?)"));
    query.addBindValue(id);
    query.addBindValue(name);
    query.addBindValue(static_cast<int>(MAV_AUTOPILOT_PX4));
    query.addBindValue(static_cast<int>(MAV_TYPE_QUADROTOR));
    return query.exec();
}

/// Waits for the vehicles to go, so that a late activeVehicleChanged can't reach the next test
void disconnectAllAndWait()
{
    LinkManager::instance()->disconnectAll();
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    (void) QTest::qWaitFor([multiVehicleManager]() { return multiVehicleManager->vehicles()->count() == 0 && !multiVehicleManager->activeVehicle(); }, TestTimeout::mediumMs());
}

}  // namespace

void InitialConnectTest::_performTestCases_data()
{
    QTest::addColumn<int>("failureMode");
    QTest::addColumn<QString>("failureModeStr");

    static const struct TestCase_s
    {
        MockConfiguration::FailureMode_t failureMode;
        const char* failureModeStr;
    } rgTestCases[] = {
        {MockConfiguration::FailNone, "No failures"},
        {MockConfiguration::FailInitialConnectRequestMessageAutopilotVersionFailure, "REQUEST_MESSAGE:AUTOPILOT_VERSION returns failure"},
        {MockConfiguration::FailInitialConnectRequestMessageAutopilotVersionLost, "REQUEST_MESSAGE:AUTOPILOT_VERSION success, AUTOPILOT_VERSION never sent"},
    };

    int i = 0;
    for (const auto& testCase : rgTestCases) {
        QTest::addRow("case_%d", i) << static_cast<int>(testCase.failureMode) << QString::fromLatin1(testCase.failureModeStr);
        ++i;
    }
}

void InitialConnectTest::_performTestCases()
{
    QFETCH(int, failureMode);
    QFETCH(QString, failureModeStr);
    TEST_DEBUG(QStringLiteral("Testing case failure mode: %1").arg(failureModeStr));
    if (failureMode != static_cast<int>(MockConfiguration::FailNone)) {
        // AUTOPILOT_VERSION failure rows exhaust request-message retries.
        ignoreLogMessage("Utilities.StateMachine.RetryableRequestMessageState", QtWarningMsg, QRegularExpression("Max retries exhausted"));
    }
    _connectMockLink(MAV_AUTOPILOT_PX4, static_cast<MockConfiguration::FailureMode_t>(failureMode));
    _disconnectMockLink();
}

void InitialConnectTest::_boardVendorProductId()
{
    LinkManager::instance()->setConnectionsAllowed();

    auto* mvm = MultiVehicleManager::instance();
    QSignalSpy activeVehicleSpy{mvm, &MultiVehicleManager::activeVehicleChanged};
    auto mockConfig = std::make_shared<MockConfiguration>(QString{"MockLink"});
    const uint16_t mockVendor = 1234;
    const uint16_t mockProduct = 5678;
    mockConfig->setBoardVendorProduct(mockVendor, mockProduct);
    SharedLinkConfigurationPtr linkConfig = mockConfig;
    LinkManager::instance()->createConnectedLink(linkConfig);
    QTRY_VERIFY_WITH_TIMEOUT(!activeVehicleSpy.isEmpty(), TestTimeout::mediumMs());
    auto* vehicle = mvm->activeVehicle();
    QVERIFY(vehicle);
    QSignalSpy initialConnectCompleteSpy{vehicle, &Vehicle::initialConnectComplete};
    // Both ends of mocklink (and the initial connect state machine?) operate on
    // a different thread. The initial connection may already be complete.
    QVERIFY_TRUE_WAIT(initialConnectCompleteSpy.count() > 0 || vehicle->isInitialConnectComplete(), TestTimeout::mediumMs());
    QCOMPARE(vehicle->firmwareBoardVendorId(), mockVendor);
    QCOMPARE(vehicle->firmwareBoardProductId(), mockProduct);
    QSignalSpy vehicleRemovedSpy{mvm, &MultiVehicleManager::activeVehicleChanged};
    LinkManager::instance()->disconnectAll();
    QTRY_VERIFY_WITH_TIMEOUT(!vehicleRemovedSpy.isEmpty(), TestTimeout::mediumMs());
}

void InitialConnectTest::_mockLinkIdentityFollowsVehicleKind()
{
    LinkManager::instance()->setConnectionsAllowed();
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    const auto disconnectLinks = qScopeGuard([]() { LinkManager::instance()->disconnectAll(); });

    const auto startMockLink = [](const QString& name, MAV_TYPE vehicleType) {
        auto* const mockConfig = new MockConfiguration(name);
        mockConfig->setFirmwareType(MAV_AUTOPILOT_PX4);
        mockConfig->setVehicleType(vehicleType);
        return MockLink::startMockLink(mockConfig) != nullptr;
    };
    const auto connectedUIDs = [multiVehicleManager]() {
        QSet<quint64> uids;
        for (int i = 0; i < multiVehicleManager->vehicles()->count(); ++i) {
            uids.insert(multiVehicleManager->vehicles()->value<Vehicle*>(i)->vehicleUID());
        }
        return uids;
    };
    const auto allConnectComplete = [multiVehicleManager](int count) {
        if (multiVehicleManager->vehicles()->count() != count) {
            return false;
        }
        for (int i = 0; i < count; ++i) {
            if (!multiVehicleManager->vehicles()->value<Vehicle*>(i)->isInitialConnectComplete()) {
                return false;
            }
        }
        return true;
    };
    // The active vehicle is cleared after the vehicle list empties; wait for both so no late signal reaches the next test
    const auto disconnectAll = [multiVehicleManager]() {
        LinkManager::instance()->disconnectAll();
        QTRY_VERIFY_WITH_TIMEOUT(multiVehicleManager->vehicles()->count() == 0 && !multiVehicleManager->activeVehicle(), TestTimeout::mediumMs());
    };

    // The configuration name doesn't matter: the same firmware and vehicle type report the same identity
    QVERIFY(startMockLink(QStringLiteral("Identity A"), MAV_TYPE_QUADROTOR));
    QTRY_VERIFY_WITH_TIMEOUT(allConnectComplete(1), TestTimeout::mediumMs());
    const quint64 firstUID = multiVehicleManager->activeVehicle()->vehicleUID();
    QVERIFY(firstUID != 0);
    disconnectAll();
    QVERIFY(startMockLink(QStringLiteral("Identity B"), MAV_TYPE_QUADROTOR));
    QTRY_VERIFY_WITH_TIMEOUT(allConnectComplete(1), TestTimeout::mediumMs());
    QCOMPARE(multiVehicleManager->activeVehicle()->vehicleUID(), firstUID);

    // A second simultaneous link of the same kind gets its own identity
    expectAppMessage(QRegularExpression(QStringLiteral("Connected to Vehicle [0-9]+")));
    QVERIFY(startMockLink(QStringLiteral("Identity C"), MAV_TYPE_QUADROTOR));
    QTRY_VERIFY_WITH_TIMEOUT(allConnectComplete(2), TestTimeout::longMs());
    verifyExpectedLogMessage();
    const QSet<quint64> simultaneousUIDs = connectedUIDs();
    QCOMPARE(simultaneousUIDs.size(), 2);
    QVERIFY(simultaneousUIDs.contains(firstUID));
    disconnectAll();

    // ...and that second identity is just as stable
    QVERIFY(startMockLink(QStringLiteral("Identity D"), MAV_TYPE_QUADROTOR));
    QTRY_VERIFY_WITH_TIMEOUT(allConnectComplete(1), TestTimeout::mediumMs());
    expectAppMessage(QRegularExpression(QStringLiteral("Connected to Vehicle [0-9]+")));
    QVERIFY(startMockLink(QStringLiteral("Identity E"), MAV_TYPE_QUADROTOR));
    QTRY_VERIFY_WITH_TIMEOUT(allConnectComplete(2), TestTimeout::longMs());
    verifyExpectedLogMessage();
    QCOMPARE(connectedUIDs(), simultaneousUIDs);
    disconnectAll();

    // A different vehicle type is a different vehicle
    QVERIFY(startMockLink(QStringLiteral("Identity F"), MAV_TYPE_FIXED_WING));
    QTRY_VERIFY_WITH_TIMEOUT(allConnectComplete(1), TestTimeout::mediumMs());
    QVERIFY(!simultaneousUIDs.contains(multiVehicleManager->activeVehicle()->vehicleUID()));
    disconnectAll();
}

void InitialConnectTest::_reassignedProfileUsesNewIdentity_data()
{
    QTest::addColumn<QString>("oldUid");
    QTest::addColumn<QString>("oldUid2");
    const QString uid = QStringLiteral("0000000000000001");
    const QString uid2 = QStringLiteral("0102030405060708090A0B0C0D0E0F101112");
    QTest::addRow("both") << uid << uid2;
    QTest::addRow("uid-only") << uid << QStringLiteral("");
    QTest::addRow("uid2-only") << QStringLiteral("") << uid2;
}

void InitialConnectTest::_reassignedProfileUsesNewIdentity()
{
    QFETCH(QString, oldUid);
    QFETCH(QString, oldUid2);
    LinkManager::instance()->setConnectionsAllowed();
    const auto disconnectLink = qScopeGuard([]() { disconnectAllAndWait(); });
    QVERIFY(MockLink::startPX4MockLink());
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    QTRY_VERIFY_WITH_TIMEOUT(multiVehicleManager->activeVehicle() && multiVehicleManager->activeVehicle()->isInitialConnectComplete(), TestTimeout::mediumMs());
    Vehicle* const vehicle = multiVehicleManager->activeVehicle();
    QVERIFY(vehicle->vehicleUID() != 0);

    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString databasePath = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    {
        VehicleProfileManager manager(databasePath);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }
    const quint64 oldUidValue = oldUid.isEmpty() ? 0 : 1;
    {
        QGCSqlHelper::ScopedConnection connection(databasePath, false, QStringLiteral("ProfileReassignmentTest"));
        QVERIFY(connection.isValid());
        QSqlQuery query(connection.database());
        query.prepare(QStringLiteral(
            "INSERT INTO VehicleProfiles (id, name, firmware_type, vehicle_type, uid, uid2) VALUES (?, "
            "?, 3, 2, ?, ?)"));
        query.addBindValue(QStringLiteral("profile"));
        query.addBindValue(QStringLiteral("Copter"));
        query.addBindValue(oldUid);
        query.addBindValue(oldUid2);
        QVERIFY(query.exec());
    }

    VehicleProfileManager manager(databasePath);
    manager.trackVehicle(vehicle);
    manager.resolveVehicleIdentity(vehicle, vehicle->vehicleUID(), vehicle->vehicleUID2());
    QVERIFY(!manager.assignVehicleToProfile(vehicle, QStringLiteral("profile")));
    QCOMPARE(manager.findProfileForIdentity(oldUidValue, QByteArray::fromHex(oldUid2.toLatin1())).value(QStringLiteral("status")).toString(), QStringLiteral("matched"));

    QVERIFY(manager.assignmentRequiresConfirmation(vehicle, QStringLiteral("profile")));
    QVERIFY(manager.assignVehicleToProfile(vehicle, QStringLiteral("profile"), true));
    VehicleProfileManager reloaded(databasePath);
    QCOMPARE(reloaded.findProfileForIdentity(vehicle->vehicleUID(), vehicle->vehicleUID2()).value(QStringLiteral("profileId")).toString(), QStringLiteral("profile"));
    QCOMPARE(reloaded.findProfileForIdentity(oldUidValue, QByteArray::fromHex(oldUid2.toLatin1())).value(QStringLiteral("status")).toString(), QStringLiteral("unassigned"));
}

void InitialConnectTest::_assignmentMovesIdentityBetweenProfiles()
{
    LinkManager::instance()->setConnectionsAllowed();
    const auto disconnectLink = qScopeGuard([]() { disconnectAllAndWait(); });
    QVERIFY(MockLink::startPX4MockLink());
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    QTRY_VERIFY_WITH_TIMEOUT(multiVehicleManager->activeVehicle() && multiVehicleManager->activeVehicle()->isInitialConnectComplete(), TestTimeout::mediumMs());
    Vehicle* const vehicle = multiVehicleManager->activeVehicle();
    QVERIFY(vehicle->vehicleUID() != 0);

    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString databasePath = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    {
        VehicleProfileManager manager(databasePath);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }
    const QString secondId = QStringLiteral("second");
    QVERIFY(insertProfile(databasePath, secondId, QStringLiteral("Second")));

    VehicleProfileManager manager(databasePath);
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    manager.trackVehicle(vehicle);
    manager.resolveVehicleIdentity(vehicle, vehicle->vehicleUID(), vehicle->vehicleUID2());
    QCOMPARE(manager.infoForVehicle(vehicle).value(QStringLiteral("matchMethod")).toString(), QStringLiteral("auto"));
    const QString firstId = manager.infoForVehicle(vehicle).value(QStringLiteral("profileId")).toString();
    QVERIFY(!firstId.isEmpty() && firstId != secondId);

    QVERIFY(!manager.assignmentRequiresConfirmation(vehicle, secondId));
    QVERIFY2(manager.assignVehicleToProfile(vehicle, secondId), qPrintable(manager.errorMessage()));

    VehicleProfileManager reloaded(databasePath);
    const QVariantMap match = reloaded.findProfileForIdentity(vehicle->vehicleUID(), vehicle->vehicleUID2());
    QCOMPARE(match.value(QStringLiteral("status")).toString(), QStringLiteral("matched"));
    QCOMPARE(match.value(QStringLiteral("profileId")).toString(), secondId);
    for (const QVariant& profileValue : reloaded.profiles()) {
        const QVariantMap profile = profileValue.toMap();
        if (profile.value(QStringLiteral("id")).toString() == firstId) {
            QVERIFY(profile.value(QStringLiteral("uid")).toString().isEmpty());
            QVERIFY(profile.value(QStringLiteral("uid2")).toString().isEmpty());
        }
    }
}

void InitialConnectTest::_profileEditingLockedWhileSyncing()
{
    QTemporaryDir tempDir;
    QVERIFY(tempDir.isValid());
    const QString databasePath = tempDir.filePath(QStringLiteral("profiles.sqlite"));
    {
        VehicleProfileManager manager(databasePath);
        QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    }
    const QString profileId = QStringLiteral("existing");
    QVERIFY(insertProfile(databasePath, profileId, QStringLiteral("Existing")));
    VehicleProfileManager manager(databasePath);
    QVERIFY2(manager.errorMessage().isEmpty(), qPrintable(manager.errorMessage()));
    QSignalSpy lockedSpy(&manager, &VehicleProfileManager::editingLockedChanged);

    std::optional<bool> lockedWhenAdded;
    std::optional<bool> renamedWhileSyncing;
    const QMetaObject::Connection addedConnection = connect(
        MultiVehicleManager::instance(), &MultiVehicleManager::vehicleAdded, this,
        [&](Vehicle* vehicle) {
            manager.trackVehicle(vehicle);
            lockedWhenAdded = manager.editingLocked();
            renamedWhileSyncing = manager.renameProfile(profileId, QStringLiteral("While Syncing"));
        },
        Qt::DirectConnection);
    const auto disconnectAdded = qScopeGuard([addedConnection]() { disconnect(addedConnection); });

    _connectMockLink(MAV_AUTOPILOT_PX4);
    if (QTest::currentTestFailed()) {
        return;
    }

    QVERIFY(lockedWhenAdded.has_value());
    QVERIFY(lockedWhenAdded.value());
    QVERIFY(renamedWhileSyncing.has_value());
    QVERIFY(!renamedWhileSyncing.value());
    QCOMPARE(manager.profiles().first().toMap().value(QStringLiteral("name")).toString(), QStringLiteral("Existing"));

    QTRY_VERIFY_WITH_TIMEOUT(!manager.editingLocked(), TestTimeout::mediumMs());
    QCOMPARE(lockedSpy.count(), 2);
    QVERIFY2(manager.renameProfile(profileId, QStringLiteral("After Sync")), qPrintable(manager.errorMessage()));

    _disconnectMockLink();
}

void InitialConnectTest::_systemIdFallbackMatchesProfilesWithoutHardwareId()
{
    // AUTOPILOT_VERSION fails, so the vehicle reports no hardware ID
    ignoreLogMessage("Utilities.StateMachine.RetryableRequestMessageState", QtWarningMsg, QRegularExpression("Max retries exhausted"));
    constexpr auto noHardwareId = MockConfiguration::FailInitialConnectRequestMessageAutopilotVersionFailure;

    LinkManager::instance()->setConnectionsAllowed();
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    VehicleProfileManager* const manager = multiVehicleManager->vehicleProfileManager();
    const auto disconnectLinks = qScopeGuard([]() { LinkManager::instance()->disconnectAll(); });

    const auto connectVehicle = [multiVehicleManager](MAV_TYPE vehicleType, MockConfiguration::FailureMode_t failureMode) -> Vehicle* {
        auto* const mockConfig = new MockConfiguration(QStringLiteral("System ID fallback"));
        mockConfig->setFirmwareType(MAV_AUTOPILOT_PX4);
        mockConfig->setVehicleType(vehicleType);
        mockConfig->setSystemId(42);
        mockConfig->setFailureMode(failureMode);
        if (!MockLink::startMockLink(mockConfig)) {
            return nullptr;
        }
        const bool connected = QTest::qWaitFor(
            [multiVehicleManager]() { return multiVehicleManager->activeVehicle() && multiVehicleManager->activeVehicle()->isInitialConnectComplete(); }, TestTimeout::mediumMs());
        return connected ? multiVehicleManager->activeVehicle() : nullptr;
    };
    const auto disconnectVehicle = [multiVehicleManager]() {
        LinkManager::instance()->disconnectAll();
        QTRY_VERIFY_WITH_TIMEOUT(multiVehicleManager->vehicles()->count() == 0 && !multiVehicleManager->activeVehicle(), TestTimeout::mediumMs());
    };
    const auto info = [manager](Vehicle* vehicle, const char* key) { return manager->infoForVehicle(vehicle).value(QString::fromLatin1(key)).toString(); };

    // An unmatched vehicle gets a new profile
    Vehicle* vehicle = connectVehicle(MAV_TYPE_QUADROTOR, noHardwareId);
    QVERIFY(vehicle);
    QCOMPARE(vehicle->vehicleUID(), 0ULL);
    QCOMPARE(info(vehicle, "status"), QStringLiteral("matched"));
    QCOMPARE(info(vehicle, "matchMethod"), QStringLiteral("auto"));
    QVERIFY(info(vehicle, "profileName").startsWith(QStringLiteral("Mock: Quadrotor")));
    const QString profileId = info(vehicle, "profileId");
    disconnectVehicle();

    // Same system ID, firmware and vehicle type
    vehicle = connectVehicle(MAV_TYPE_QUADROTOR, noHardwareId);
    QVERIFY(vehicle);
    QCOMPARE(info(vehicle, "status"), QStringLiteral("matched"));
    QCOMPARE(info(vehicle, "profileId"), profileId);
    QCOMPARE(info(vehicle, "matchMethod"), QStringLiteral("systemId"));
    disconnectVehicle();

    // The same system ID on a different vehicle type is a different vehicle
    vehicle = connectVehicle(MAV_TYPE_FIXED_WING, noHardwareId);
    QVERIFY(vehicle);
    QCOMPARE(info(vehicle, "matchMethod"), QStringLiteral("auto"));
    const QString otherId = info(vehicle, "profileId");
    QVERIFY(otherId != profileId);
    disconnectVehicle();

    // A vehicle with a hardware ID never matches by system ID
    vehicle = connectVehicle(MAV_TYPE_QUADROTOR, MockConfiguration::FailNone);
    QVERIFY(vehicle);
    QVERIFY(vehicle->vehicleUID() != 0);
    QVERIFY(info(vehicle, "profileId") != profileId);
    QVERIFY(info(vehicle, "matchMethod") != QStringLiteral("systemId"));
    disconnectVehicle();

    // Moving the vehicle to another profile takes the system ID away from the first one
    vehicle = connectVehicle(MAV_TYPE_QUADROTOR, noHardwareId);
    QVERIFY(vehicle);
    QCOMPARE(info(vehicle, "profileId"), profileId);
    QVERIFY2(manager->assignVehicleToProfile(vehicle, otherId), qPrintable(manager->errorMessage()));
    disconnectVehicle();
    vehicle = connectVehicle(MAV_TYPE_QUADROTOR, noHardwareId);
    QVERIFY(vehicle);
    QCOMPARE(info(vehicle, "profileId"), otherId);
    disconnectVehicle();
}

void InitialConnectTest::_logReplayDoesNotUseProfiles()
{
    QByteArray tlog;
    for (int index = 0; index < 5; ++index) {
        const quint64 timestamp = qToBigEndian<quint64>(1700000000000000ULL + index * 1000000ULL);
        tlog.append(reinterpret_cast<const char*>(&timestamp), sizeof(timestamp));
        mavlink_message_t heartbeat{};
        // Not MAV_TYPE_GENERIC, which skips the connect sequence in unit tests
        mavlink_msg_heartbeat_pack(43, MAV_COMP_ID_AUTOPILOT1, &heartbeat, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_PX4, 0, 0, MAV_STATE_ACTIVE);
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN]{};
        const int size = mavlink_msg_to_send_buffer(buffer, &heartbeat);
        tlog.append(reinterpret_cast<const char*>(buffer), size);
    }
    TestFixtures::TempFileFixture logFile(QStringLiteral("profile-replay_XXXXXX.tlog"));
    QVERIFY(logFile.isValid());
    QVERIFY(logFile.write(tlog));
    logFile.file()->close();

    LinkManager::instance()->setConnectionsAllowed();
    MultiVehicleManager* const multiVehicleManager = MultiVehicleManager::instance();
    VehicleProfileManager* const manager = multiVehicleManager->vehicleProfileManager();
    const auto cleanup = qScopeGuard([multiVehicleManager]() {
        LinkManager::instance()->disconnectAll();
        (void) QTest::qWaitFor([multiVehicleManager]() { return multiVehicleManager->vehicles()->count() == 0 && !multiVehicleManager->activeVehicle(); }, TestTimeout::mediumMs());
        MAVLinkProtocol::instance()->suspendLogForReplay(false);
    });
    const int profileCount = manager->profiles().size();

    auto replayConfig = std::make_shared<LogReplayConfiguration>(QStringLiteral("Profile replay"));
    replayConfig->setDynamic(true);
    replayConfig->setLogFilename(logFile.path());
    SharedLinkConfigurationPtr sharedConfig = replayConfig;
    QVERIFY(LinkManager::instance()->createConnectedLink(sharedConfig));
    QTRY_VERIFY_WITH_TIMEOUT(multiVehicleManager->activeVehicle(), TestTimeout::mediumMs());
    Vehicle* const vehicle = multiVehicleManager->activeVehicle();

    QTRY_COMPARE_WITH_TIMEOUT(manager->infoForVehicle(vehicle).value(QStringLiteral("status")).toString(), QStringLiteral("unavailable"), TestTimeout::mediumMs());
    QCOMPARE(manager->profiles().size(), profileCount);
}

void InitialConnectTest::_notCompleteUntilSequenceFinishes()
{
    // vehicleAdded is emitted from the Vehicle creation call stack, before the queued state machine start runs.
    std::optional<bool> completeWhenAdded;
    const QMetaObject::Connection addedConnection = connect(
        MultiVehicleManager::instance(), &MultiVehicleManager::vehicleAdded, this,
        [&completeWhenAdded](Vehicle* vehicle) { completeWhenAdded = vehicle->isInitialConnectComplete(); }, Qt::DirectConnection);
    const auto disconnectAdded = qScopeGuard([addedConnection]() { disconnect(addedConnection); });

    _connectMockLink(MAV_AUTOPILOT_PX4);
    if (QTest::currentTestFailed()) {
        return;
    }

    QVERIFY(completeWhenAdded.has_value());
    QVERIFY(!completeWhenAdded.value());
    QVERIFY(_vehicle->capabilitiesKnown());
    QVERIFY(_vehicle->isInitialConnectComplete());

    _disconnectMockLink();
}

void InitialConnectTest::_progressTracking()
{
    QList<float> progressValues;

    QMetaObject::Connection progressConnection = connect(MultiVehicleManager::instance(), &MultiVehicleManager::activeVehicleChanged, this, [&progressValues](Vehicle* vehicle) {
        if (!vehicle) {
            return;
        }
        connect(vehicle, &Vehicle::loadProgressChanged, vehicle, [&progressValues](float progress) { progressValues.append(progress); });
    });

    _connectMockLink(MAV_AUTOPILOT_PX4);

    disconnect(progressConnection);

    QVERIFY(_vehicle);
    QVERIFY(_vehicle->isInitialConnectComplete());
    QVERIFY2(!progressValues.isEmpty(), "No progress updates were emitted");

    bool foundIntermediate = false;
    float maxProgress = 0.0f;

    for (const float progress : progressValues) {
        QVERIFY2(progress >= 0.0f && progress <= 1.0f, qPrintable(QStringLiteral("Progress out of bounds: %1").arg(progress)));
        if (progress > 0.0f && progress < 1.0f) {
            foundIntermediate = true;
        }
        maxProgress = qMax(maxProgress, progress);
    }

    QVERIFY2(foundIntermediate, "No intermediate progress values were seen");
    QVERIFY2(maxProgress >= 0.8f, qPrintable(QStringLiteral("Peak progress too low: %1").arg(maxProgress)));

    _disconnectMockLink();
}

void InitialConnectTest::_highLatencySkipsPlanRequests()
{
    // High-latency links cannot fetch component metadata.
    ignoreLogMessage("ComponentInformation.RequestMetaDataTypeStateMachine", QtWarningMsg, QRegularExpression("failed to load metadata"));
    LinkManager::instance()->setConnectionsAllowed();

    auto* mvm = MultiVehicleManager::instance();
    QVERIFY(!mvm->activeVehicle());

    QSignalSpy activeVehicleSpy{mvm, &MultiVehicleManager::activeVehicleChanged};

    auto* mockConfig = new MockConfiguration(QStringLiteral("HighLatencyMock"));
    mockConfig->setFirmwareType(MAV_AUTOPILOT_PX4);
    mockConfig->setVehicleType(MAV_TYPE_QUADROTOR);
    mockConfig->setHighLatency(true);
    mockConfig->setDynamic(true);

    SharedLinkConfigurationPtr linkConfig = LinkManager::instance()->addConfiguration(mockConfig);
    QVERIFY(LinkManager::instance()->createConnectedLink(linkConfig));

    _mockLink = qobject_cast<MockLink*>(linkConfig->link());
    QVERIFY(_mockLink);
    _mockLink->clearReceivedMavlinkMessageCounts();

    QTRY_VERIFY_WITH_TIMEOUT(!activeVehicleSpy.isEmpty(), TestTimeout::longMs());
    _vehicle = mvm->activeVehicle();
    QVERIFY(_vehicle);

    QVERIFY(waitForInitialConnect());
    QVERIFY(_vehicle->initialPlanRequestComplete());
    QCOMPARE(_mockLink->receivedMavlinkMessageCount(MAVLINK_MSG_ID_MISSION_REQUEST_LIST), 0);

    _disconnectMockLink();
}

void InitialConnectTest::_genericAutopilotVersionFailureSkipsUnsupportedPlanTypes()
{
    // AUTOPILOT_VERSION failure exhausts request-message retries; generic firmware has no metadata source.
    ignoreLogMessage("Utilities.StateMachine.RetryableRequestMessageState", QtWarningMsg, QRegularExpression("Max retries exhausted"));
    ignoreLogMessage("ComponentInformation.RequestMetaDataTypeStateMachine", QtWarningMsg, QRegularExpression("failed to load metadata"));
    _connectMockLink(MAV_AUTOPILOT_GENERIC, MockConfiguration::FailInitialConnectRequestMessageAutopilotVersionFailure);

    QVERIFY(_vehicle);
    QVERIFY(_vehicle->isInitialConnectComplete());
    QVERIFY(_vehicle->capabilitiesKnown());

    const uint64_t capabilityBits = _vehicle->capabilityBits();
    QVERIFY((capabilityBits & MAV_PROTOCOL_CAPABILITY_MISSION_FENCE) == 0);
    QVERIFY((capabilityBits & MAV_PROTOCOL_CAPABILITY_MISSION_RALLY) == 0);

    auto* geoFenceManager = _vehicle->findChild<GeoFenceManager*>();
    auto* rallyPointManager = _vehicle->findChild<RallyPointManager*>();
    QVERIFY(geoFenceManager);
    QVERIFY(rallyPointManager);
    QVERIFY(!geoFenceManager->supported());
    QVERIFY(!rallyPointManager->supported());
    QVERIFY(_vehicle->initialPlanRequestComplete());

    _disconnectMockLink();
}

void InitialConnectTest::_multipleReconnects()
{
    for (int i = 0; i < 3; ++i) {
        const MAV_AUTOPILOT autopilot = (i % 2 == 0) ? MAV_AUTOPILOT_PX4 : MAV_AUTOPILOT_ARDUPILOTMEGA;
        _connectMockLink(autopilot);
        QVERIFY(_vehicle);
        QVERIFY(_vehicle->isInitialConnectComplete());
        _disconnectMockLink();
        QVERIFY(!MultiVehicleManager::instance()->activeVehicle());
    }
}

void InitialConnectTest::_rallyFailurePathDoesNotLeakCompletionHandler()
{
    // Injected rally read failure pops a transfer-failed app message.
    ignoreLogMessage("API.QGCApplication.AppMessage", QtDebugMsg, QRegularExpression("Rally Point transfer failed"));
    ignoreLogMessage("Vehicle.Vehicle", QtWarningMsg, QRegularExpression("Rally Point transfer failed"));
    LinkManager::instance()->setConnectionsAllowed();

    auto* mvm = MultiVehicleManager::instance();
    QSignalSpy activeVehicleSpy{mvm, &MultiVehicleManager::activeVehicleChanged};
    auto* mockConfig = new MockConfiguration(QStringLiteral("RallyTimeoutMock"));
    mockConfig->setFirmwareType(MAV_AUTOPILOT_PX4);
    mockConfig->setVehicleType(MAV_TYPE_QUADROTOR);
    mockConfig->setDynamic(true);

    SharedLinkConfigurationPtr linkConfig = LinkManager::instance()->addConfiguration(mockConfig);
    QVERIFY(LinkManager::instance()->createConnectedLink(linkConfig));

    _mockLink = qobject_cast<MockLink*>(linkConfig->link());
    QVERIFY(_mockLink);

    QTRY_VERIFY_WITH_TIMEOUT(!activeVehicleSpy.isEmpty(), TestTimeout::longMs());
    _vehicle = mvm->activeVehicle();
    QVERIFY(_vehicle);

    auto* geoFenceManager = _vehicle->findChild<GeoFenceManager*>();
    auto* rallyPointManager = _vehicle->findChild<RallyPointManager*>();
    QVERIFY(geoFenceManager);
    QVERIFY(rallyPointManager);

    connect(geoFenceManager, &GeoFenceManager::loadComplete, this,
            [this]() { _mockLink->setMissionItemFailureMode(MockLinkMissionItemHandler::FailReadRequestListNoResponse, MAV_MISSION_ACCEPTED); });

    // Rally read fails internally (PlanManager exhausts retries) but still signals
    // loadComplete, so initial connect completes with the plan request marked complete.
    QVERIFY(waitForInitialConnect());
    QVERIFY(_vehicle->initialPlanRequestComplete());

    _mockLink->setMissionItemFailureMode(MockLinkMissionItemHandler::FailNone, MAV_MISSION_ACCEPTED);

    // A leaked initial-connect completion handler would re-fire on this manual reload.
    QSignalSpy planCompleteSpy{_vehicle, &Vehicle::initialPlanRequestCompleteChanged};
    QSignalSpy rallyLoadCompleteSpy{rallyPointManager, &RallyPointManager::loadComplete};

    rallyPointManager->loadFromVehicle();
    QTRY_VERIFY_WITH_TIMEOUT(!rallyLoadCompleteSpy.isEmpty(), TestTimeout::longMs());
    QCOMPARE(planCompleteSpy.count(), 0);

    _disconnectMockLink();
}

void InitialConnectTest::_subsystemFailureFallsThrough_data()
{
    QTest::addColumn<QList<uint32_t>>("blockedMessageIds");
    QTest::addColumn<int>("configFailureMode");
    QTest::addColumn<bool>("blockMissionProtocolImmediately");
    QTest::addColumn<bool>("blockMissionProtocolAfterMissionLoad");
    QTest::addColumn<bool>("expectParametersReady");

    // Each state's underlying subsystem must handle its own timeouts/retries and
    // always signal completion, so initial connect finishes without outer timeouts.
    // +----------------+-------------------+---------+
    // | State          | Failure Injection | Params? |
    // +----------------+-------------------+---------+
    // | StandardModes  | Block AVAIL_MODES | Yes     |
    // | CompInfo       | Block COMP_META   | Yes     |
    // | Parameters     | No param response | No      |
    // | Mission        | Block mission req | Yes     |
    // | GeoFence       | Block after msn   | Yes     |
    // +----------------+-------------------+---------+

    QTest::addRow("StandardModes") << QList<uint32_t>{MAVLINK_MSG_ID_AVAILABLE_MODES} << static_cast<int>(MockConfiguration::FailNone) << false << false << true;

    QTest::addRow("CompInfo") << QList<uint32_t>{MAVLINK_MSG_ID_COMPONENT_METADATA} << static_cast<int>(MockConfiguration::FailNone) << false << false << true;

    QTest::addRow("Parameters") << QList<uint32_t>{} << static_cast<int>(MockConfiguration::FailParamNoResponseToRequestList) << false << false << false;

    QTest::addRow("Mission") << QList<uint32_t>{} << static_cast<int>(MockConfiguration::FailNone) << true << false << true;

    QTest::addRow("GeoFence") << QList<uint32_t>{} << static_cast<int>(MockConfiguration::FailNone) << false << true << true;
}

void InitialConnectTest::_subsystemFailureFallsThrough()
{
    QFETCH(QList<uint32_t>, blockedMessageIds);
    QFETCH(int, configFailureMode);
    QFETCH(bool, blockMissionProtocolImmediately);
    QFETCH(bool, blockMissionProtocolAfterMissionLoad);
    QFETCH(bool, expectParametersReady);

    // Blocked REQUEST_MESSAGE ids are never acked; don't wait the production timeout for them.
    std::optional<TestFixtures::MavCommandAckTimeoutFixture> shortAckTimeout;
    if (!blockedMessageIds.isEmpty()) {
        shortAckTimeout.emplace();
    }

    // Per-row expected noise from the injected subsystem failure.
    if (blockedMessageIds.contains(MAVLINK_MSG_ID_AVAILABLE_MODES) || blockedMessageIds.contains(MAVLINK_MSG_ID_COMPONENT_METADATA)) {
        ignoreLogMessage("Vehicle.MavCommandQueue", QtWarningMsg, QRegularExpression("Giving up sending command after max retries:"));
    }
    if (blockedMessageIds.contains(MAVLINK_MSG_ID_AVAILABLE_MODES)) {
        ignoreLogMessage("Vehicle.StandardModes", QtWarningMsg, QRegularExpression("Failed to retrieve available modes"));
    }
    if (blockedMessageIds.contains(MAVLINK_MSG_ID_COMPONENT_METADATA)) {
        ignoreLogMessage("ComponentInformation.RequestMetaDataTypeStateMachine", QtWarningMsg, QRegularExpression("failed to load metadata"));
    }
    if (configFailureMode == static_cast<int>(MockConfiguration::FailParamNoResponseToRequestList)) {
        ignoreLogMessage("API.QGCApplication.AppMessage", QtDebugMsg, QRegularExpression("did not respond to request for parameters"));
        ignoreLogMessage("FactSystem.ParameterManager", QtWarningMsg, QRegularExpression("did not respond to request for parameters"));
    }
    if (blockMissionProtocolImmediately || blockMissionProtocolAfterMissionLoad) {
        ignoreLogMessage("API.QGCApplication.AppMessage", QtDebugMsg, QRegularExpression("transfer failed"));
        ignoreLogMessage("Vehicle.Vehicle", QtWarningMsg, QRegularExpression("transfer failed"));
    }

    LinkManager::instance()->setConnectionsAllowed();

    auto* mvm = MultiVehicleManager::instance();
    QSignalSpy activeVehicleSpy{mvm, &MultiVehicleManager::activeVehicleChanged};
    auto* mockConfig = new MockConfiguration(QStringLiteral("TimeoutFallthroughMock"));
    mockConfig->setFirmwareType(MAV_AUTOPILOT_PX4);
    mockConfig->setVehicleType(MAV_TYPE_QUADROTOR);
    if (configFailureMode != static_cast<int>(MockConfiguration::FailNone)) {
        mockConfig->setFailureMode(static_cast<MockConfiguration::FailureMode_t>(configFailureMode));
    }
    mockConfig->setDynamic(true);

    SharedLinkConfigurationPtr linkConfig = LinkManager::instance()->addConfiguration(mockConfig);
    QVERIFY(LinkManager::instance()->createConnectedLink(linkConfig));

    _mockLink = qobject_cast<MockLink*>(linkConfig->link());
    QVERIFY(_mockLink);

    for (const uint32_t messageId : blockedMessageIds) {
        _mockLink->setRequestMessageNoResponse(messageId);
    }

    if (configFailureMode == static_cast<int>(MockConfiguration::FailParamNoResponseToRequestList)) {
        _mockLink->mockLinkFTP()->setParamPckEnabled(false);
    }

    if (blockMissionProtocolImmediately) {
        _mockLink->setMissionItemFailureMode(MockLinkMissionItemHandler::FailReadRequestListNoResponse, MAV_MISSION_ACCEPTED);
    }

    QTRY_VERIFY_WITH_TIMEOUT(!activeVehicleSpy.isEmpty(), TestTimeout::longMs());
    _vehicle = mvm->activeVehicle();
    QVERIFY(_vehicle);

    if (blockMissionProtocolAfterMissionLoad) {
        auto* missionManager = _vehicle->findChild<MissionManager*>();
        QVERIFY(missionManager);
        connect(missionManager, &MissionManager::newMissionItemsAvailable, this,
                [this]() { _mockLink->setMissionItemFailureMode(MockLinkMissionItemHandler::FailReadRequestListNoResponse, MAV_MISSION_ACCEPTED); });
    }

    QVERIFY(waitForInitialConnect());
    QCOMPARE(_vehicle->parameterManager()->parametersReady(), expectParametersReady);
    QVERIFY(_vehicle->initialPlanRequestComplete());

    _disconnectMockLink();
}

void InitialConnectTest::_stateRunMatrix_data()
{
    QTest::addColumn<bool>("highLatency");
    QTest::addColumn<bool>("logReplay");
    QTest::addColumn<bool>("armed");
    QTest::addColumn<bool>("expectAutopilotVersionRequest");
    QTest::addColumn<bool>("expectAvailableModesRequest");
    QTest::addColumn<bool>("expectParamRequest");
    QTest::addColumn<bool>("expectHashCheckOnly");
    QTest::addColumn<bool>("expectPlanRequestListTraffic");
    QTest::addColumn<bool>("expectParameterDownloadSkipped");

    // Matrix reference for generated rows and expected request behavior.
    //
    // Armed (PX4): tries cache-only hash check; cache miss advances without params.
    // Armed rows enable noInitialDownloadWhenArmed + startArmed.

    for (int bits = 0; bits < 4; ++bits) {
        const bool highLatency = bits & 0x1;
        const bool logReplay = false;
        const bool armed = bits & 0x2;
        const bool skipForLinkType = highLatency || logReplay;

        const bool expectAutopilotVersionRequest = !skipForLinkType;
        const bool expectAvailableModesRequest = true;
        const bool expectParamRequest = !skipForLinkType && !armed;
        const bool expectHashCheckOnly = !skipForLinkType && armed;
        const bool expectPlanRequestListTraffic = !skipForLinkType && !armed;
        const bool expectParameterDownloadSkipped = armed;

        QTest::addRow("HL_%d_LR_%d_Armed_%d", highLatency ? 1 : 0, logReplay ? 1 : 0, armed ? 1 : 0)
            << highLatency << logReplay << armed << expectAutopilotVersionRequest << expectAvailableModesRequest << expectParamRequest << expectHashCheckOnly
            << expectPlanRequestListTraffic << expectParameterDownloadSkipped;
    }
}

void InitialConnectTest::_stateRunMatrix()
{
    QFETCH(bool, highLatency);
    QFETCH(bool, logReplay);
    QFETCH(bool, armed);
    QFETCH(bool, expectAutopilotVersionRequest);
    QFETCH(bool, expectAvailableModesRequest);
    QFETCH(bool, expectParamRequest);
    QFETCH(bool, expectHashCheckOnly);
    QFETCH(bool, expectPlanRequestListTraffic);
    QFETCH(bool, expectParameterDownloadSkipped);

    // Effective skip path in InitialConnectStateMachine is (isHighLatency || isLogReplay)
    const bool skipForLinkType = highLatency || logReplay;

    if (skipForLinkType) {
        // High-latency/log-replay links cannot fetch component metadata.
        ignoreLogMessage("ComponentInformation.RequestMetaDataTypeStateMachine", QtWarningMsg, QRegularExpression("failed to load metadata"));
    }

    // Enable noInitialDownloadWhenArmed setting for armed rows
    auto* noInitialDownloadWhenArmed = SettingsManager::instance()->mavlinkSettings()->noInitialDownloadWhenArmed();
    const QVariant previousNoInitialDownloadWhenArmed = noInitialDownloadWhenArmed->rawValue();
    const auto restoreNoInitialDownloadWhenArmed =
        qScopeGuard([noInitialDownloadWhenArmed, previousNoInitialDownloadWhenArmed]() { noInitialDownloadWhenArmed->setRawValue(previousNoInitialDownloadWhenArmed); });
    noInitialDownloadWhenArmed->setRawValue(armed);

    LinkManager::instance()->setConnectionsAllowed();

    auto* mvm = MultiVehicleManager::instance();
    QVERIFY(!mvm->activeVehicle());

    QSignalSpy activeVehicleSpy{mvm, &MultiVehicleManager::activeVehicleChanged};

    auto* mockConfig = new MockConfiguration(QStringLiteral("StateRunMatrixMock"));
    mockConfig->setFirmwareType(MAV_AUTOPILOT_PX4);
    mockConfig->setVehicleType(MAV_TYPE_QUADROTOR);
    mockConfig->setHighLatency(skipForLinkType);
    mockConfig->setStartArmed(armed);
    mockConfig->setDynamic(true);

    SharedLinkConfigurationPtr linkConfig = LinkManager::instance()->addConfiguration(mockConfig);
    QVERIFY(LinkManager::instance()->createConnectedLink(linkConfig));

    _mockLink = qobject_cast<MockLink*>(linkConfig->link());
    QVERIFY(_mockLink);

    QTRY_VERIFY_WITH_TIMEOUT(!activeVehicleSpy.isEmpty(), TestTimeout::longMs());
    _vehicle = mvm->activeVehicle();
    QVERIFY(_vehicle);

    QVERIFY(waitForInitialConnect());

    const int autopilotVersionReqCount = _mockLink->receivedRequestMessageCount(MAV_COMP_ID_AUTOPILOT1, MAVLINK_MSG_ID_AUTOPILOT_VERSION);
    const int availableModesReqCount = _mockLink->receivedRequestMessageCount(MAV_COMP_ID_AUTOPILOT1, MAVLINK_MSG_ID_AVAILABLE_MODES);

    // AutopilotVersion expectation is matrix-driven.
    QCOMPARE(autopilotVersionReqCount > 0, expectAutopilotVersionRequest);

    // StandardModes expectation is matrix-driven.
    QCOMPARE(availableModesReqCount > 0, expectAvailableModesRequest);

    // parameterDownloadSkipped flag: true when params were intentionally not downloaded
    QCOMPARE(_vehicle->parameterManager()->parameterDownloadSkipped(), expectParameterDownloadSkipped);

    // Parameters: skipped when armed (with setting enabled) or on HL/LR links.
    // PX4 starts every download with _HASH_CHECK; armed only tries the cache.
    if (expectParamRequest) {
        QVERIFY2(_mockLink->hashCheckRequestCount() > 0, "Expected _HASH_CHECK request");
    } else if (expectHashCheckOnly) {
        QVERIFY2(_mockLink->hashCheckRequestCount() > 0, "Expected _HASH_CHECK request in cache-only mode");
        // No cache file in test env → cache miss → params not ready
        QVERIFY(!_vehicle->parameterManager()->parametersReady());
    }
    if (!armed) {
        // When not armed, params are either loaded normally or via HL/LR internal path
        QVERIFY(_vehicle->parameterManager()->parametersReady());
    }

    // Mission/GeoFence/Rally are skipped for high-latency/log-replay or when armed.
    // Check each plan type individually via per-mission-type request list counts.
    const int missionReqCount = _mockLink->receivedMissionRequestListCount(MAV_MISSION_TYPE_MISSION);
    const int fenceReqCount = _mockLink->receivedMissionRequestListCount(MAV_MISSION_TYPE_FENCE);
    const int rallyReqCount = _mockLink->receivedMissionRequestListCount(MAV_MISSION_TYPE_RALLY);
    if (!expectPlanRequestListTraffic) {
        QCOMPARE(missionReqCount, 0);
        QCOMPARE(fenceReqCount, 0);
        QCOMPARE(rallyReqCount, 0);
    } else {
        QVERIFY2(missionReqCount > 0, "Expected MISSION_REQUEST_LIST for missions");
        QVERIFY2(fenceReqCount > 0, "Expected MISSION_REQUEST_LIST for geofence");
        QVERIFY2(rallyReqCount > 0, "Expected MISSION_REQUEST_LIST for rally points");
    }

    _disconnectMockLink();
}

UT_REGISTER_TEST(InitialConnectTest, TestLabel::Integration, TestLabel::Vehicle)
