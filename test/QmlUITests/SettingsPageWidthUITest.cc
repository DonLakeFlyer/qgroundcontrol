#include "SettingsPageWidthUITest.h"

#include <algorithm>

#include <QtCore/QPointer>
#include <QtCore/QRegularExpression>
#include <QtCore/QScopeGuard>
#include <QtQuick/QQuickItem>
#include <QtQuick/QQuickWindow>
#include <QtTest/QTest>

#include "MockLink.h"
#include "MultiVehicleManager.h"
#include "VehicleProfileManager.h"

UT_REGISTER_TEST(SettingsPageWidthUITest, TestLabel::Integration)

namespace {

constexpr int kHerelinkWidth = 731;
constexpr int kHerelinkHeight = 411;
constexpr qreal kWidthTolerancePx = 1;

int countItemsNamed(const QQuickItem* item, const QString& name)
{
    int count = item->objectName() == name ? 1 : 0;
    for (const QQuickItem* child : item->childItems()) {
        count += countItemsNamed(child, name);
    }
    return count;
}

}  // namespace

void SettingsPageWidthUITest::_testPageFitsHerelinkWidth_data()
{
    QTest::addColumn<QString>("pageName");

    // Pages generated from *.SettingsUI.json that are always available
    QTest::newRow("General") << QStringLiteral("General");
    QTest::newRow("Fly View") << QStringLiteral("Fly View");
    QTest::newRow("Plan View") << QStringLiteral("Plan View");
    QTest::newRow("Vehicle Profiles") << QStringLiteral("Vehicle Profiles");
    QTest::newRow("ADSB Server") << QStringLiteral("ADSB Server");
    QTest::newRow("Comm Links") << QStringLiteral("Comm Links");
    QTest::newRow("App Logging") << QStringLiteral("App Logging");
    QTest::newRow("Maps") << QStringLiteral("Maps");
    QTest::newRow("GNSS Receiver") << QStringLiteral("GNSS Receiver");
    QTest::newRow("RTK Corrections") << QStringLiteral("RTK Corrections");
    QTest::newRow("Remote ID") << QStringLiteral("Remote ID");
    QTest::newRow("Telemetry") << QStringLiteral("Telemetry");
}

void SettingsPageWidthUITest::_profileEquipmentCanBeEditedOffline()
{
    startUI();
    if (QTest::currentTestFailed()) {
        return;
    }

    const auto cleanup = qScopeGuard([this] { stopUI(); });
    VehicleProfileManager* const manager = MultiVehicleManager::instance()->vehicleProfileManager();

    // Profiles are created only by connecting a vehicle; the equipment is then edited with it disconnected
    Vehicle* vehicle = nullptr;
    QPointer<MockLink> mockLink = connectMockLinkAndWaitReady([] { return MockLink::startPX4MockLink(); }, vehicle);
    QVERIFY(mockLink);
    const QString id = manager->infoForVehicle(vehicle).value(QStringLiteral("profileId")).toString();
    QVERIFY(!id.isEmpty());
    disconnectMockLink(mockLink);

    QVERIFY(openSettingsPage(QStringLiteral("Vehicle Profiles")));
    QQuickItem* const page = findVisibleItem(_rootItem, QStringLiteral("settingsPage_VehicleProfiles"));
    QVERIFY(page);
    QQuickItem* const profileSelect = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesSelect"));
    QVERIFY(profileSelect);
    const QVariantList profileList = manager->profiles();
    const auto selected =
        std::find_if(profileList.cbegin(), profileList.cend(), [&id](const QVariant& profile) { return profile.toMap().value(QStringLiteral("id")).toString() == id; });
    QVERIFY(selected != profileList.cend());
    const int selectedIndex = static_cast<int>(std::distance(profileList.cbegin(), selected));
    QVERIFY(profileSelect->setProperty("currentIndex", selectedIndex));
    QVERIFY(QMetaObject::invokeMethod(profileSelect, "activated", Q_ARG(int, selectedIndex)));
    QCOMPARE(page->property("selectedId").toString(), id);

    QQuickItem* const name = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesNewName"));
    QVERIFY(name);
    QVERIFY(name->setProperty("text", QStringLiteral("Offline equipment")));
    QVERIFY(clickButton(QStringLiteral("vehicleProfilesRename")));

    QQuickItem* const cameraPresence = findVisibleItem(_rootItem, QStringLiteral("vehicleProfiles_camerasPresence"));
    QVERIFY(cameraPresence);
    QVERIFY(QMetaObject::invokeMethod(cameraPresence, "activated", Q_ARG(int, 1)));
    QQuickItem* const addCamera = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesAddCamera"));
    QVERIFY(addCamera);
    QVERIFY(scrollIntoView(addCamera, QStringLiteral("settingsPageFlickable")));
    QVERIFY(clickButton(QStringLiteral("vehicleProfilesAddCamera")));
    QTRY_COMPARE(countItemsNamed(page, QStringLiteral("vehicleProfilesCameraCapability_photoCapture")), 1);

    // A known camera fills the specifications
    QQuickItem* const knownCamera = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesKnownCamera"));
    QVERIFY(knownCamera);
    QVERIFY(knownCamera->setProperty("currentIndex", 0));
    QQuickItem* const applyKnownCamera = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesApplyKnownCamera"));
    QVERIFY(applyKnownCamera);
    QVERIFY(scrollIntoView(applyKnownCamera, QStringLiteral("settingsPageFlickable")));
    QVERIFY(clickButton(QStringLiteral("vehicleProfilesApplyKnownCamera")));
    QQuickItem* const sensorWidth = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesCameraField_sensorWidth"));
    QVERIFY(sensorWidth);
    QTRY_VERIFY(sensorWidth->property("text").toDouble() > 0);

    QQuickItem* const focalLength = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesCameraField_focalLength"));
    QVERIFY(focalLength);
    QVERIFY(focalLength->setProperty("text", QStringLiteral("8.5")));
    QVERIFY(QMetaObject::invokeMethod(focalLength, "editingFinished"));
    QQuickItem* const gimbalPresence = findVisibleItem(_rootItem, QStringLiteral("vehicleProfiles_gimbalsPresence"));
    QVERIFY(gimbalPresence);
    QVERIFY(QMetaObject::invokeMethod(gimbalPresence, "activated", Q_ARG(int, 2)));
    QQuickItem* const save = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesSave"));
    QVERIFY(save);
    QVERIFY(scrollIntoView(save, QStringLiteral("settingsPageFlickable")));
    QVERIFY(clickButton(QStringLiteral("vehicleProfilesSave")));
    QCOMPARE(page->property("dirty").toBool(), false);
    const QVariantList profiles = manager->profiles();
    const auto found = std::find_if(profiles.cbegin(), profiles.cend(), [&id](const QVariant& profile) { return profile.toMap().value(QStringLiteral("id")).toString() == id; });
    QVERIFY(found != profiles.cend());
    QCOMPARE(found->toMap().value(QStringLiteral("name")).toString(), QStringLiteral("Offline equipment"));
    const QVariantMap equipment = found->toMap().value(QStringLiteral("equipment")).toMap();
    QCOMPARE(equipment.value(QStringLiteral("gimbals")).toMap().value(QStringLiteral("presence")).toString(), QStringLiteral("absent"));
    const QVariantList cameras = equipment.value(QStringLiteral("cameras")).toMap().value(QStringLiteral("items")).toList();
    QCOMPARE(cameras.size(), 1);
    const QVariantMap camera = cameras.first().toMap();
    QCOMPARE(camera.value(QStringLiteral("focalLengthMm")).toDouble(), 8.5);
    QVERIFY(camera.value(QStringLiteral("sensorWidthMm")).toDouble() > 0);
    QVERIFY(!camera.value(QStringLiteral("catalogName")).toString().isEmpty());

    // Typed text counts as a change before it is committed, so Save is available
    QQuickItem* const label = findVisibleItem(_rootItem, QStringLiteral("vehicleProfilesCameraField_label"));
    QVERIFY(label);
    QVERIFY(label->setProperty("text", QStringLiteral("Mapping")));
    QVERIFY(QMetaObject::invokeMethod(label, "textEdited"));
    QCOMPARE(page->property("dirty").toBool(), true);
    QVERIFY(QMetaObject::invokeMethod(label, "editingFinished"));
    QTRY_COMPARE(page->property("editPending").toBool(), false);
    QCOMPARE(page->property("dirty").toBool(), true);
}

void SettingsPageWidthUITest::_testPageFitsHerelinkWidth()
{
    QFETCH(QString, pageName);

    startUI();
    if (QTest::currentTestFailed()) {
        return;
    }

    // MainWindowSavedState sets a minimum size that onscreen platforms enforce
    _window->setMinimumWidth(0);
    _window->setMinimumHeight(0);
    _window->resize(kHerelinkWidth, kHerelinkHeight);
    QTRY_COMPARE_WITH_TIMEOUT(_rootItem->width(), qreal(kHerelinkWidth), TestTimeout::shortMs());

    QVERIFY(openSettingsPage(pageName));

    QQuickItem* const flickable = findVisibleItem(_rootItem, QStringLiteral("settingsPageFlickable"));
    QVERIFY2(flickable, "settingsPageFlickable not found");

    QTRY_VERIFY2_WITH_TIMEOUT(
        flickable->property("contentWidth").toReal() <= flickable->width() + kWidthTolerancePx,
        qPrintable(QStringLiteral("contentWidth %1 exceeds flickable width %2").arg(flickable->property("contentWidth").toReal()).arg(flickable->width())), TestTimeout::shortMs());

    // contentWidth is capped by construction, so also check no child is wider than the layout
    QQuickItem* const layout = findItem(_rootItem, QStringLiteral("settingsPageLayout"));
    QVERIFY2(layout, "settingsPageLayout not found");
    const qreal rightEdge = flickable->mapToScene(QPointF(flickable->width(), 0)).x();
    for (const QQuickItem* child : layout->childItems()) {
        if (!child->isVisible()) {
            continue;
        }
        const qreal childRight = child->mapToScene(QPointF(child->width(), 0)).x();
        QVERIFY2(childRight <= rightEdge + kWidthTolerancePx,
                 qPrintable(QStringLiteral("%1 extends %2 px past the page")
                                .arg(child->objectName().isEmpty() ? QStringLiteral("<unnamed child>") : child->objectName())
                                .arg(childRight - rightEdge)));
    }

    stopUI();
}
