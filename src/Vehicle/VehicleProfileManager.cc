#include "VehicleProfileManager.h"

#include <algorithm>

#include <QtCore/QDir>
#include <QtCore/QFileInfo>
#include <QtCore/QJsonArray>
#include <QtCore/QJsonDocument>
#include <QtCore/QJsonObject>
#include <QtCore/QJsonParseError>
#include <QtCore/QSet>
#include <QtCore/QStandardPaths>
#include <QtCore/QUuid>
#include <QtSql/QSqlError>
#include <QtSql/QSqlQuery>

#include "AppMessages.h"
#include "Gimbal.h"
#include "GimbalController.h"
#include "LinkConfiguration.h"
#include "LinkInterface.h"
#include "MavlinkCameraControlInterface.h"
#include "QGCCameraManager.h"
#include "QGCLoggingCategory.h"
#include "QGCMAVLink.h"
#include "QGCSqlHelper.h"
#include "QmlObjectListModel.h"
#include "SimulatedCameraControl.h"
#include "Vehicle.h"
#include "VehicleLinkManager.h"

QGC_LOGGING_CATEGORY(VehicleProfileManagerLog, "Vehicle.VehicleProfileManager")

namespace {

bool validEquipmentDocument(const QJsonObject& equipment)
{
    if (equipment.value(QStringLiteral("version")).toInt() != 1) {
        return false;
    }

    QSet<QString> cameraIds;
    QSet<QString> assignedCameraIds;
    for (const QString& key : {QStringLiteral("cameras"), QStringLiteral("gimbals")}) {
        const QJsonValue value = equipment.value(key);
        const QJsonObject group = value.toObject();
        const QString presence = group.value(QStringLiteral("presence")).toString();
        if (!value.isObject() || (presence != QLatin1String("unknown") && presence != QLatin1String("present") && presence != QLatin1String("absent")) ||
            !group.value(QStringLiteral("items")).isArray()) {
            return false;
        }
        QSet<QString> ids;
        for (const QJsonValue& itemValue : group.value(QStringLiteral("items")).toArray()) {
            const QJsonObject item = itemValue.toObject();
            const QString id = item.value(QStringLiteral("id")).toString();
            if (!itemValue.isObject() || id.isEmpty() || ids.contains(id)) {
                return false;
            }
            ids.insert(id);
            if (key == QLatin1String("cameras")) {
                cameraIds.insert(id);
            } else if (item.contains(QStringLiteral("cameraIds"))) {
                const QJsonValue associations = item.value(QStringLiteral("cameraIds"));
                if (!associations.isArray()) {
                    return false;
                }
                for (const QJsonValue& cameraIdValue : associations.toArray()) {
                    const QString cameraId = cameraIdValue.toString();
                    if (!cameraIdValue.isString() || !cameraIds.contains(cameraId) || assignedCameraIds.contains(cameraId)) {
                        return false;
                    }
                    assignedCameraIds.insert(cameraId);
                }
            }
        }
    }
    return true;
}

bool isLogReplay(Vehicle* vehicle)
{
    const SharedLinkInterfacePtr link = vehicle->vehicleLinkManager()->primaryLink().lock();
    return link && link->isLogReplay();
}

bool isMockLink(Vehicle* vehicle)
{
    const SharedLinkInterfacePtr link = vehicle->vehicleLinkManager()->primaryLink().lock();
    return link && link->linkConfiguration() && (link->linkConfiguration()->type() == LinkConfiguration::TypeMock);
}

QString shortVehicleTypeName(MAV_TYPE vehicleType)
{
    switch (vehicleType) {
    case MAV_TYPE_FIXED_WING:
        return VehicleProfileManager::tr("Fixed Wing");
    case MAV_TYPE_QUADROTOR:
        return VehicleProfileManager::tr("Quadrotor");
    case MAV_TYPE_COAXIAL:
        return VehicleProfileManager::tr("Coaxial Helicopter");
    case MAV_TYPE_HELICOPTER:
        return VehicleProfileManager::tr("Helicopter");
    case MAV_TYPE_AIRSHIP:
        return VehicleProfileManager::tr("Airship");
    case MAV_TYPE_FREE_BALLOON:
        return VehicleProfileManager::tr("Balloon");
    case MAV_TYPE_ROCKET:
        return VehicleProfileManager::tr("Rocket");
    case MAV_TYPE_GROUND_ROVER:
        return VehicleProfileManager::tr("Rover");
    case MAV_TYPE_SURFACE_BOAT:
        return VehicleProfileManager::tr("Boat");
    case MAV_TYPE_SUBMARINE:
        return VehicleProfileManager::tr("Submarine");
    case MAV_TYPE_HEXAROTOR:
        return VehicleProfileManager::tr("Hexarotor");
    case MAV_TYPE_OCTOROTOR:
        return VehicleProfileManager::tr("Octorotor");
    case MAV_TYPE_TRICOPTER:
        return VehicleProfileManager::tr("Tricopter");
    case MAV_TYPE_FLAPPING_WING:
        return VehicleProfileManager::tr("Flapping Wing");
    case MAV_TYPE_KITE:
        return VehicleProfileManager::tr("Kite");
    case MAV_TYPE_VTOL_TAILSITTER_DUOROTOR:
    case MAV_TYPE_VTOL_TAILSITTER_QUADROTOR:
    case MAV_TYPE_VTOL_TAILSITTER:
        return VehicleProfileManager::tr("Tailsitter VTOL");
    case MAV_TYPE_VTOL_TILTROTOR:
        return VehicleProfileManager::tr("Tiltrotor VTOL");
    case MAV_TYPE_VTOL_FIXEDROTOR:
        return VehicleProfileManager::tr("VTOL");
    case MAV_TYPE_VTOL_TILTWING:
        return VehicleProfileManager::tr("Tiltwing VTOL");
    case MAV_TYPE_VTOL_GYRODYNE:
        return VehicleProfileManager::tr("Gyrodyne VTOL");
    case MAV_TYPE_PARAFOIL:
        return VehicleProfileManager::tr("Parafoil");
    case MAV_TYPE_DODECAROTOR:
        return VehicleProfileManager::tr("Dodecarotor");
    case MAV_TYPE_DECAROTOR:
        return VehicleProfileManager::tr("Decarotor");
    case MAV_TYPE_GENERIC_MULTIROTOR:
        return VehicleProfileManager::tr("Multirotor");
    case MAV_TYPE_GROUND_QUADRUPED:
        return VehicleProfileManager::tr("Quadruped");
    default:
        return QGCMAVLink::vehicleClassToUserVisibleString(QGCMAVLink::vehicleClass(vehicleType));
    }
}

QJsonObject defaultEquipment()
{
    const QJsonObject unknown{{QStringLiteral("presence"), QStringLiteral("unknown")}, {QStringLiteral("items"), QJsonArray()}};
    return {{QStringLiteral("version"), 1}, {QStringLiteral("cameras"), unknown}, {QStringLiteral("gimbals"), unknown}};
}

QString yesNo(bool value)
{
    return value ? QStringLiteral("yes") : QStringLiteral("no");
}

struct DetectedDevice
{
    QObject* device = nullptr;
    QString group;           ///< "cameras" or "gimbals"
    QJsonObject item;        ///< What was detected, as a profile item without an id
    int gimbalDeviceId = 0;  ///< Camera: the gimbal it is mounted on. Gimbal: its own device ID.
};

/// The cameras and gimbals the vehicle reports now. QGroundControl's built-in simulated camera is not one.
QList<DetectedDevice> detectedDevices(Vehicle* vehicle)
{
    QList<DetectedDevice> devices;
    if (QGCCameraManager* const cameraManager = vehicle->cameraManager()) {
        QmlObjectListModel* const cameras = cameraManager->cameras();
        for (int index = 0; index < cameras->count(); index++) {
            auto* const camera = qobject_cast<MavlinkCameraControlInterface*>(cameras->get(index));
            if (!camera || qobject_cast<SimulatedCameraControl*>(camera)) {
                continue;
            }
            QJsonObject item{
                {QStringLiteral("detectedKey"), QStringLiteral("camera:%1|%2").arg(camera->vendor(), camera->modelName())},
                {QStringLiteral("make"), camera->vendor()},
                {QStringLiteral("model"), camera->modelName()},
                {QStringLiteral("variableZoom"), yesNo(camera->hasZoom())},
            };
            // Unknown values arrive as NaN or 0 and are left out
            if (camera->sensorSize().width() > 0 && camera->sensorSize().height() > 0) {
                item.insert(QStringLiteral("sensorWidthMm"), camera->sensorSize().width());
                item.insert(QStringLiteral("sensorHeightMm"), camera->sensorSize().height());
            }
            if (camera->resolution().width() > 0 && camera->resolution().height() > 0) {
                item.insert(QStringLiteral("imageWidthPx"), camera->resolution().width());
                item.insert(QStringLiteral("imageHeightPx"), camera->resolution().height());
            }
            if (camera->focalLength() > 0) {
                item.insert(QStringLiteral("focalLengthMm"), camera->focalLength());
            }
            devices.append({camera, QStringLiteral("cameras"), item, camera->gimbalDeviceId()});
        }
    }
    if (GimbalController* const gimbalController = vehicle->gimbalController()) {
        QmlObjectListModel* const gimbals = gimbalController->gimbals();
        for (int index = 0; index < gimbals->count(); index++) {
            auto* const gimbal = qobject_cast<Gimbal*>(gimbals->get(index));
            if (!gimbal) {
                continue;
            }
            // A gimbal is known by its address; its name may arrive later, or never
            const int managerCompid = gimbal->managerCompid()->rawValue().toInt();
            const int deviceId = gimbal->deviceId()->rawValue().toInt();
            QJsonObject item{
                {QStringLiteral("detectedKey"), QStringLiteral("gimbal:%1:%2").arg(managerCompid).arg(deviceId)},
                {QStringLiteral("supportsRetract"), yesNo(gimbal->supportsRetract())},
                {QStringLiteral("supportsYawLock"), yesNo(gimbal->supportsYawLock())},
            };
            if (!gimbal->deviceName().isEmpty()) {
                item.insert(QStringLiteral("model"), gimbal->deviceName());
            }
            devices.append({gimbal, QStringLiteral("gimbals"), item, deviceId});
        }
    }
    return devices;
}

qsizetype itemIndex(const QJsonArray& items, const QString& id)
{
    for (qsizetype index = 0; index < items.size(); index++) {
        if (items.at(index).toObject().value(QStringLiteral("id")).toString() == id) {
            return index;
        }
    }
    return -1;
}

/// Adds the detected values the item has no entry for; an entry the user changed or cleared is kept
bool fillMissingValues(QJsonObject& item, const QJsonObject& detected)
{
    bool filled = false;
    for (auto it = detected.constBegin(); it != detected.constEnd(); ++it) {
        if (!item.contains(it.key())) {
            item.insert(it.key(), it.value());
            filled = true;
        }
    }
    return filled;
}

QString newItemId(const QJsonArray& items, const QString& prefix)
{
    QString id;
    do {
        id = prefix + QUuid::createUuid().toString(QUuid::Id128).left(8);
    } while (itemIndex(items, id) >= 0);
    return id;
}

QString declinedDescription(const QJsonObject& declined)
{
    const QJsonObject item = declined.value(QStringLiteral("item")).toObject();
    const QString description = QStringLiteral("%1 %2").arg(item.value(QStringLiteral("make")).toString(), item.value(QStringLiteral("model")).toString()).trimmed();
    if (!description.isEmpty()) {
        return description;
    }
    return (declined.value(QStringLiteral("group")).toString() == QLatin1String("cameras"))
        ? VehicleProfileManager::tr("Unnamed camera")
        : VehicleProfileManager::tr("Unnamed gimbal");
}

QVariantMap noProfileInfo(const QString& status)
{
    return {
        {QStringLiteral("status"), status},
        {QStringLiteral("profileId"), QString()},
        {QStringLiteral("profileName"), QString()},
        {QStringLiteral("matchMethod"), QString()},
    };
}

}  // namespace

VehicleProfileManager::VehicleProfileManager(const QString& databasePath, QObject* parent)
    : QObject(parent)
{
    if (databasePath.isEmpty() && QGC::runningUnitTests()) {
        // Each test process starts with no profiles and leaves none behind for the next run
        _unitTestDatabaseDir = std::make_unique<QTemporaryDir>();
        if (!_unitTestDatabaseDir->isValid()) {
            _setErrorMessage(tr("Unable to create the vehicle profile storage directory."));
            return;
        }
        _databasePath = _unitTestDatabaseDir->filePath(QStringLiteral("VehicleProfiles.sqlite"));
    } else if (databasePath.isEmpty()) {
        const QString appDataPath = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
        if (appDataPath.isEmpty() || !QDir().mkpath(appDataPath)) {
            _setErrorMessage(tr("Unable to create the vehicle profile storage directory."));
            return;
        }
        _databasePath = QDir(appDataPath).filePath(QStringLiteral("VehicleProfiles.sqlite"));
    } else {
        _databasePath = databasePath;
        if (!QDir().mkpath(QFileInfo(_databasePath).absolutePath())) {
            _setErrorMessage(tr("Unable to create the vehicle profile storage directory."));
            return;
        }
    }

    if (_initializeDatabase()) {
        (void) _reloadProfiles();
    }
}

void VehicleProfileManager::trackVehicle(Vehicle* vehicle)
{
    if (!vehicle) {
        return;
    }

    _setVehicleInfo(
        vehicle,
        {
            {QStringLiteral("status"), QStringLiteral("identifying")},
            {QStringLiteral("profileId"), QString()},
            {QStringLiteral("profileName"), QString()},
            {QStringLiteral("matchMethod"), QString()},
        });
    (void) connect(vehicle, &Vehicle::initialConnectComplete, this, &VehicleProfileManager::_updateEditingLocked, Qt::UniqueConnection);
    (void) connect(vehicle, &QObject::destroyed, this, [this, vehicle]() {
        _vehicleInfo.remove(vehicle);
        _equipmentDetection.remove(vehicle);
        _updateEditingLocked();
    });
    (void) connect(vehicle, &Vehicle::cameraManagerChanged, this, [this, vehicle]() { _detectEquipment(vehicle); });
    _updateEditingLocked();
}

void VehicleProfileManager::resolveVehicleIdentity(Vehicle* vehicle, quint64 uid, const QByteArray& uid2)
{
    if (!vehicle) {
        return;
    }
    if (isLogReplay(vehicle) || (_uidString(uid).isEmpty() && _uid2String(uid2).isEmpty())) {
        resolveVehicleWithoutHardwareIdentity(vehicle);
        return;
    }

    QVariantMap match = findProfileForIdentity(uid, uid2);
    if (match.value(QStringLiteral("status")).toString() == QLatin1String("matched")) {
        const QString profileId = match.value(QStringLiteral("profileId")).toString();
        if (!_writeVehicleObservation(profileId, vehicle)) {
            qCWarning(VehicleProfileManagerLog) << "Unable to update matched vehicle profile" << profileId;
        }
        const QVariantMap profile = _profileForId(profileId);
        match.insert(QStringLiteral("profileName"), profile.value(QStringLiteral("name")));
    } else {
        match = _createProfileForVehicle(vehicle);
    }

    qCDebug(VehicleProfileManagerLog) << "Vehicle profile identity resolved:"
                                      << "system ID" << vehicle->id() << "UID" << _uidString(uid) << "UID2" << _uid2String(uid2) << "status"
                                      << match.value(QStringLiteral("status")) << "profile" << match.value(QStringLiteral("profileName")) << "match method"
                                      << match.value(QStringLiteral("matchMethod"));
    _setVehicleInfo(vehicle, match);
}

void VehicleProfileManager::resolveVehicleWithoutHardwareIdentity(Vehicle* vehicle)
{
    if (!vehicle) {
        return;
    }
    if (isLogReplay(vehicle)) {
        _setVehicleInfo(vehicle, noProfileInfo(QStringLiteral("unavailable")));
        return;
    }

    QVariantMap match = _findProfileForSystemId(vehicle->id(), vehicle->firmwareType(), vehicle->vehicleType());
    if (match.value(QStringLiteral("status")).toString() == QLatin1String("matched")) {
        const QString profileId = match.value(QStringLiteral("profileId")).toString();
        if (!_writeVehicleObservation(profileId, vehicle)) {
            qCWarning(VehicleProfileManagerLog) << "Unable to update matched vehicle profile" << profileId;
        }
    } else {
        match = _createProfileForVehicle(vehicle);
    }

    qCDebug(VehicleProfileManagerLog) << "Vehicle profile resolved by system ID:"
                                      << "system ID" << vehicle->id() << "status" << match.value(QStringLiteral("status")) << "profile"
                                      << match.value(QStringLiteral("profileName"));
    _setVehicleInfo(vehicle, match);
}

QVariantMap VehicleProfileManager::infoForVehicle(Vehicle* vehicle) const
{
    QVariantMap info = _vehicleInfo.value(vehicle, noProfileInfo(QStringLiteral("unavailable")));
    QStringList declined;
    for (const QJsonObject& entry : _equipmentDetection.value(vehicle).declinedItems) {
        declined.append(declinedDescription(entry));
    }
    declined.sort();
    info.insert(QStringLiteral("declinedEquipment"), declined);
    return info;
}

bool VehicleProfileManager::assignmentRequiresConfirmation(Vehicle* vehicle, const QString& profileId) const
{
    if (!vehicle) {
        return false;
    }

    const QVariantMap profile = _profileForId(profileId);
    const QString storedUid = profile.value(QStringLiteral("uid")).toString();
    const QString storedUid2 = profile.value(QStringLiteral("uid2")).toString();
    const QString vehicleUid = _uidString(vehicle->vehicleUID());
    const QString vehicleUid2 = _uid2String(vehicle->vehicleUID2());

    if (!vehicleUid2.isEmpty() && !storedUid2.isEmpty()) {
        return vehicleUid2 != storedUid2;
    }
    if (!vehicleUid.isEmpty() && !storedUid.isEmpty()) {
        return vehicleUid != storedUid;
    }
    return (!vehicleUid.isEmpty() || !vehicleUid2.isEmpty()) && (!storedUid.isEmpty() || !storedUid2.isEmpty());
}

bool VehicleProfileManager::assignVehicleToProfile(Vehicle* vehicle, const QString& profileId, bool replaceIdentity)
{
    if (!vehicle) {
        _setErrorMessage(tr("No connected vehicle is available to assign."));
        return false;
    }
    if (isLogReplay(vehicle)) {
        _setErrorMessage(tr("Vehicle profiles are not used for log replay."));
        return false;
    }
    if (_rejectIfEditingLocked()) {
        return false;
    }
    const QString vehicleUid = _uidString(vehicle->vehicleUID());
    const QString vehicleUid2 = _uid2String(vehicle->vehicleUID2());
    qCDebug(VehicleProfileManagerLog) << "Vehicle profile assignment requested:"
                                      << "system ID" << vehicle->id() << "profile ID" << profileId << "UID" << vehicleUid << "UID2" << vehicleUid2;
    if (infoForVehicle(vehicle).value(QStringLiteral("status")) == QLatin1String("identifying")) {
        _setErrorMessage(tr("Wait for vehicle identification to finish before assigning a profile."));
        qCDebug(VehicleProfileManagerLog) << "Vehicle profile assignment rejected:" << _errorMessage;
        return false;
    }

    const QVariantMap profile = _profileForId(profileId);
    if (profile.isEmpty()) {
        _setErrorMessage(tr("The selected vehicle profile no longer exists."));
        qCDebug(VehicleProfileManagerLog) << "Vehicle profile assignment rejected:" << _errorMessage;
        return false;
    }

    const bool identityConflict = assignmentRequiresConfirmation(vehicle, profileId);
    if (identityConflict && !replaceIdentity) {
        _setErrorMessage(tr("This profile is already associated with a different autopilot."));
        qCDebug(VehicleProfileManagerLog) << "Vehicle profile assignment requires confirmation"
                                          << "stored UID" << profile.value(QStringLiteral("uid")) << "stored UID2" << profile.value(QStringLiteral("uid2"));
        return false;
    }

    if (!_writeVehicleObservation(profileId, vehicle, identityConflict)) {
        return false;
    }

    _setErrorMessage(QString());
    _setVehicleInfo(
        vehicle,
        {
            {QStringLiteral("status"), QStringLiteral("matched")},
            {QStringLiteral("profileId"), profileId},
            {QStringLiteral("profileName"), _profileForId(profileId).value(QStringLiteral("name"))},
            {QStringLiteral("matchMethod"), QStringLiteral("manual")},
        });
    qCDebug(VehicleProfileManagerLog) << "Vehicle profile assigned:"
                                      << "system ID" << vehicle->id() << "profile" << _profileForId(profileId).value(QStringLiteral("name")) << "UID" << vehicleUid << "UID2"
                                      << vehicleUid2 << "replaced identity" << identityConflict;
    return true;
}

bool VehicleProfileManager::renameProfile(const QString& profileId, const QString& name)
{
    if (_rejectIfEditingLocked()) {
        return false;
    }
    const QString profileName = name.trimmed();
    if (profileName.isEmpty()) {
        _setErrorMessage(tr("Enter a name for the vehicle profile."));
        return false;
    }
    if (_profileForId(profileId).isEmpty()) {
        _setErrorMessage(tr("The selected vehicle profile no longer exists."));
        return false;
    }
    for (const QVariant& profileValue : _profiles) {
        const QVariantMap profile = profileValue.toMap();
        if ((profile.value(QStringLiteral("id")).toString() != profileId) && (profile.value(QStringLiteral("name")).toString().compare(profileName, Qt::CaseInsensitive) == 0)) {
            _setErrorMessage(tr("A vehicle profile named '%1' already exists.").arg(profileName));
            return false;
        }
    }

    QGCSqlHelper::ScopedConnection connection(_databasePath, false, QStringLiteral("VehicleProfiles"));
    if (!connection.isValid()) {
        _setErrorMessage(tr("Unable to open the vehicle profile database."));
        return false;
    }
    QSqlQuery query(connection.database());
    query.prepare(QStringLiteral("UPDATE VehicleProfiles SET name = ? WHERE id = ?"));
    query.addBindValue(profileName);
    query.addBindValue(profileId);
    if (!query.exec()) {
        _setErrorMessage(tr("Unable to rename the vehicle profile: %1").arg(query.lastError().text()));
        return false;
    }
    if (!_reloadProfiles()) {
        return false;
    }

    const QList<Vehicle*> vehicles = _vehicleInfo.keys();
    for (Vehicle* vehicle : vehicles) {
        QVariantMap info = _vehicleInfo.value(vehicle);
        if (info.value(QStringLiteral("profileId")).toString() == profileId) {
            info.insert(QStringLiteral("profileName"), profileName);
            _setVehicleInfo(vehicle, info);
        }
    }
    return true;
}

QString VehicleProfileManager::_uniqueProfileName(const QString& baseName) const
{
    QSet<QString> usedNames;
    for (const QVariant& profileValue : _profiles) {
        usedNames.insert(profileValue.toMap().value(QStringLiteral("name")).toString().toLower());
    }
    if (!usedNames.contains(baseName.toLower())) {
        return baseName;
    }
    for (int number = 2;; number++) {
        const QString candidate = QStringLiteral("%1 %2").arg(baseName).arg(number);
        if (!usedNames.contains(candidate.toLower())) {
            return candidate;
        }
    }
}

QVariantMap VehicleProfileManager::_createProfileForVehicle(Vehicle* vehicle)
{
    QString baseName = shortVehicleTypeName(vehicle->vehicleType());
    if (isMockLink(vehicle)) {
        baseName = tr("Mock: %1").arg(baseName);
    }
    const QString profileName = _uniqueProfileName(baseName);
    const QString profileId = QUuid::createUuid().toString(QUuid::WithoutBraces);

    QGCSqlHelper::ScopedConnection connection(_databasePath, false, QStringLiteral("VehicleProfiles"));
    if (!connection.isValid()) {
        _setErrorMessage(tr("Unable to open the vehicle profile database."));
        return noProfileInfo(QStringLiteral("unassigned"));
    }

    QSqlQuery query(connection.database());
    query.prepare(QStringLiteral(
        "INSERT INTO VehicleProfiles (id, name, firmware_type, vehicle_type, uid, uid2, last_seen_system_id) "
        "VALUES (?, ?, ?, ?, ?, ?, ?)"));
    query.addBindValue(profileId);
    query.addBindValue(profileName);
    query.addBindValue(static_cast<int>(vehicle->firmwareType()));
    query.addBindValue(static_cast<int>(vehicle->vehicleType()));
    query.addBindValue(_uidString(vehicle->vehicleUID()));
    query.addBindValue(_uid2String(vehicle->vehicleUID2()));
    query.addBindValue(vehicle->id());
    if (!query.exec()) {
        qCWarning(VehicleProfileManagerLog) << "Unable to create vehicle profile:" << query.lastError().text();
        _setErrorMessage(tr("Unable to save the vehicle profile: %1").arg(query.lastError().text()));
        return noProfileInfo(QStringLiteral("unassigned"));
    }
    if (!_reloadProfiles()) {
        return noProfileInfo(QStringLiteral("unassigned"));
    }

    qCDebug(VehicleProfileManagerLog) << "Vehicle profile created automatically:" << "system ID" << vehicle->id() << "profile" << profileName;
    return {
        {QStringLiteral("status"), QStringLiteral("matched")},
        {QStringLiteral("profileId"), profileId},
        {QStringLiteral("profileName"), profileName},
        {QStringLiteral("matchMethod"), QStringLiteral("auto")},
    };
}

bool VehicleProfileManager::saveEquipment(const QString& profileId, const QVariantMap& equipment)
{
    if (_rejectIfEditingLocked()) {
        return false;
    }
    const QJsonObject object = QJsonObject::fromVariantMap(equipment);
    if (!validEquipmentDocument(object)) {
        _setErrorMessage(tr("The vehicle equipment data is invalid or has an unsupported version."));
        return false;
    }

    QGCSqlHelper::ScopedConnection connection(_databasePath, false, QStringLiteral("VehicleProfiles"));
    if (!connection.isValid()) {
        _setErrorMessage(tr("Unable to open the vehicle profile database."));
        return false;
    }
    QSqlQuery query(connection.database());
    query.prepare(QStringLiteral("UPDATE VehicleProfiles SET equipment_json = ? WHERE id = ?"));
    query.addBindValue(QString::fromUtf8(QJsonDocument(object).toJson(QJsonDocument::Compact)));
    query.addBindValue(profileId);
    if (!query.exec()) {
        _setErrorMessage(tr("Unable to save vehicle equipment: %1").arg(query.lastError().text()));
        return false;
    }
    if (query.numRowsAffected() != 1) {
        _setErrorMessage(tr("The selected vehicle profile no longer exists."));
        return false;
    }
    if (!_reloadProfiles()) {
        return false;
    }

    // What is declined depends on the saved "not installed" settings, so work it out again
    const QList<Vehicle*> vehicles = _vehicleInfo.keys();
    for (Vehicle* vehicle : vehicles) {
        if (_vehicleInfo.value(vehicle).value(QStringLiteral("profileId")).toString() == profileId) {
            auto detection = _equipmentDetection.find(vehicle);
            if (detection != _equipmentDetection.end() && !detection->declinedItems.isEmpty()) {
                detection->declinedItems.clear();
                emit vehicleProfileStateChanged(vehicle);
            }
            _detectEquipment(vehicle);
        }
    }
    return true;
}

bool VehicleProfileManager::addDeclinedEquipment(Vehicle* vehicle)
{
    if (_rejectIfEditingLocked()) {
        return false;
    }
    const QString profileId = _vehicleInfo.value(vehicle).value(QStringLiteral("profileId")).toString();
    const QVariantMap profile = _profileForId(profileId);
    auto detection = _equipmentDetection.find(vehicle);
    if (profile.isEmpty() || detection == _equipmentDetection.end() || detection->declinedItems.isEmpty()) {
        _setErrorMessage(tr("There is no detected equipment to add."));
        return false;
    }

    QJsonObject equipment = QJsonObject::fromVariantMap(profile.value(QStringLiteral("equipment")).toMap());
    if (equipment.isEmpty()) {
        equipment = defaultEquipment();
    }
    QHash<QObject*, QString> addedItemIds;
    for (auto it = detection->declinedItems.constBegin(); it != detection->declinedItems.constEnd(); ++it) {
        const QString groupName = it.value().value(QStringLiteral("group")).toString();
        QJsonObject group = equipment.value(groupName).toObject();
        QJsonArray items = group.value(QStringLiteral("items")).toArray();
        QJsonObject item = it.value().value(QStringLiteral("item")).toObject();
        const QString id = newItemId(items, groupName == QLatin1String("cameras") ? QStringLiteral("camera-") : QStringLiteral("gimbal-"));
        item.insert(QStringLiteral("id"), id);
        if (groupName == QLatin1String("gimbals")) {
            item.insert(QStringLiteral("cameraIds"), QJsonArray());
        }
        items.append(item);
        group.insert(QStringLiteral("items"), items);
        group.insert(QStringLiteral("presence"), QStringLiteral("present"));
        equipment.insert(groupName, group);
        addedItemIds.insert(it.key(), id);
    }
    if (!_writeEquipment(profileId, equipment)) {
        return false;
    }

    detection = _equipmentDetection.find(vehicle);
    if (detection != _equipmentDetection.end()) {
        detection->declinedItems.clear();
        detection->recordedItemIds.insert(addedItemIds);
    }
    emit vehicleProfileStateChanged(vehicle);
    // Links the added cameras to their gimbals
    _detectEquipment(vehicle);
    return true;
}

void VehicleProfileManager::_watchEquipment(Vehicle* vehicle)
{
    EquipmentDetection& detection = _equipmentDetection[vehicle];
    const auto watch = [this, vehicle, &detection](QObject* object) {
        if (detection.watchedDevices.contains(object)) {
            return false;
        }
        detection.watchedDevices.insert(object);
        (void) connect(object, &QObject::destroyed, this, [this, vehicle, object]() {
            auto it = _equipmentDetection.find(vehicle);
            if (it != _equipmentDetection.end()) {
                it->watchedDevices.remove(object);
                it->recordedItemIds.remove(object);
                if (it->declinedItems.remove(object) > 0) {
                    emit vehicleProfileStateChanged(vehicle);
                }
            }
        });
        return true;
    };
    const auto detect = [this, vehicle]() { _detectEquipment(vehicle); };

    if (QGCCameraManager* const cameraManager = vehicle->cameraManager()) {
        if (watch(cameraManager)) {
            (void) connect(cameraManager, &QGCCameraManager::camerasChanged, this, detect);
        }
        QmlObjectListModel* const cameras = cameraManager->cameras();
        for (int index = 0; index < cameras->count(); index++) {
            auto* const camera = qobject_cast<MavlinkCameraControlInterface*>(cameras->get(index));
            if (camera && watch(camera)) {
                (void) connect(camera, &MavlinkCameraControlInterface::infoChanged, this, detect);
            }
        }
    }
    if (GimbalController* const gimbalController = vehicle->gimbalController()) {
        QmlObjectListModel* const gimbals = gimbalController->gimbals();
        if (watch(gimbals)) {
            (void) connect(gimbals, &QmlObjectListModel::countChanged, this, detect);
        }
        for (int index = 0; index < gimbals->count(); index++) {
            auto* const gimbal = qobject_cast<Gimbal*>(gimbals->get(index));
            if (gimbal && watch(gimbal)) {
                (void) connect(gimbal, &Gimbal::deviceNameChanged, this, detect);
                (void) connect(gimbal, &Gimbal::capabilityFlagsChanged, this, detect);
            }
        }
    }
}

void VehicleProfileManager::_detectEquipment(Vehicle* vehicle)
{
    const QVariantMap info = _vehicleInfo.value(vehicle);
    if (info.value(QStringLiteral("status")).toString() != QLatin1String("matched")) {
        return;
    }
    const QString profileId = info.value(QStringLiteral("profileId")).toString();
    const QVariantMap profile = _profileForId(profileId);
    if (profile.isEmpty()) {
        return;
    }

    _watchEquipment(vehicle);
    EquipmentDetection& detection = _equipmentDetection[vehicle];
    QJsonObject equipment = QJsonObject::fromVariantMap(profile.value(QStringLiteral("equipment")).toMap());
    if (equipment.isEmpty()) {
        equipment = defaultEquipment();
    }
    bool equipmentChanged = false;
    bool declinedChanged = false;

    const QList<DetectedDevice> devices = detectedDevices(vehicle);
    for (const DetectedDevice& device : devices) {
        QJsonObject group = equipment.value(device.group).toObject();
        QJsonArray items = group.value(QStringLiteral("items")).toArray();

        // Already recorded on this connection, or on an earlier one: only fill in values that were unknown then
        qsizetype index = -1;
        if (detection.recordedItemIds.contains(device.device)) {
            index = itemIndex(items, detection.recordedItemIds.value(device.device));
            if (index < 0) {
                // The user removed it while connected; it isn't added back until the next connection
                continue;
            }
        } else {
            const QList<QString> claimedValues = detection.recordedItemIds.values();
            const QSet<QString> claimed(claimedValues.cbegin(), claimedValues.cend());
            const QString detectedKey = device.item.value(QStringLiteral("detectedKey")).toString();
            for (qsizetype candidate = 0; candidate < items.size(); candidate++) {
                const QJsonObject item = items.at(candidate).toObject();
                if (item.value(QStringLiteral("detectedKey")).toString() == detectedKey && !claimed.contains(item.value(QStringLiteral("id")).toString())) {
                    index = candidate;
                    detection.recordedItemIds.insert(device.device, item.value(QStringLiteral("id")).toString());
                    break;
                }
            }
        }
        if (index >= 0) {
            QJsonObject item = items.at(index).toObject();
            if (fillMissingValues(item, device.item)) {
                items.replace(index, item);
                group.insert(QStringLiteral("items"), items);
                equipment.insert(device.group, group);
                equipmentChanged = true;
            }
            continue;
        }

        if (group.value(QStringLiteral("presence")).toString() == QLatin1String("absent")) {
            const QJsonObject declined{{QStringLiteral("group"), device.group}, {QStringLiteral("item"), device.item}};
            if (detection.declinedItems.value(device.device) != declined) {
                detection.declinedItems.insert(device.device, declined);
                declinedChanged = true;
            }
            continue;
        }

        QJsonObject item = device.item;
        const QString id = newItemId(items, device.group == QLatin1String("cameras") ? QStringLiteral("camera-") : QStringLiteral("gimbal-"));
        item.insert(QStringLiteral("id"), id);
        if (device.group == QLatin1String("gimbals")) {
            item.insert(QStringLiteral("cameraIds"), QJsonArray());
        }
        items.append(item);
        group.insert(QStringLiteral("items"), items);
        group.insert(QStringLiteral("presence"), QStringLiteral("present"));
        equipment.insert(device.group, group);
        detection.recordedItemIds.insert(device.device, id);
        equipmentChanged = true;
    }

    // Link each camera to the gimbal it is mounted on, unless the profile already links it to one
    const QJsonArray cameraItems = equipment.value(QStringLiteral("cameras")).toObject().value(QStringLiteral("items")).toArray();
    QJsonObject gimbalGroup = equipment.value(QStringLiteral("gimbals")).toObject();
    QJsonArray gimbalItems = gimbalGroup.value(QStringLiteral("items")).toArray();
    for (const DetectedDevice& camera : devices) {
        if (camera.group != QLatin1String("cameras") || camera.gimbalDeviceId == 0 || !detection.recordedItemIds.contains(camera.device)) {
            continue;
        }
        const QString cameraId = detection.recordedItemIds.value(camera.device);
        if (itemIndex(cameraItems, cameraId) < 0) {
            continue;
        }
        const bool linked = std::any_of(gimbalItems.cbegin(), gimbalItems.cend(), [&cameraId](const QJsonValue& gimbal) {
            return gimbal.toObject().value(QStringLiteral("cameraIds")).toArray().contains(cameraId);
        });
        if (linked) {
            continue;
        }
        for (const DetectedDevice& gimbal : devices) {
            if (gimbal.group != QLatin1String("gimbals") || gimbal.gimbalDeviceId != camera.gimbalDeviceId || !detection.recordedItemIds.contains(gimbal.device)) {
                continue;
            }
            const qsizetype index = itemIndex(gimbalItems, detection.recordedItemIds.value(gimbal.device));
            if (index < 0) {
                continue;
            }
            QJsonObject gimbalItem = gimbalItems.at(index).toObject();
            QJsonArray cameraIds = gimbalItem.value(QStringLiteral("cameraIds")).toArray();
            cameraIds.append(cameraId);
            gimbalItem.insert(QStringLiteral("cameraIds"), cameraIds);
            gimbalItems.replace(index, gimbalItem);
            gimbalGroup.insert(QStringLiteral("items"), gimbalItems);
            equipment.insert(QStringLiteral("gimbals"), gimbalGroup);
            equipmentChanged = true;
            break;
        }
    }

    if (equipmentChanged) {
        qCDebug(VehicleProfileManagerLog) << "Detected equipment recorded in vehicle profile" << profile.value(QStringLiteral("name"));
        (void) _writeEquipment(profileId, equipment);
    }
    if (declinedChanged) {
        emit vehicleProfileStateChanged(vehicle);
    }
}

bool VehicleProfileManager::_writeEquipment(const QString& profileId, const QJsonObject& equipment)
{
    if (!validEquipmentDocument(equipment)) {
        qCWarning(VehicleProfileManagerLog) << "Detected equipment would make an invalid profile; not saved" << profileId;
        return false;
    }
    QGCSqlHelper::ScopedConnection connection(_databasePath, false, QStringLiteral("VehicleProfiles"));
    if (!connection.isValid()) {
        _setErrorMessage(tr("Unable to open the vehicle profile database."));
        return false;
    }
    QSqlQuery query(connection.database());
    query.prepare(QStringLiteral("UPDATE VehicleProfiles SET equipment_json = ? WHERE id = ?"));
    query.addBindValue(QString::fromUtf8(QJsonDocument(equipment).toJson(QJsonDocument::Compact)));
    query.addBindValue(profileId);
    if (!query.exec()) {
        _setErrorMessage(tr("Unable to save vehicle equipment: %1").arg(query.lastError().text()));
        return false;
    }
    return _reloadProfiles();
}

QVariantMap VehicleProfileManager::findProfileForIdentity(quint64 uid, const QByteArray& uid2) const
{
    const QString uidValue = _uidString(uid);
    const QString uid2Value = _uid2String(uid2);
    if (uidValue.isEmpty() && uid2Value.isEmpty()) {
        return {
            {QStringLiteral("status"), QStringLiteral("unavailable")},
            {QStringLiteral("profileId"), QString()},
            {QStringLiteral("profileName"), QString()},
            {QStringLiteral("matchMethod"), QString()},
        };
    }

    QList<QVariantMap> candidates;
    QString matchMethod;
    if (!uid2Value.isEmpty()) {
        for (const QVariant& profileValue : _profiles) {
            const QVariantMap profile = profileValue.toMap();
            if (profile.value(QStringLiteral("uid2")).toString() == uid2Value) {
                candidates.append(profile);
            }
        }
        matchMethod = QStringLiteral("uid2");

        if (candidates.isEmpty() && !uidValue.isEmpty()) {
            for (const QVariant& profileValue : _profiles) {
                const QVariantMap profile = profileValue.toMap();
                if (profile.value(QStringLiteral("uid2")).toString().isEmpty() && profile.value(QStringLiteral("uid")).toString() == uidValue) {
                    candidates.append(profile);
                }
            }
            matchMethod = QStringLiteral("uid");
        }
    } else {
        for (const QVariant& profileValue : _profiles) {
            const QVariantMap profile = profileValue.toMap();
            if (profile.value(QStringLiteral("uid")).toString() == uidValue) {
                candidates.append(profile);
            }
        }
        matchMethod = QStringLiteral("uid");
    }

    if (candidates.size() == 1) {
        return {
            {QStringLiteral("status"), QStringLiteral("matched")},
            {QStringLiteral("profileId"), candidates.first().value(QStringLiteral("id"))},
            {QStringLiteral("profileName"), candidates.first().value(QStringLiteral("name"))},
            {QStringLiteral("matchMethod"), matchMethod},
        };
    }

    if (candidates.size() > 1) {
        qCWarning(VehicleProfileManagerLog) << "Autopilot identity is stored in more than one vehicle profile; treating it as unassigned"
                                            << "UID" << uidValue << "UID2" << uid2Value;
    }
    return {
        {QStringLiteral("status"), QStringLiteral("unassigned")},
        {QStringLiteral("profileId"), QString()},
        {QStringLiteral("profileName"), QString()},
        {QStringLiteral("matchMethod"), QString()},
    };
}

QVariantMap VehicleProfileManager::_findProfileForSystemId(int systemId, int firmwareType, int vehicleType) const
{
    QList<QVariantMap> candidates;
    for (const QVariant& profileValue : _profiles) {
        const QVariantMap profile = profileValue.toMap();
        if (profile.value(QStringLiteral("uid")).toString().isEmpty() && profile.value(QStringLiteral("uid2")).toString().isEmpty() &&
            profile.value(QStringLiteral("lastSeenSystemId")).toInt() == systemId && profile.value(QStringLiteral("firmwareType")).toInt() == firmwareType &&
            profile.value(QStringLiteral("vehicleType")).toInt() == vehicleType) {
            candidates.append(profile);
        }
    }

    if (candidates.size() == 1) {
        return {
            {QStringLiteral("status"), QStringLiteral("matched")},
            {QStringLiteral("profileId"), candidates.first().value(QStringLiteral("id"))},
            {QStringLiteral("profileName"), candidates.first().value(QStringLiteral("name"))},
            {QStringLiteral("matchMethod"), QStringLiteral("systemId")},
        };
    }
    if (candidates.size() > 1) {
        qCWarning(VehicleProfileManagerLog) << "System ID is stored in more than one vehicle profile without a hardware ID; treating it as unassigned"
                                            << "system ID" << systemId;
    }
    return noProfileInfo(QStringLiteral("unassigned"));
}

bool VehicleProfileManager::_initializeDatabase()
{
    QGCSqlHelper::ScopedConnection connection(_databasePath, false, QStringLiteral("VehicleProfiles"));
    if (!connection.isValid()) {
        _setErrorMessage(tr("Unable to open the vehicle profile database."));
        qCWarning(VehicleProfileManagerLog) << _errorMessage << _databasePath;
        return false;
    }

    QSqlDatabase database = connection.database();
    const std::optional<int> schemaVersion = QGCSqlHelper::userVersion(database);
    if (!schemaVersion) {
        _setErrorMessage(tr("Unable to read the vehicle profile database version."));
        return false;
    }
    if (*schemaVersion > _schemaVersion) {
        _setErrorMessage(tr("The vehicle profile database was created by a newer version of QGroundControl."));
        return false;
    }
    if (*schemaVersion == _schemaVersion) {
        return true;
    }

    if (!database.transaction()) {
        _setErrorMessage(tr("Unable to create the vehicle profile database: %1").arg(database.lastError().text()));
        return false;
    }
    QSqlQuery query(database);
    if (!query.exec(QStringLiteral(
            "CREATE TABLE VehicleProfiles ("
            "id TEXT PRIMARY KEY NOT NULL, "
            "name TEXT NOT NULL, "
            "firmware_type INTEGER NOT NULL, "
            "vehicle_type INTEGER NOT NULL, "
            "uid TEXT NOT NULL DEFAULT '', "
            "uid2 TEXT NOT NULL DEFAULT '', "
            "last_seen_system_id INTEGER NOT NULL DEFAULT 0, "
            "equipment_json TEXT NOT NULL DEFAULT '{}')"))) {
        _setErrorMessage(tr("Unable to create the vehicle profile table: %1").arg(query.lastError().text()));
        database.rollback();
        return false;
    }
    if (!QGCSqlHelper::setUserVersion(database, _schemaVersion)) {
        _setErrorMessage(tr("Unable to update the vehicle profile database version."));
        database.rollback();
        return false;
    }
    if (!database.commit()) {
        _setErrorMessage(tr("Unable to create the vehicle profile database: %1").arg(database.lastError().text()));
        database.rollback();
        return false;
    }

    return true;
}

bool VehicleProfileManager::_reloadProfiles()
{
    QGCSqlHelper::ScopedConnection connection(_databasePath, false, QStringLiteral("VehicleProfiles"));
    if (!connection.isValid()) {
        _setErrorMessage(tr("Unable to open the vehicle profile database."));
        return false;
    }

    QSqlQuery query(connection.database());
    if (!query.exec(QStringLiteral("SELECT id, name, firmware_type, vehicle_type, uid, uid2, last_seen_system_id, equipment_json "
                                   "FROM VehicleProfiles ORDER BY name COLLATE NOCASE, id"))) {
        _setErrorMessage(tr("Unable to load vehicle profiles: %1").arg(query.lastError().text()));
        return false;
    }

    QVariantList profiles;
    while (query.next()) {
        QJsonParseError parseError;
        const QJsonDocument equipment = QJsonDocument::fromJson(query.value(7).toString().toUtf8(), &parseError);
        if (parseError.error != QJsonParseError::NoError || !equipment.isObject()) {
            _setErrorMessage(tr("Unable to read equipment for vehicle profile '%1'.").arg(query.value(1).toString()));
            return false;
        }
        if (!equipment.object().isEmpty() && !validEquipmentDocument(equipment.object())) {
            _setErrorMessage(tr("Vehicle profile '%1' has invalid or unsupported equipment data.").arg(query.value(1).toString()));
            return false;
        }
        profiles.append(QVariantMap{
            {QStringLiteral("id"), query.value(0).toString()},
            {QStringLiteral("name"), query.value(1).toString()},
            {QStringLiteral("firmwareType"), query.value(2).toInt()},
            {QStringLiteral("vehicleType"), query.value(3).toInt()},
            {QStringLiteral("uid"), query.value(4).toString()},
            {QStringLiteral("uid2"), query.value(5).toString()},
            {QStringLiteral("lastSeenSystemId"), query.value(6).toUInt()},
            {QStringLiteral("equipment"), equipment.object().toVariantMap()},
        });
    }

    _profiles = profiles;
    _setErrorMessage(QString());
    emit profilesChanged();
    return true;
}

bool VehicleProfileManager::_writeVehicleObservation(const QString& profileId, Vehicle* vehicle, bool replaceIdentity)
{
    if (!vehicle) {
        return false;
    }

    QGCSqlHelper::ScopedConnection connection(_databasePath, false, QStringLiteral("VehicleProfiles"));
    if (!connection.isValid()) {
        _setErrorMessage(tr("Unable to open the vehicle profile database."));
        return false;
    }

    QSqlDatabase database = connection.database();
    if (!database.transaction()) {
        _setErrorMessage(tr("Unable to update the vehicle profile: %1").arg(database.lastError().text()));
        return false;
    }

    const QString uid = _uidString(vehicle->vehicleUID());
    const QString uid2 = _uid2String(vehicle->vehicleUID2());

    // An autopilot belongs to one profile: take its identity away from any other profile that matches it,
    // using the same rules as findProfileForIdentity and the system ID fallback.
    QSqlQuery clearQuery(database);
    if (!uid2.isEmpty()) {
        clearQuery.prepare(QStringLiteral(
            "UPDATE VehicleProfiles SET uid = '', uid2 = '' "
            "WHERE id <> ? AND (uid2 = ? OR (uid2 = '' AND ? <> '' AND uid = ?))"));
        clearQuery.addBindValue(profileId);
        clearQuery.addBindValue(uid2);
        clearQuery.addBindValue(uid);
        clearQuery.addBindValue(uid);
    } else if (!uid.isEmpty()) {
        clearQuery.prepare(QStringLiteral("UPDATE VehicleProfiles SET uid = '', uid2 = '' WHERE id <> ? AND uid = ?"));
        clearQuery.addBindValue(profileId);
        clearQuery.addBindValue(uid);
    } else {
        // No hardware ID: the system ID is the identity, among profiles that have no hardware ID either
        clearQuery.prepare(QStringLiteral(
            "UPDATE VehicleProfiles SET last_seen_system_id = 0 "
            "WHERE id <> ? AND uid = '' AND uid2 = '' AND last_seen_system_id = ? AND firmware_type = ? AND vehicle_type = ?"));
        clearQuery.addBindValue(profileId);
        clearQuery.addBindValue(vehicle->id());
        clearQuery.addBindValue(static_cast<int>(vehicle->firmwareType()));
        clearQuery.addBindValue(static_cast<int>(vehicle->vehicleType()));
    }
    if (!clearQuery.exec()) {
        _setErrorMessage(tr("Unable to update the vehicle profile: %1").arg(clearQuery.lastError().text()));
        database.rollback();
        return false;
    }

    QSqlQuery query(database);
    query.prepare(QStringLiteral(
        "UPDATE VehicleProfiles SET firmware_type = ?, vehicle_type = ?, "
        "uid = CASE WHEN ? OR ? <> '' THEN ? ELSE uid END, "
        "uid2 = CASE WHEN ? OR ? <> '' THEN ? ELSE uid2 END, "
        "last_seen_system_id = ? WHERE id = ?"));
    query.addBindValue(static_cast<int>(vehicle->firmwareType()));
    query.addBindValue(static_cast<int>(vehicle->vehicleType()));
    query.addBindValue(replaceIdentity);
    query.addBindValue(uid);
    query.addBindValue(uid);
    query.addBindValue(replaceIdentity);
    query.addBindValue(uid2);
    query.addBindValue(uid2);
    query.addBindValue(vehicle->id());
    query.addBindValue(profileId);
    if (!query.exec()) {
        _setErrorMessage(tr("Unable to update the vehicle profile: %1").arg(query.lastError().text()));
        database.rollback();
        return false;
    }
    if (query.numRowsAffected() != 1) {
        _setErrorMessage(tr("The selected vehicle profile could not be updated."));
        database.rollback();
        return false;
    }
    if (!database.commit()) {
        _setErrorMessage(tr("Unable to update the vehicle profile: %1").arg(database.lastError().text()));
        database.rollback();
        return false;
    }

    return _reloadProfiles();
}

QVariantMap VehicleProfileManager::_profileForId(const QString& profileId) const
{
    for (const QVariant& profileValue : _profiles) {
        const QVariantMap profile = profileValue.toMap();
        if (profile.value(QStringLiteral("id")).toString() == profileId) {
            return profile;
        }
    }
    return {};
}

void VehicleProfileManager::_setVehicleInfo(Vehicle* vehicle, const QVariantMap& info)
{
    if (_vehicleInfo.value(vehicle) == info) {
        return;
    }
    const QString previousProfileId = _vehicleInfo.value(vehicle).value(QStringLiteral("profileId")).toString();
    _vehicleInfo.insert(vehicle, info);
    if (info.value(QStringLiteral("profileId")).toString() != previousProfileId) {
        auto detection = _equipmentDetection.find(vehicle);
        if (detection != _equipmentDetection.end()) {
            detection->recordedItemIds.clear();
            detection->declinedItems.clear();
        }
    }
    emit vehicleProfileStateChanged(vehicle);
    _detectEquipment(vehicle);
}

void VehicleProfileManager::_setErrorMessage(const QString& message)
{
    if (_errorMessage == message) {
        return;
    }
    _errorMessage = message;
    emit errorMessageChanged();
}

void VehicleProfileManager::_updateEditingLocked()
{
    const QList<Vehicle*> vehicles = _vehicleInfo.keys();
    const bool locked = std::any_of(vehicles.cbegin(), vehicles.cend(), [](const Vehicle* vehicle) { return !vehicle->isInitialConnectComplete(); });
    if (_editingLocked != locked) {
        _editingLocked = locked;
        emit editingLockedChanged();
    }
}

bool VehicleProfileManager::_rejectIfEditingLocked()
{
    if (_editingLocked) {
        _setErrorMessage(tr("Wait for connected vehicles to finish syncing before changing vehicle profiles."));
    }
    return _editingLocked;
}

QString VehicleProfileManager::_uidString(quint64 uid)
{
    return uid == 0 ? QStringLiteral("") : QString::number(uid, 16).rightJustified(16, QLatin1Char('0')).toUpper();
}

QString VehicleProfileManager::_uid2String(const QByteArray& uid2)
{
    if (uid2.isEmpty() || std::all_of(uid2.cbegin(), uid2.cend(), [](char value) { return value == 0; })) {
        return QStringLiteral("");
    }
    return QString::fromLatin1(uid2.toHex().toUpper());
}
