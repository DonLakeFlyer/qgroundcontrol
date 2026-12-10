#include "VehicleProfileManager.h"

#include <algorithm>

#include <QtCore/QDir>
#include <QtCore/QFileInfo>
#include <QtCore/QStandardPaths>
#include <QtCore/QUuid>
#include <QtSql/QSqlError>
#include <QtSql/QSqlQuery>

#include "QGCLoggingCategory.h"
#include "QGCSqlHelper.h"
#include "Vehicle.h"

QGC_LOGGING_CATEGORY(VehicleProfileManagerLog, "Vehicle.VehicleProfileManager")

VehicleProfileManager::VehicleProfileManager(const QString& databasePath, QObject* parent)
    : QObject(parent)
{
    if (databasePath.isEmpty()) {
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

    _setVehicleInfo(vehicle, {
                                 {QStringLiteral("status"), QStringLiteral("identifying")},
                                 {QStringLiteral("profileId"), QString()},
                                 {QStringLiteral("profileName"), QString()},
                                 {QStringLiteral("matchMethod"), QString()},
                             });
    (void) connect(vehicle, &QObject::destroyed, this, [this, vehicle]() { _vehicleInfo.remove(vehicle); });
}

void VehicleProfileManager::resolveVehicleIdentity(Vehicle* vehicle, quint64 uid, const QByteArray& uid2)
{
    if (!vehicle) {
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
    }

    qCDebug(VehicleProfileManagerLog) << "Vehicle profile identity resolved:"
                                      << "system ID" << vehicle->id() << "UID" << _uidString(uid) << "UID2"
                                      << _uid2String(uid2) << "status" << match.value(QStringLiteral("status"))
                                      << "profile" << match.value(QStringLiteral("profileName")) << "match method"
                                      << match.value(QStringLiteral("matchMethod"));
    _setVehicleInfo(vehicle, match);
}

void VehicleProfileManager::vehicleIdentityUnavailable(Vehicle* vehicle)
{
    if (!vehicle) {
        return;
    }

    _setVehicleInfo(vehicle, {
                                 {QStringLiteral("status"), QStringLiteral("unavailable")},
                                 {QStringLiteral("profileId"), QString()},
                                 {QStringLiteral("profileName"), QString()},
                                 {QStringLiteral("matchMethod"), QString()},
                             });
}

QVariantMap VehicleProfileManager::infoForVehicle(Vehicle* vehicle) const
{
    return _vehicleInfo.value(vehicle, {
                                           {QStringLiteral("status"), QStringLiteral("unavailable")},
                                           {QStringLiteral("profileId"), QString()},
                                           {QStringLiteral("profileName"), QString()},
                                           {QStringLiteral("matchMethod"), QString()},
                                       });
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
    const QString vehicleUid = _uidString(vehicle->vehicleUID());
    const QString vehicleUid2 = _uid2String(vehicle->vehicleUID2());
    qCDebug(VehicleProfileManagerLog) << "Vehicle profile assignment requested:"
                                      << "system ID" << vehicle->id() << "profile ID" << profileId << "UID"
                                      << vehicleUid << "UID2" << vehicleUid2;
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
                                          << "stored UID" << profile.value(QStringLiteral("uid")) << "stored UID2"
                                          << profile.value(QStringLiteral("uid2"));
        return false;
    }

    if (!_writeVehicleObservation(profileId, vehicle, identityConflict)) {
        return false;
    }

    _setErrorMessage(QString());
    _setVehicleInfo(vehicle,
                    {
                        {QStringLiteral("status"), QStringLiteral("matched")},
                        {QStringLiteral("profileId"), profileId},
                        {QStringLiteral("profileName"), _profileForId(profileId).value(QStringLiteral("name"))},
                        {QStringLiteral("matchMethod"), QStringLiteral("manual")},
                    });
    qCDebug(VehicleProfileManagerLog) << "Vehicle profile assigned:"
                                      << "system ID" << vehicle->id() << "profile"
                                      << _profileForId(profileId).value(QStringLiteral("name")) << "UID" << vehicleUid
                                      << "UID2" << vehicleUid2 << "replaced identity" << identityConflict;
    return true;
}

bool VehicleProfileManager::createProfileForVehicle(Vehicle* vehicle, const QString& name)
{
    if (!vehicle) {
        _setErrorMessage(tr("No connected vehicle is available to save as a profile."));
        return false;
    }
    if (infoForVehicle(vehicle).value(QStringLiteral("status")) == QLatin1String("identifying")) {
        _setErrorMessage(tr("Wait for vehicle identification to finish before creating a profile."));
        return false;
    }

    const QString profileName = name.trimmed();
    if (profileName.isEmpty()) {
        _setErrorMessage(tr("Enter a name for the vehicle profile."));
        return false;
    }

    const QString uid = _uidString(vehicle->vehicleUID());
    const QString uid2 = _uid2String(vehicle->vehicleUID2());
    const QVariantMap match = findProfileForIdentity(vehicle->vehicleUID(), vehicle->vehicleUID2());
    if (match.value(QStringLiteral("status")).toString() == QLatin1String("matched")) {
        _setErrorMessage(tr("This autopilot already matches the profile '%1'.")
                             .arg(match.value(QStringLiteral("profileName")).toString()));
        return false;
    }
    if (match.value(QStringLiteral("status")).toString() == QLatin1String("ambiguous")) {
        _setErrorMessage(tr("This autopilot matches more than one profile. Assign it to a profile instead."));
        return false;
    }

    const QString profileId = QUuid::createUuid().toString(QUuid::WithoutBraces);
    QGCSqlHelper::ScopedConnection connection(_databasePath, false, QStringLiteral("VehicleProfiles"));
    if (!connection.isValid()) {
        _setErrorMessage(tr("Unable to open the vehicle profile database."));
        return false;
    }

    QSqlQuery query(connection.database());
    query.prepare(QStringLiteral(
        "INSERT INTO VehicleProfiles (id, name, firmware_type, vehicle_type, uid, uid2, last_seen_system_id) "
        "VALUES (?, ?, ?, ?, ?, ?, ?)"));
    query.addBindValue(profileId);
    query.addBindValue(profileName);
    query.addBindValue(static_cast<int>(vehicle->firmwareType()));
    query.addBindValue(static_cast<int>(vehicle->vehicleType()));
    query.addBindValue(uid);
    query.addBindValue(uid2);
    query.addBindValue(vehicle->id());
    if (!query.exec()) {
        qCWarning(VehicleProfileManagerLog) << "Unable to create vehicle profile:" << query.lastError().text();
        _setErrorMessage(tr("Unable to save the vehicle profile: %1").arg(query.lastError().text()));
        return false;
    }

    if (!_reloadProfiles()) {
        return false;
    }

    _setErrorMessage(QString());
    _setVehicleInfo(vehicle, {
                                 {QStringLiteral("status"), QStringLiteral("matched")},
                                 {QStringLiteral("profileId"), profileId},
                                 {QStringLiteral("profileName"), profileName},
                                 {QStringLiteral("matchMethod"), QStringLiteral("created")},
                             });
    return true;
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
                if (profile.value(QStringLiteral("uid2")).toString().isEmpty() &&
                    profile.value(QStringLiteral("uid")).toString() == uidValue) {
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

    return {
        {QStringLiteral("status"), candidates.isEmpty() ? QStringLiteral("unassigned") : QStringLiteral("ambiguous")},
        {QStringLiteral("profileId"), QString()},
        {QStringLiteral("profileName"), QString()},
        {QStringLiteral("matchMethod"), QString()},
    };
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
    if (*schemaVersion > 1) {
        _setErrorMessage(tr("The vehicle profile database was created by a newer version of QGroundControl."));
        return false;
    }

    QSqlQuery query(connection.database());
    if (!query.exec(QStringLiteral("CREATE TABLE IF NOT EXISTS VehicleProfiles ("
                                   "id TEXT PRIMARY KEY NOT NULL, "
                                   "name TEXT NOT NULL, "
                                   "firmware_type INTEGER NOT NULL, "
                                   "vehicle_type INTEGER NOT NULL, "
                                   "uid TEXT NOT NULL DEFAULT '', "
                                   "uid2 TEXT NOT NULL DEFAULT '', "
                                   "last_seen_system_id INTEGER NOT NULL DEFAULT 0)"))) {
        _setErrorMessage(tr("Unable to create the vehicle profile table: %1").arg(query.lastError().text()));
        return false;
    }

    if (*schemaVersion == 0 && !QGCSqlHelper::setUserVersion(database, 1)) {
        _setErrorMessage(tr("Unable to update the vehicle profile database version."));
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
    if (!query.exec(QStringLiteral("SELECT id, name, firmware_type, vehicle_type, uid, uid2, last_seen_system_id "
                                   "FROM VehicleProfiles ORDER BY name COLLATE NOCASE, id"))) {
        _setErrorMessage(tr("Unable to load vehicle profiles: %1").arg(query.lastError().text()));
        return false;
    }

    QVariantList profiles;
    while (query.next()) {
        profiles.append(QVariantMap{
            {QStringLiteral("id"), query.value(0).toString()},
            {QStringLiteral("name"), query.value(1).toString()},
            {QStringLiteral("firmwareType"), query.value(2).toInt()},
            {QStringLiteral("vehicleType"), query.value(3).toInt()},
            {QStringLiteral("uid"), query.value(4).toString()},
            {QStringLiteral("uid2"), query.value(5).toString()},
            {QStringLiteral("lastSeenSystemId"), query.value(6).toUInt()},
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

    QSqlQuery query(connection.database());
    query.prepare(
        QStringLiteral("UPDATE VehicleProfiles SET firmware_type = ?, vehicle_type = ?, "
                       "uid = CASE WHEN ? OR ? <> '' THEN ? ELSE uid END, "
                       "uid2 = CASE WHEN ? OR ? <> '' THEN ? ELSE uid2 END, "
                       "last_seen_system_id = ? WHERE id = ?"));
    const QString uid = _uidString(vehicle->vehicleUID());
    const QString uid2 = _uid2String(vehicle->vehicleUID2());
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
        return false;
    }
    if (query.numRowsAffected() != 1) {
        _setErrorMessage(tr("The selected vehicle profile could not be updated."));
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
    _vehicleInfo.insert(vehicle, info);
    emit vehicleProfileStateChanged(vehicle);
}

void VehicleProfileManager::_setErrorMessage(const QString& message)
{
    if (_errorMessage == message) {
        return;
    }
    _errorMessage = message;
    emit errorMessageChanged();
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
