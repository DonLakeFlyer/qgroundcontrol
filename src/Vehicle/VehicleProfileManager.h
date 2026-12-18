#pragma once

#include <memory>

#include <QtCore/QByteArray>
#include <QtCore/QHash>
#include <QtCore/QJsonObject>
#include <QtCore/QObject>
#include <QtCore/QSet>
#include <QtCore/QTemporaryDir>
#include <QtCore/QVariantList>
#include <QtCore/QVariantMap>

class Vehicle;

class VehicleProfileManager : public QObject
{
    Q_OBJECT
    Q_PROPERTY(QVariantList profiles READ profiles NOTIFY profilesChanged)
    Q_PROPERTY(QString errorMessage READ errorMessage NOTIFY errorMessageChanged)
    Q_PROPERTY(bool editingLocked READ editingLocked NOTIFY editingLockedChanged)

public:
    explicit VehicleProfileManager(const QString& databasePath = QString(), QObject* parent = nullptr);

    QVariantList profiles() const { return _profiles; }

    QString errorMessage() const { return _errorMessage; }

    /// True while any tracked vehicle is still syncing; user changes to profiles are refused until it finishes
    bool editingLocked() const { return _editingLocked; }

    void trackVehicle(Vehicle* vehicle);
    void resolveVehicleIdentity(Vehicle* vehicle, quint64 uid, const QByteArray& uid2);
    /// The autopilot reported no hardware ID, or wasn't asked: match by system ID, unless this is a log replay.
    /// Like resolveVehicleIdentity, a vehicle no profile matches gets a new profile.
    void resolveVehicleWithoutHardwareIdentity(Vehicle* vehicle);

    Q_INVOKABLE QVariantMap infoForVehicle(Vehicle* vehicle) const;
    Q_INVOKABLE bool assignmentRequiresConfirmation(Vehicle* vehicle, const QString& profileId) const;
    Q_INVOKABLE bool assignVehicleToProfile(Vehicle* vehicle, const QString& profileId, bool replaceIdentity = false);
    Q_INVOKABLE bool renameProfile(const QString& profileId, const QString& name);
    Q_INVOKABLE bool saveEquipment(const QString& profileId, const QVariantMap& equipment);
    /// Adds the equipment detected on the vehicle that its profile lists as not installed, marking it installed
    Q_INVOKABLE bool addDeclinedEquipment(Vehicle* vehicle);

    QVariantMap findProfileForIdentity(quint64 uid, const QByteArray& uid2) const;

signals:
    void profilesChanged();
    void vehicleProfileStateChanged(Vehicle* vehicle);
    void errorMessageChanged();
    void editingLockedChanged();

private:
    bool _initializeDatabase();
    bool _reloadProfiles();
    bool _writeVehicleObservation(const QString& profileId, Vehicle* vehicle, bool replaceIdentity = false);
    QVariantMap _profileForId(const QString& profileId) const;
    QVariantMap _findProfileForSystemId(int systemId, int firmwareType, int vehicleType) const;
    /// Saves a new profile for a vehicle no profile matches, named after its vehicle type
    QVariantMap _createProfileForVehicle(Vehicle* vehicle);
    QString _uniqueProfileName(const QString& baseName) const;
    void _setVehicleInfo(Vehicle* vehicle, const QVariantMap& info);
    void _watchEquipment(Vehicle* vehicle);
    /// Adds the cameras and gimbals detected on the vehicle to its profile. Detection only adds: it never removes
    /// equipment, never changes what is already recorded, and never adds to an equipment type marked not installed.
    void _detectEquipment(Vehicle* vehicle);
    bool _writeEquipment(const QString& profileId, const QJsonObject& equipment);
    void _setErrorMessage(const QString& message);
    void _updateEditingLocked();
    bool _rejectIfEditingLocked();
    static QString _uidString(quint64 uid);
    static QString _uid2String(const QByteArray& uid2);

    static constexpr int _schemaVersion = 1;

    std::unique_ptr<QTemporaryDir> _unitTestDatabaseDir;
    QString _databasePath;
    QString _errorMessage;
    bool _editingLocked = false;
    QVariantList _profiles;
    QHash<Vehicle*, QVariantMap> _vehicleInfo;

    struct EquipmentDetection
    {
        QSet<QObject*> watchedDevices;
        QHash<QObject*, QString> recordedItemIds;    ///< Detected device to the profile item it was recorded as
        QHash<QObject*, QJsonObject> declinedItems;  ///< Detected device not recorded because its type is "not installed"
    };
    QHash<Vehicle*, EquipmentDetection> _equipmentDetection;
};
