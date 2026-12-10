#pragma once

#include <QtCore/QByteArray>
#include <QtCore/QHash>
#include <QtCore/QObject>
#include <QtCore/QVariantList>
#include <QtCore/QVariantMap>

class Vehicle;

class VehicleProfileManager : public QObject
{
    Q_OBJECT
    Q_PROPERTY(QVariantList profiles READ profiles NOTIFY profilesChanged)
    Q_PROPERTY(QString errorMessage READ errorMessage NOTIFY errorMessageChanged)

public:
    explicit VehicleProfileManager(const QString& databasePath = QString(), QObject* parent = nullptr);

    QVariantList profiles() const { return _profiles; }

    QString errorMessage() const { return _errorMessage; }

    void trackVehicle(Vehicle* vehicle);
    void resolveVehicleIdentity(Vehicle* vehicle, quint64 uid, const QByteArray& uid2);
    void vehicleIdentityUnavailable(Vehicle* vehicle);

    Q_INVOKABLE QVariantMap infoForVehicle(Vehicle* vehicle) const;
    Q_INVOKABLE bool assignmentRequiresConfirmation(Vehicle* vehicle, const QString& profileId) const;
    Q_INVOKABLE bool assignVehicleToProfile(Vehicle* vehicle, const QString& profileId, bool replaceIdentity = false);
    Q_INVOKABLE bool createProfileForVehicle(Vehicle* vehicle, const QString& name);

    QVariantMap findProfileForIdentity(quint64 uid, const QByteArray& uid2) const;

signals:
    void profilesChanged();
    void vehicleProfileStateChanged(Vehicle* vehicle);
    void errorMessageChanged();

private:
    bool _initializeDatabase();
    bool _reloadProfiles();
    bool _writeVehicleObservation(const QString& profileId, Vehicle* vehicle, bool replaceIdentity = false);
    QVariantMap _profileForId(const QString& profileId) const;
    void _setVehicleInfo(Vehicle* vehicle, const QVariantMap& info);
    void _setErrorMessage(const QString& message);
    static QString _uidString(quint64 uid);
    static QString _uid2String(const QByteArray& uid2);

    QString _databasePath;
    QString _errorMessage;
    QVariantList _profiles;
    QHash<Vehicle*, QVariantMap> _vehicleInfo;
};
