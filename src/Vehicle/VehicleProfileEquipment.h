#pragma once

#include <QtCore/QObject>
#include <QtCore/QString>
#include <QtCore/QStringList>
#include <QtCore/QVariantMap>
#include <QtQmlIntegration/QtQmlIntegration>

#include "QmlObjectListModel.h"

class ProfileCamera;

/// The equipment of a vehicle profile while it is edited. Cameras are ProfileCamera objects; the gimbal group is kept
/// as the equipment document holds it.
class VehicleProfileEquipment : public QObject
{
    Q_OBJECT
    QML_ELEMENT

    // clang-format off
    Q_PROPERTY(QmlObjectListModel* cameras          READ cameras          CONSTANT)  ///< ProfileCamera
    Q_PROPERTY(QStringList         knownCameraNames READ knownCameraNames CONSTANT)

    Q_PROPERTY(QString     cameraPresence READ cameraPresence WRITE setCameraPresence NOTIFY cameraPresenceChanged)
    Q_PROPERTY(QVariantMap gimbals        READ gimbals        WRITE setGimbals        NOTIFY gimbalsChanged)
    Q_PROPERTY(bool        dirty          READ dirty                                  NOTIFY dirtyChanged)
    // clang-format on

public:
    explicit VehicleProfileEquipment(QObject* parent = nullptr);

    /// "unknown", "present" or "absent"
    QString cameraPresence() const { return _cameraPresence; }

    void setCameraPresence(const QString& presence);

    QmlObjectListModel* cameras() { return &_cameras; }

    ProfileCamera* camera(int index) const;

    /// The gimbal group of the equipment document: presence and items
    QVariantMap gimbals() const { return _gimbals; }

    void setGimbals(const QVariantMap& gimbals);

    bool dirty() const { return _dirty; }

    /// The canonical names of the cameras QGC knows, in the order applyKnownCamera() takes
    QStringList knownCameraNames() const;

    /// Replaces the edited equipment with an equipment document. A document of another version is empty equipment.
    Q_INVOKABLE void load(const QVariantMap& equipment);

    /// The edited equipment as an equipment document
    Q_INVOKABLE QVariantMap toVariantMap() const;

    /// Why the cameras cannot be saved, or an empty string
    Q_INVOKABLE QString cameraValidationError() const;

    /// Adds an empty camera and marks the cameras present. Returns its index.
    Q_INVOKABLE int addCamera();

    /// Removes a camera, and its gimbal association
    Q_INVOKABLE void removeCamera(int index);

    /// Copies the specifications of known camera @p knownCameraIndex into camera @p cameraIndex
    Q_INVOKABLE void applyKnownCamera(int cameraIndex, int knownCameraIndex);

signals:
    void cameraPresenceChanged();
    void gimbalsChanged();
    void dirtyChanged();

private:
    ProfileCamera* _appendCamera(const QString& id);
    QString _uniqueCameraId() const;
    void _setDirty(bool dirty);

    QString _cameraPresence = QStringLiteral("unknown");
    QmlObjectListModel _cameras;
    QVariantMap _gimbals;
    bool _dirty = false;
};
