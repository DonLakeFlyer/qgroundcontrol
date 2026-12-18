#include "VehicleProfileEquipment.h"

#include <cmath>

#include <QtCore/QJsonObject>
#include <QtCore/QVariantList>

#include "CameraMetaData.h"
#include "ProfileCamera.h"
#include "QGCCameraManager.h"

namespace {

QVariantMap emptyGroup()
{
    return {{QStringLiteral("presence"), QStringLiteral("unknown")}, {QStringLiteral("items"), QVariantList{}}};
}

}  // namespace

VehicleProfileEquipment::VehicleProfileEquipment(QObject* parent)
    : QObject(parent)
    , _gimbals(emptyGroup())
{}

void VehicleProfileEquipment::setCameraPresence(const QString& presence)
{
    if (_cameraPresence != presence) {
        _cameraPresence = presence;
        emit cameraPresenceChanged();
        _setDirty(true);
    }
}

ProfileCamera* VehicleProfileEquipment::camera(int index) const
{
    if ((index < 0) || (index >= _cameras.count())) {
        return nullptr;
    }
    return _cameras.value<ProfileCamera*>(index);
}

void VehicleProfileEquipment::setGimbals(const QVariantMap& gimbals)
{
    if (_gimbals != gimbals) {
        _gimbals = gimbals;
        emit gimbalsChanged();
        _setDirty(true);
    }
}

QStringList VehicleProfileEquipment::knownCameraNames() const
{
    QStringList names;
    for (const QVariant& camera : QGCCameraManager::cameraList()) {
        if (const CameraMetaData* const metaData = camera.value<CameraMetaData*>()) {
            names.append(metaData->canonicalName);
        }
    }
    return names;
}

void VehicleProfileEquipment::load(const QVariantMap& equipment)
{
    _cameras.clearAndDeleteContents();

    const bool supported = equipment.value(QStringLiteral("version")).toInt() == 1;
    const QVariantMap cameras = supported ? equipment.value(QStringLiteral("cameras")).toMap() : emptyGroup();
    _cameraPresence = cameras.value(QStringLiteral("presence"), QStringLiteral("unknown")).toString();
    for (const QVariant& item : cameras.value(QStringLiteral("items")).toList()) {
        const QJsonObject json = QJsonObject::fromVariantMap(item.toMap());
        ProfileCamera* const camera = _appendCamera(json.value(QStringLiteral("id")).toString());
        camera->fromJson(json);
    }
    _gimbals = supported ? equipment.value(QStringLiteral("gimbals")).toMap() : emptyGroup();

    emit cameraPresenceChanged();
    emit gimbalsChanged();
    _setDirty(false);
}

QVariantMap VehicleProfileEquipment::toVariantMap() const
{
    QVariantList cameras;
    for (int i = 0; i < _cameras.count(); ++i) {
        cameras.append(camera(i)->toJson().toVariantMap());
    }
    return {
        {QStringLiteral("version"), 1},
        {QStringLiteral("cameras"), QVariantMap{{QStringLiteral("presence"), _cameraPresence}, {QStringLiteral("items"), cameras}}},
        {QStringLiteral("gimbals"), _gimbals},
    };
}

QString VehicleProfileEquipment::cameraValidationError() const
{
    for (int i = 0; i < _cameras.count(); ++i) {
        const ProfileCamera* const profileCamera = camera(i);
        for (const Fact* const fact : {profileCamera->imageWidth(), profileCamera->imageHeight()}) {
            const double pixels = fact->rawValue().toDouble();
            if (std::isfinite(pixels) && (pixels != std::round(pixels))) {
                return tr("Image dimensions must be whole pixels.");
            }
        }
        // A comparison with an unknown (NaN) focal length is false
        if (profileCamera->minFocalLength()->rawValue().toDouble() > profileCamera->maxFocalLength()->rawValue().toDouble()) {
            return tr("Minimum focal length cannot exceed maximum focal length.");
        }
    }
    return QString();
}

int VehicleProfileEquipment::addCamera()
{
    (void) _appendCamera(_uniqueCameraId());
    setCameraPresence(QStringLiteral("present"));
    _setDirty(true);
    return _cameras.count() - 1;
}

void VehicleProfileEquipment::removeCamera(int index)
{
    ProfileCamera* const removed = camera(index);
    if (!removed) {
        return;
    }

    QVariantList gimbals = _gimbals.value(QStringLiteral("items")).toList();
    for (QVariant& gimbal : gimbals) {
        QVariantMap item = gimbal.toMap();
        if (item.contains(QStringLiteral("cameraIds"))) {
            QVariantList cameraIds = item.value(QStringLiteral("cameraIds")).toList();
            cameraIds.removeAll(QVariant(removed->id()));
            item.insert(QStringLiteral("cameraIds"), cameraIds);
            gimbal = item;
        }
    }
    QVariantMap gimbalGroup = _gimbals;
    gimbalGroup.insert(QStringLiteral("items"), gimbals);
    setGimbals(gimbalGroup);

    (void) _cameras.removeAt(index);
    removed->deleteLater();
    _setDirty(true);
}

void VehicleProfileEquipment::applyKnownCamera(int cameraIndex, int knownCameraIndex)
{
    ProfileCamera* const profileCamera = camera(cameraIndex);
    const QVariantList& knownCameras = QGCCameraManager::cameraList();
    if (!profileCamera || (knownCameraIndex < 0) || (knownCameraIndex >= knownCameras.count())) {
        return;
    }
    if (const CameraMetaData* const metaData = knownCameras[knownCameraIndex].value<CameraMetaData*>()) {
        profileCamera->setFromCameraMetaData(*metaData);
    }
}

ProfileCamera* VehicleProfileEquipment::_appendCamera(const QString& id)
{
    ProfileCamera* const camera = new ProfileCamera(id, this);
    (void) connect(camera, &ProfileCamera::changed, this, [this]() { _setDirty(true); });
    _cameras.append(camera);
    return camera;
}

QString VehicleProfileEquipment::_uniqueCameraId() const
{
    for (int number = 1;; ++number) {
        const QString id = QStringLiteral("camera-%1").arg(number);
        bool used = false;
        for (int i = 0; i < _cameras.count(); ++i) {
            used = used || (camera(i)->id() == id);
        }
        if (!used) {
            return id;
        }
    }
}

void VehicleProfileEquipment::_setDirty(bool dirty)
{
    if (_dirty != dirty) {
        _dirty = dirty;
        emit dirtyChanged();
    }
}
