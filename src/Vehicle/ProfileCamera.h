#pragma once

#include <span>

#include <QtCore/QJsonObject>
#include <QtCore/QObject>
#include <QtCore/QString>
#include <QtQmlIntegration/QtQmlIntegration>

#include "Fact.h"

class CameraMetaData;

/// A camera installed on the vehicle of a vehicle profile. Every value is a Fact. A number that is not known is NaN,
/// a string that is not known is empty, and a choice that is not known is ProfileCamera::Unknown.
class ProfileCamera : public QObject
{
    Q_OBJECT
    QML_ELEMENT
    QML_UNCREATABLE("Created by VehicleProfileEquipment")

    // clang-format off
    Q_PROPERTY(QString id               READ id               CONSTANT)
    Q_PROPERTY(Fact*   label            READ label            CONSTANT)
    Q_PROPERTY(Fact*   brand            READ brand            CONSTANT)
    Q_PROPERTY(Fact*   model            READ model            CONSTANT)
    Q_PROPERTY(Fact*   cameraType       READ cameraType       CONSTANT)
    Q_PROPERTY(Fact*   catalogName      READ catalogName      CONSTANT)  ///< The known camera the specifications came from
    Q_PROPERTY(Fact*   sensorWidth      READ sensorWidth      CONSTANT)
    Q_PROPERTY(Fact*   sensorHeight     READ sensorHeight     CONSTANT)
    Q_PROPERTY(Fact*   imageWidth       READ imageWidth       CONSTANT)
    Q_PROPERTY(Fact*   imageHeight      READ imageHeight      CONSTANT)
    Q_PROPERTY(Fact*   focalLength      READ focalLength      CONSTANT)
    Q_PROPERTY(Fact*   minFocalLength   READ minFocalLength   CONSTANT)
    Q_PROPERTY(Fact*   maxFocalLength   READ maxFocalLength   CONSTANT)
    Q_PROPERTY(Fact*   minPhotoInterval READ minPhotoInterval CONSTANT)
    Q_PROPERTY(Fact*   photoCapture     READ photoCapture     CONSTANT)  ///< TriState
    Q_PROPERTY(Fact*   distanceTrigger  READ distanceTrigger  CONSTANT)  ///< TriState
    Q_PROPERTY(Fact*   variableZoom     READ variableZoom     CONSTANT)  ///< TriState
    Q_PROPERTY(Fact*   orientation      READ orientation      CONSTANT)  ///< Orientation
    Q_PROPERTY(Fact*   orientationFixed READ orientationFixed CONSTANT)  ///< TriState

    Q_PROPERTY(QString displayName READ displayName NOTIFY displayNameChanged)
    // clang-format on

public:
    explicit ProfileCamera(const QString& id, QObject* parent = nullptr);

    /// Values of the photoCapture, distanceTrigger, variableZoom and orientationFixed Facts
    enum TriState
    {
        Unknown = 0,
        Yes = 1,
        No = 2,
    };

    /// Values of the orientation Fact
    enum Orientation
    {
        OrientationUnknown = 0,
        Landscape = 1,
        Portrait = 2,
    };

    QString id() const { return _cameraId; }

    /// The label, else the model, else the id
    QString displayName() const;

    Fact* label() const { return _labelFact; }

    Fact* brand() const { return _brandFact; }

    Fact* model() const { return _modelFact; }

    Fact* cameraType() const { return _cameraTypeFact; }

    Fact* catalogName() const { return _catalogNameFact; }

    Fact* sensorWidth() const { return _sensorWidthFact; }

    Fact* sensorHeight() const { return _sensorHeightFact; }

    Fact* imageWidth() const { return _imageWidthFact; }

    Fact* imageHeight() const { return _imageHeightFact; }

    Fact* focalLength() const { return _focalLengthFact; }

    Fact* minFocalLength() const { return _minFocalLengthFact; }

    Fact* maxFocalLength() const { return _maxFocalLengthFact; }

    Fact* minPhotoInterval() const { return _minPhotoIntervalFact; }

    Fact* photoCapture() const { return _photoCaptureFact; }

    Fact* distanceTrigger() const { return _distanceTriggerFact; }

    Fact* variableZoom() const { return _variableZoomFact; }

    Fact* orientation() const { return _orientationFact; }

    Fact* orientationFixed() const { return _orientationFixedFact; }

    /// The camera as an item of the equipment document. Unknown values are left out, except that a value the loaded
    /// item had an entry for is null: detection fills in values without an entry, and must not refill a cleared one.
    /// Entries that are not Facts, such as the detection key, are kept as loaded.
    QJsonObject toJson() const;

    /// Sets every value from an item of the equipment document. A value left out or of the wrong type is unknown.
    void fromJson(const QJsonObject& json);

    /// Copies the specifications of a camera QGC knows
    void setFromCameraMetaData(const CameraMetaData& camera);

signals:
    /// A value changed
    void changed();
    void displayNameChanged();

private:
    enum class FieldKind
    {
        String,
        Number,
        TriState,
        Orientation,
    };

    /// How a Fact is stored in the equipment document
    struct Field
    {
        Fact* const ProfileCamera::* fact;
        const char* jsonKey;
        FieldKind kind;
    };

    static std::span<const Field> _fields();

    Fact* _createFact(const char* name);

    const QString _cameraId;
    QJsonObject _loadedJson;
    Fact* const _labelFact;
    Fact* const _brandFact;
    Fact* const _modelFact;
    Fact* const _cameraTypeFact;
    Fact* const _catalogNameFact;
    Fact* const _sensorWidthFact;
    Fact* const _sensorHeightFact;
    Fact* const _imageWidthFact;
    Fact* const _imageHeightFact;
    Fact* const _focalLengthFact;
    Fact* const _minFocalLengthFact;
    Fact* const _maxFocalLengthFact;
    Fact* const _minPhotoIntervalFact;
    Fact* const _photoCaptureFact;
    Fact* const _distanceTriggerFact;
    Fact* const _variableZoomFact;
    Fact* const _orientationFact;
    Fact* const _orientationFixedFact;
};
