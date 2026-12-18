#include "ProfileCamera.h"

#include <array>
#include <cmath>
#include <limits>

#include <QtCore/QJsonValue>
#include <QtCore/QStringList>

#include "CameraMetaData.h"
#include "FactMetaData.h"
#include "QGCLoggingCategory.h"

QGC_LOGGING_CATEGORY(ProfileCameraLog, "Vehicle.ProfileCamera")

namespace {

const QMap<QString, FactMetaData*>& metaDataMap()
{
    static const QMap<QString, FactMetaData*> map = FactMetaData::createMapFromJsonFile(QStringLiteral(":/json/ProfileCamera.FactMetaData.json"), nullptr /* metaDataParent */);
    return map;
}

// Index is the Fact value; index 0, unknown, is never saved
const QStringList& choiceJsonValues(bool orientation)
{
    static const QStringList triState{QString(), QStringLiteral("yes"), QStringLiteral("no")};
    static const QStringList orientations{QString(), QStringLiteral("landscape"), QStringLiteral("portrait")};
    return orientation ? orientations : triState;
}

double knownDimension(double value)
{
    return (std::isfinite(value) && (value > 0)) ? value : std::numeric_limits<double>::quiet_NaN();
}

}  // namespace

ProfileCamera::ProfileCamera(const QString& id, QObject* parent)
    : QObject(parent)
    , _cameraId(id)
    , _labelFact(_createFact("Label"))
    , _brandFact(_createFact("Brand"))
    , _modelFact(_createFact("Model"))
    , _cameraTypeFact(_createFact("CameraType"))
    , _catalogNameFact(_createFact("CatalogName"))
    , _sensorWidthFact(_createFact("SensorWidth"))
    , _sensorHeightFact(_createFact("SensorHeight"))
    , _imageWidthFact(_createFact("ImageWidth"))
    , _imageHeightFact(_createFact("ImageHeight"))
    , _focalLengthFact(_createFact("FocalLength"))
    , _minFocalLengthFact(_createFact("MinFocalLength"))
    , _maxFocalLengthFact(_createFact("MaxFocalLength"))
    , _minPhotoIntervalFact(_createFact("MinPhotoInterval"))
    , _photoCaptureFact(_createFact("PhotoCapture"))
    , _distanceTriggerFact(_createFact("DistanceTrigger"))
    , _variableZoomFact(_createFact("VariableZoom"))
    , _orientationFact(_createFact("Orientation"))
    , _orientationFixedFact(_createFact("OrientationFixed"))
{
    for (Fact* const fact : {_labelFact, _modelFact}) {
        (void) connect(fact, &Fact::rawValueChanged, this, &ProfileCamera::displayNameChanged);
    }
}

std::span<const ProfileCamera::Field> ProfileCamera::_fields()
{
    // The JSON keys are those of the equipment document
    static constexpr std::array fields{
        Field{&ProfileCamera::_labelFact, "label", FieldKind::String},
        Field{&ProfileCamera::_brandFact, "make", FieldKind::String},
        Field{&ProfileCamera::_modelFact, "model", FieldKind::String},
        Field{&ProfileCamera::_cameraTypeFact, "cameraType", FieldKind::String},
        Field{&ProfileCamera::_catalogNameFact, "catalogName", FieldKind::String},
        Field{&ProfileCamera::_sensorWidthFact, "sensorWidthMm", FieldKind::Number},
        Field{&ProfileCamera::_sensorHeightFact, "sensorHeightMm", FieldKind::Number},
        Field{&ProfileCamera::_imageWidthFact, "imageWidthPx", FieldKind::Number},
        Field{&ProfileCamera::_imageHeightFact, "imageHeightPx", FieldKind::Number},
        Field{&ProfileCamera::_focalLengthFact, "focalLengthMm", FieldKind::Number},
        Field{&ProfileCamera::_minFocalLengthFact, "minFocalLengthMm", FieldKind::Number},
        Field{&ProfileCamera::_maxFocalLengthFact, "maxFocalLengthMm", FieldKind::Number},
        Field{&ProfileCamera::_minPhotoIntervalFact, "minPhotoIntervalSec", FieldKind::Number},
        Field{&ProfileCamera::_photoCaptureFact, "photoCapture", FieldKind::TriState},
        Field{&ProfileCamera::_distanceTriggerFact, "distanceTrigger", FieldKind::TriState},
        Field{&ProfileCamera::_variableZoomFact, "variableZoom", FieldKind::TriState},
        Field{&ProfileCamera::_orientationFact, "orientation", FieldKind::Orientation},
        Field{&ProfileCamera::_orientationFixedFact, "orientationFixed", FieldKind::TriState},
    };
    return fields;
}

Fact* ProfileCamera::_createFact(const char* name)
{
    FactMetaData* const metaData = metaDataMap().value(QString::fromLatin1(name), nullptr);
    if (!metaData) {
        qCCritical(ProfileCameraLog) << "Internal Error: metadata missing for" << name;
        return new Fact(0, QString::fromLatin1(name), FactMetaData::valueTypeString, this);
    }
    Fact* const fact = new Fact(0, metaData->name(), metaData->type(), this);
    fact->setMetaData(metaData, true /* setDefaultFromMetaData */);
    (void) connect(fact, &Fact::rawValueChanged, this, &ProfileCamera::changed);
    return fact;
}

QString ProfileCamera::displayName() const
{
    for (const Fact* const fact : {_labelFact, _modelFact}) {
        if (!fact->rawValue().toString().isEmpty()) {
            return fact->rawValue().toString();
        }
    }
    return _cameraId;
}

QJsonObject ProfileCamera::toJson() const
{
    QJsonObject json = _loadedJson;
    json[QStringLiteral("id")] = _cameraId;
    for (const Field& field : _fields()) {
        const QVariant value = (this->*field.fact)->rawValue();
        QJsonValue jsonValue;
        switch (field.kind) {
        case FieldKind::String:
            if (!value.toString().isEmpty()) {
                jsonValue = value.toString();
            }
            break;
        case FieldKind::Number:
            if (std::isfinite(value.toDouble())) {
                jsonValue = value.toDouble();
            }
            break;
        case FieldKind::TriState:
        case FieldKind::Orientation: {
            const QStringList& values = choiceJsonValues(field.kind == FieldKind::Orientation);
            const int index = value.toInt();
            if ((index > 0) && (index < values.size())) {
                jsonValue = values[index];
            }
            break;
        }
        }
        const QString key = QString::fromLatin1(field.jsonKey);
        if (!jsonValue.isNull() || _loadedJson.contains(key)) {
            json[key] = jsonValue;
        }
    }
    return json;
}

void ProfileCamera::fromJson(const QJsonObject& json)
{
    _loadedJson = json;
    for (const Field& field : _fields()) {
        Fact* const fact = this->*field.fact;
        const QJsonValue value = json.value(QString::fromLatin1(field.jsonKey));
        switch (field.kind) {
        case FieldKind::String:
            fact->setRawValue(value.toString());
            break;
        case FieldKind::Number:
            fact->setRawValue(value.isDouble() ? value.toDouble() : std::numeric_limits<double>::quiet_NaN());
            break;
        case FieldKind::TriState:
        case FieldKind::Orientation: {
            const QStringList& values = choiceJsonValues(field.kind == FieldKind::Orientation);
            const qsizetype index = value.isString() ? values.indexOf(value.toString()) : -1;
            fact->setRawValue((index > 0) ? static_cast<int>(index) : static_cast<int>(Unknown));
            break;
        }
        }
    }
}

void ProfileCamera::setFromCameraMetaData(const CameraMetaData& camera)
{
    _brandFact->setRawValue(camera.brand);
    _modelFact->setRawValue(camera.model);
    _catalogNameFact->setRawValue(camera.canonicalName);
    _sensorWidthFact->setRawValue(camera.sensorWidth);
    _sensorHeightFact->setRawValue(camera.sensorHeight);
    _imageWidthFact->setRawValue(camera.imageWidth);
    _imageHeightFact->setRawValue(camera.imageHeight);
    _focalLengthFact->setRawValue(camera.focalLength);
    // The catalog uses 0 for a minimum trigger interval it does not specify
    _minPhotoIntervalFact->setRawValue(knownDimension(camera.minTriggerInterval));
    _orientationFact->setRawValue(camera.landscape ? Landscape : Portrait);
    _orientationFixedFact->setRawValue(camera.fixedOrientation ? Yes : No);
}
