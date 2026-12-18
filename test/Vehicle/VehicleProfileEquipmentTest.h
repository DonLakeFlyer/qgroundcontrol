#pragma once

#include "BaseClasses/VehicleTestManualConnect.h"

class VehicleProfileEquipmentTest : public VehicleTestManualConnect
{
    Q_OBJECT

private slots:
    void cleanup() override;
    void _detectedEquipmentIsRecorded();
    void _notInstalledIsRespected();
    void _simulatedCameraIsNotRecorded();

private:
    /// Connects a PX4 MockLink vehicle and, with equipment, waits until its camera and gimbal are discovered
    Vehicle* _connectVehicle(MAV_TYPE vehicleType, bool withEquipment);
    void _disconnectVehicle();
    static QVariantMap _equipment(const QString& profileId);
};
