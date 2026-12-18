#pragma once

#include "UnitTest.h"

class VehicleProfileManagerTest : public UnitTest
{
    Q_OBJECT

private slots:
    void _identityMatching();
    void _profilesPersist();
    void _unmatchedVehicleGetsProfile();
    void _profileCanBeRenamed();
    void _equipmentPersistsOffline();
    void _newerSchemaIsRejected();
    void _unitTestRunUsesTemporaryDatabase();
    void _invalidEquipmentIsRejected_data();
    void _invalidEquipmentIsRejected();

private:
    static bool _insertProfile(const QString& databasePath, const QString& id, const QString& name, const QString& uid, const QString& uid2, quint32 systemId);
};
