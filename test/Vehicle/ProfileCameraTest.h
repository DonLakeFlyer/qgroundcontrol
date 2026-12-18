#pragma once

#include "UnitTest.h"

class ProfileCameraTest : public UnitTest
{
    Q_OBJECT

private slots:
    void _valuesStartUnknown();
    void _jsonRoundTrip();
    void _invalidJsonValuesAreUnknown();
    void _knownCameraFillsSpecifications();
    void _equipmentRoundTrip();
    void _removingCameraClearsGimbalAssociation();
    void _cameraValidation();
};
