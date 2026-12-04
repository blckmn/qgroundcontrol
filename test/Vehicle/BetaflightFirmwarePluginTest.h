#pragma once

#include "BaseClasses/VehicleTestManualConnect.h"

/// Verifies BetaflightFirmwarePlugin against a Betaflight MockLink: plugin selection, flight mode names and
/// switching, Start Mission and takeoff arming first, parameter metadata and saving parameter changes.
class BetaflightFirmwarePluginTest : public VehicleTestManualConnect
{
    Q_OBJECT

private slots:
    void _pluginSelectedForBetaflight();
    void _flightModesUseBetaflightNames();
    void _setFlightModeSendsCustomMode();
    void _startMissionArmsThenSendsMissionStart();
    void _takeoffArmsThenSendsAmslAltitude();
    void _parameterMetaDataLoaded();
    void _parameterChangeIsSaved();
    void _parameterChangeWhileArmedIsSavedOnDisarm();
    void _setupHasSafetyPage();

private:
    void _connectBetaflightVehicle();
    void _flushCommandQueue();
    void _setParameter(const QString& name, int value);
};
