#include "BetaflightFirmwarePlugin.h"

#include <QtCore/QString>

#include "AppMessages.h"
#include "BetaflightAutoPilotPlugin.h"
#include "BetaflightParameterMetaData.h"
#include "MAVLinkLib.h"
#include "ParameterManager.h"
#include "QGCLoggingCategory.h"
#include "Vehicle.h"

QGC_LOGGING_CATEGORY(BetaflightFirmwarePluginLog, "FirmwarePlugin.BetaflightFirmwarePlugin")

namespace {

struct BetaflightModeName
{
    BetaflightCustomMode mode;
    const char* name;
};

// StandardModes renames modes that map to a standard mode (Pos Hold becomes "Position", and RTL and Failsafe both
// become "Safe Recovery"), so the names the flight controller and the Betaflight App use are restored by custom_mode.
constexpr BetaflightModeName kBetaflightModeNames[] = {
    {BetaflightCustomMode::Acro, "Acro"},        {BetaflightCustomMode::Angle, "Angle"},
    {BetaflightCustomMode::Horizon, "Horizon"},  {BetaflightCustomMode::AltHold, "Alt Hold"},
    {BetaflightCustomMode::PosHold, "Pos Hold"}, {BetaflightCustomMode::Autopilot, "Autopilot"},
    {BetaflightCustomMode::Rtl, "RTL"},          {BetaflightCustomMode::Failsafe, "Failsafe"},
    {BetaflightCustomMode::Guided, "Guided"},    {BetaflightCustomMode::Takeoff, "Takeoff"},
    {BetaflightCustomMode::Land, "Land"},
};

constexpr float kBetaflightSpeedTypeGroundspeed = 1.0f;

}  // namespace

BetaflightFirmwarePlugin::BetaflightFirmwarePlugin(QObject* parent)
    : FirmwarePlugin(parent)
{
    // Names are known before AVAILABLE_MODES arrives, so HEARTBEAT modes show by name from the first one
    FlightModeCustomModeMap modeNames;
    for (const BetaflightModeName& entry : kBetaflightModeNames) {
        modeNames[static_cast<uint32_t>(entry.mode)] = QString::fromLatin1(entry.name);
    }
    _setModeEnumToModeStringMapping(modeNames);
}

AutoPilotPlugin* BetaflightFirmwarePlugin::autopilotPlugin(Vehicle* vehicle) const
{
    return new BetaflightAutoPilotPlugin(vehicle, vehicle);
}

void BetaflightFirmwarePlugin::initializeVehicle(Vehicle* vehicle)
{
    vehicle->setFirmwarePluginInstanceData(new BetaflightFirmwarePluginInstanceData(vehicle));
}

bool BetaflightFirmwarePlugin::isCapable(const Vehicle* vehicle, FirmwareCapabilities capabilities) const
{
    int available = SetFlightModeCapability | PauseVehicleCapability | GuidedModeCapability;
    if (vehicle->multiRotor()) {
        available |= OrbitModeCapability | TakeoffVehicleCapability | GuidedTakeoffCapability;
    }
    return (capabilities & available) == capabilities;
}

QString BetaflightFirmwarePlugin::_modeName(BetaflightCustomMode mode) const
{
    return _modeEnumToString.value(static_cast<uint32_t>(mode));
}

QStringList BetaflightFirmwarePlugin::flightModes(Vehicle* /*vehicle*/) const
{
    QStringList flightModesList;
    for (const FirmwareFlightMode& mode : _flightModeList) {
        if (mode.canBeSet) {
            flightModesList += mode.mode_name;
        }
    }
    return flightModesList;
}

bool BetaflightFirmwarePlugin::setFlightMode(const QString& flightMode, uint8_t* base_mode, uint32_t* custom_mode) const
{
    for (auto it = _modeEnumToString.cbegin(); it != _modeEnumToString.cend(); ++it) {
        if (flightMode.compare(it.value(), Qt::CaseInsensitive) == 0) {
            *base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
            *custom_mode = it.key();
            return true;
        }
    }

    qCWarning(BetaflightFirmwarePluginLog) << "Unknown flight mode" << flightMode;
    return false;
}

void BetaflightFirmwarePlugin::updateAvailableFlightModes(FlightModeList& flightModeList)
{
    for (FirmwareFlightMode& mode : flightModeList) {
        for (const BetaflightModeName& entry : kBetaflightModeNames) {
            if (mode.custom_mode == static_cast<uint32_t>(entry.mode)) {
                mode.mode_name = QString::fromLatin1(entry.name);
                break;
            }
        }
    }
    _updateFlightModeList(flightModeList);
}

bool BetaflightFirmwarePlugin::isGuidedMode(const Vehicle* vehicle) const
{
    const QString flightMode = vehicle->flightMode();
    return (flightMode == _modeName(BetaflightCustomMode::Guided)) ||
           (flightMode == _modeName(BetaflightCustomMode::Takeoff)) ||
           (flightMode == _modeName(BetaflightCustomMode::Land));
}

void BetaflightFirmwarePlugin::setGuidedMode(Vehicle* vehicle, bool guidedMode) const
{
    if (guidedMode) {
        _setFlightModeAndValidate(vehicle, gotoFlightMode());
    } else {
        pauseVehicle(vehicle);
    }
}

void BetaflightFirmwarePlugin::pauseVehicle(Vehicle* vehicle) const
{
    vehicle->sendMavCommand(vehicle->defaultComponentId(), MAV_CMD_DO_PAUSE_CONTINUE, true /* showError */,
                            0.0f);  // 0: hold at the current position
}

void BetaflightFirmwarePlugin::guidedModeRTL(Vehicle* vehicle, bool /*smartRTL*/) const
{
    _setFlightModeAndValidate(vehicle, rtlFlightMode());
}

void BetaflightFirmwarePlugin::guidedModeLand(Vehicle* vehicle) const
{
    _setFlightModeAndValidate(vehicle, landFlightMode());
}

void BetaflightFirmwarePlugin::guidedModeTakeoff(Vehicle* vehicle, double takeoffAltRel) const
{
    const double vehicleAltitudeAMSL = vehicle->altitudeAMSL()->rawValue().toDouble();
    if (qIsNaN(vehicleAltitudeAMSL)) {
        QGC::showAppMessage(tr("Unable to takeoff, vehicle position not known."));
        return;
    }

    // Betaflight takes off only once armed, in the mode it is in
    if (!vehicle->armed() && !_armVehicleAndValidate(vehicle)) {
        QGC::showAppMessage(tr("Unable to takeoff: Vehicle rejected arming."));
        return;
    }

    vehicle->sendMavCommand(vehicle->defaultComponentId(), MAV_CMD_NAV_TAKEOFF, true /* showError */,
                            NAN,                                                       // pitch
                            NAN,                                                       // unused
                            0.0f,                                                      // takeoff flags
                            NAN, NAN, NAN,                                             // yaw, latitude, longitude
                            static_cast<float>(vehicleAltitudeAMSL + takeoffAltRel));  // AMSL altitude
}

void BetaflightFirmwarePlugin::_sendReposition(Vehicle* vehicle, double latitude, double longitude, float amslAltitude)
{
    if (vehicle->capabilityBits() & MAV_PROTOCOL_CAPABILITY_COMMAND_INT) {
        vehicle->sendMavCommandInt(vehicle->defaultComponentId(), MAV_CMD_DO_REPOSITION, MAV_FRAME_GLOBAL,
                                   true /* showError */,
                                   -1.0f,  // speed: no change
                                   MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0.0f, NAN, latitude, longitude, amslAltitude);
    } else {
        vehicle->sendMavCommand(vehicle->defaultComponentId(), MAV_CMD_DO_REPOSITION, true /* showError */,
                                -1.0f,  // speed: no change
                                MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0.0f, NAN, static_cast<float>(latitude),
                                static_cast<float>(longitude), amslAltitude);
    }
}

bool BetaflightFirmwarePlugin::guidedModeGotoLocation(Vehicle* vehicle, const QGeoCoordinate& gotoCoord,
                                                      double /*forwardFlightLoiterRadius*/) const
{
    const double vehicleAltitudeAMSL = vehicle->altitudeAMSL()->rawValue().toDouble();
    if (qIsNaN(vehicleAltitudeAMSL)) {
        QGC::showAppMessage(tr("Unable to go to location, vehicle position not known."));
        return false;
    }

    _sendReposition(vehicle, gotoCoord.latitude(), gotoCoord.longitude(), static_cast<float>(vehicleAltitudeAMSL));
    return true;
}

void BetaflightFirmwarePlugin::guidedModeChangeAltitude(Vehicle* vehicle, double altitudeChange, bool /*pauseVehicle*/)
{
    const double vehicleAltitudeAMSL = vehicle->altitudeAMSL()->rawValue().toDouble();
    const QGeoCoordinate coordinate = vehicle->coordinate();
    if (qIsNaN(vehicleAltitudeAMSL) || !coordinate.isValid()) {
        QGC::showAppMessage(tr("Unable to change altitude, vehicle position not known."));
        return;
    }

    // A reposition to where the vehicle is holds it there at the new altitude
    _sendReposition(vehicle, coordinate.latitude(), coordinate.longitude(),
                    static_cast<float>(vehicleAltitudeAMSL + altitudeChange));
}

void BetaflightFirmwarePlugin::guidedModeChangeGroundSpeedMetersSecond(Vehicle* vehicle, double groundspeed) const
{
    vehicle->sendMavCommand(vehicle->defaultComponentId(), MAV_CMD_DO_CHANGE_SPEED, true /* showError */,
                            kBetaflightSpeedTypeGroundspeed, static_cast<float>(groundspeed),
                            -1.0f);  // throttle: no change
}

void BetaflightFirmwarePlugin::startMission(Vehicle* vehicle) const
{
    // Betaflight starts a mission from the ground only once armed: MISSION_START then takes off on its first item
    if (!vehicle->armed() && !_armVehicleAndValidate(vehicle)) {
        QGC::showAppMessage(tr("Unable to start mission: Vehicle rejected arming."));
        return;
    }

    vehicle->sendMavCommand(vehicle->defaultComponentId(), MAV_CMD_MISSION_START, true /* showError */,
                            0.0f,   // first item
                            0.0f);  // last item: run to the end
}

double BetaflightFirmwarePlugin::maximumHorizontalSpeedMultirotorMetersSecond(Vehicle* vehicle) const
{
    static const QString maxVelocityParam = QStringLiteral("AP_MAX_VEL");
    ParameterManager* paramMgr = vehicle->parameterManager();
    if (!paramMgr->parameterExists(ParameterManager::defaultComponentId, maxVelocityParam)) {
        return FirmwarePlugin::maximumHorizontalSpeedMultirotorMetersSecond(vehicle);
    }
    // AP_MAX_VEL is cm/s
    return paramMgr->getParameter(ParameterManager::defaultComponentId, maxVelocityParam)->rawValue().toDouble() /
           100.0;
}

bool BetaflightFirmwarePlugin::mulirotorSpeedLimitsAvailable(Vehicle* vehicle) const
{
    return vehicle->parameterManager()->parameterExists(ParameterManager::defaultComponentId,
                                                        QStringLiteral("AP_MAX_VEL"));
}

QList<MAV_CMD> BetaflightFirmwarePlugin::supportedMissionCommands(
    QGCMAVLinkTypes::VehicleClass_t /*vehicleClass*/) const
{
    return {
        MAV_CMD_NAV_WAYPOINT,    MAV_CMD_NAV_LOITER_UNLIM,  MAV_CMD_NAV_LOITER_TURNS,
        MAV_CMD_NAV_LOITER_TIME, MAV_CMD_NAV_LOITER_TO_ALT, MAV_CMD_NAV_RETURN_TO_LAUNCH,
        MAV_CMD_NAV_LAND,        MAV_CMD_NAV_TAKEOFF,       MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT,
        MAV_CMD_NAV_DELAY,       MAV_CMD_NAV_SET_YAW_SPEED,
    };
}

QString BetaflightFirmwarePlugin::_internalParameterMetaDataFile(const Vehicle* /*vehicle*/) const
{
    return QStringLiteral(":/FirmwarePlugin/Betaflight/BetaflightParameterFactMetaData.json");
}

ParameterMetaData* BetaflightFirmwarePlugin::_createParameterMetaData()
{
    return new BetaflightParameterMetaData(this);
}

/*===========================================================================*/

BetaflightFirmwarePluginInstanceData::BetaflightFirmwarePluginInstanceData(Vehicle* vehicle)
    : FirmwarePluginInstanceData(vehicle)
    , _vehicle(vehicle)
{
    (void) connect(vehicle->parameterManager(), &ParameterManager::pendingWritesChanged, this,
                   &BetaflightFirmwarePluginInstanceData::_pendingWritesChanged);
    (void) connect(vehicle, &Vehicle::armedChanged, this, &BetaflightFirmwarePluginInstanceData::_armedChanged);
}

void BetaflightFirmwarePluginInstanceData::_pendingWritesChanged(bool pendingWrites)
{
    if (pendingWrites) {
        return;
    }
    if (_vehicle->armed()) {
        _saveWhenDisarmed = true;
    } else {
        _save();
    }
}

void BetaflightFirmwarePluginInstanceData::_armedChanged(bool armed)
{
    if (!armed && _saveWhenDisarmed) {
        _save();
    }
}

void BetaflightFirmwarePluginInstanceData::_save()
{
    _saveWhenDisarmed = false;
    qCDebug(BetaflightFirmwarePluginLog) << "Saving parameters to the flight controller";
    _vehicle->sendMavCommand(_vehicle->defaultComponentId(), MAV_CMD_PREFLIGHT_STORAGE, true /* showError */,
                             1.0f);  // 1: write parameters to persistent storage
}
