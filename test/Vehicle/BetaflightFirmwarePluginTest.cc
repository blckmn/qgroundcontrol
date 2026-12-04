#include "BetaflightFirmwarePluginTest.h"

#include <QtCore/QRegularExpression>
#include <QtTest/QSignalSpy>
#include <QtTest/QTest>

#include "AutoPilotPlugin.h"
#include "BetaflightFirmwarePlugin.h"
#include "Fact.h"
#include "MockLink.h"
#include "MultiVehicleManager.h"
#include "ParameterManager.h"
#include "Vehicle.h"
#include "VehicleComponent.h"

UT_REGISTER_TEST(BetaflightFirmwarePluginTest, TestLabel::Integration, TestLabel::Vehicle)

void BetaflightFirmwarePluginTest::_connectBetaflightVehicle()
{
    QSignalSpy spyVehicle(MultiVehicleManager::instance(), &MultiVehicleManager::activeVehicleChanged);
    QVERIFY2(spyVehicle.isValid(), "Failed to create spy for activeVehicleChanged");

    // Betaflight doesn't serve component metadata, so the general metadata request fails as expected
    ignoreLogMessage("ComponentInformation.RequestMetaDataTypeStateMachine", QtWarningMsg,
                     QRegularExpression(QStringLiteral("failed to load metadata")));
    _mockLink = MockLink::startBetaflightMockLink();
    QVERIFY2(_mockLink, "Failed to start MockLink");
    (void) connect(_mockLink, &QObject::destroyed, this, [this]() { _mockLink = nullptr; });

    QVERIFY2(UnitTest::waitForSignal(spyVehicle, TestTimeout::longMs(), QStringLiteral("activeVehicleChanged")),
             "Timeout waiting for vehicle connection");
    _vehicle = MultiVehicleManager::instance()->activeVehicle();
    QVERIFY2(_vehicle, "Vehicle should not be null after connection");

    QVERIFY_TRUE_WAIT(_vehicle->isInitialConnectComplete(), TestTimeout::longMs());

    mockLink()->clearReceivedMavCommandCounts();
}

void BetaflightFirmwarePluginTest::_flushCommandQueue()
{
    // A tracked no-op behind the commands already queued, so their counts are final once it arrives
    vehicle()->sendMavCommand(vehicle()->defaultComponentId(), MockLink::MAV_CMD_MOCKLINK_ALWAYS_RESULT_ACCEPTED,
                              false /* showError */);
    QVERIFY_TRUE_WAIT(mockLink()->receivedMavCommandCount(MockLink::MAV_CMD_MOCKLINK_ALWAYS_RESULT_ACCEPTED) == 1,
                      TestTimeout::mediumMs());
    mockLink()->clearReceivedMavCommandCounts();
}

void BetaflightFirmwarePluginTest::_setParameter(const QString& name, int value)
{
    ParameterManager* paramMgr = vehicle()->parameterManager();
    QVERIFY(paramMgr->parameterExists(ParameterManager::defaultComponentId, name));
    paramMgr->getParameter(ParameterManager::defaultComponentId, name)->setRawValue(value);
    QVERIFY_TRUE_WAIT(paramMgr->pendingWrites(), TestTimeout::mediumMs());
    QVERIFY_TRUE_WAIT(!paramMgr->pendingWrites(), TestTimeout::mediumMs());
}

void BetaflightFirmwarePluginTest::_pluginSelectedForBetaflight()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    QVERIFY(qobject_cast<BetaflightFirmwarePlugin*>(vehicle()->firmwarePlugin()));
    QCOMPARE(vehicle()->firmwareTypeString(), QStringLiteral("Betaflight"));
}

void BetaflightFirmwarePluginTest::_flightModesUseBetaflightNames()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    const QStringList expected = {
        QStringLiteral("Acro"),     QStringLiteral("Angle"),    QStringLiteral("Horizon"),
        QStringLiteral("Alt Hold"), QStringLiteral("Pos Hold"), QStringLiteral("Autopilot"),
        QStringLiteral("RTL"),      QStringLiteral("Guided"),   QStringLiteral("Land"),
    };
    QTRY_COMPARE_WITH_TIMEOUT(vehicle()->flightModes(), expected, TestTimeout::mediumMs());
    QCOMPARE(vehicle()->flightMode(), QStringLiteral("Angle"));
}

void BetaflightFirmwarePluginTest::_setFlightModeSendsCustomMode()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    vehicle()->setFlightMode(QStringLiteral("Pos Hold"));
    QTRY_COMPARE_WITH_TIMEOUT(vehicle()->flightMode(), QStringLiteral("Pos Hold"), TestTimeout::mediumMs());
    QCOMPARE(mockLink()->receivedMavCommandCount(MAV_CMD_DO_SET_MODE), 1);
}

void BetaflightFirmwarePluginTest::_startMissionArmsThenSendsMissionStart()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    QVERIFY(!vehicle()->armed());
    vehicle()->startMission();

    QVERIFY(vehicle()->armed());
    QVERIFY_TRUE_WAIT(mockLink()->receivedMavCommandCount(MAV_CMD_MISSION_START) == 1, TestTimeout::mediumMs());
    QCOMPARE(mockLink()->receivedMavCommandCount(MAV_CMD_DO_SET_MODE), 0);
}

void BetaflightFirmwarePluginTest::_takeoffArmsThenSendsAmslAltitude()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    QVERIFY_TRUE_WAIT(!qIsNaN(vehicle()->altitudeAMSL()->rawValue().toDouble()), TestTimeout::mediumMs());
    const double altitudeAMSL = vehicle()->altitudeAMSL()->rawValue().toDouble();

    vehicle()->guidedModeTakeoff(10.0);

    QVERIFY(vehicle()->armed());
    QVERIFY_TRUE_WAIT(mockLink()->receivedMavCommandCount(MAV_CMD_NAV_TAKEOFF) == 1, TestTimeout::mediumMs());

    mavlink_message_t message;
    QVERIFY(mockLink()->lastReceivedMavlinkMessage(MAVLINK_MSG_ID_COMMAND_LONG, message));
    mavlink_command_long_t takeoff;
    mavlink_msg_command_long_decode(&message, &takeoff);
    QCOMPARE(takeoff.command, static_cast<uint16_t>(MAV_CMD_NAV_TAKEOFF));
    QCOMPARE_FUZZY(static_cast<double>(takeoff.param7), altitudeAMSL + 10.0, 0.5);
}

void BetaflightFirmwarePluginTest::_parameterMetaDataLoaded()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    ParameterManager* paramMgr = vehicle()->parameterManager();
    Fact* action = paramMgr->getParameter(ParameterManager::defaultComponentId, QStringLiteral("GCS_FS_ACTION"));
    QVERIFY(action->enumStrings().contains(QStringLiteral("AUTO-LAND")));
    Fact* landRate = paramMgr->getParameter(ParameterManager::defaultComponentId, QStringLiteral("AP_LAND_RATE"));
    QCOMPARE(landRate->rawUnits(), QStringLiteral("cm/s"));
}

void BetaflightFirmwarePluginTest::_parameterChangeIsSaved()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    _setParameter(QStringLiteral("AP_LAND_RATE"), 30);
    if (QTest::currentTestFailed()) {
        return;
    }
    QVERIFY_TRUE_WAIT(mockLink()->receivedMavCommandCount(MAV_CMD_PREFLIGHT_STORAGE) == 1, TestTimeout::mediumMs());
}

void BetaflightFirmwarePluginTest::_parameterChangeWhileArmedIsSavedOnDisarm()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    mockLink()->setArmed(true);
    QVERIFY_TRUE_WAIT(vehicle()->armed(), TestTimeout::mediumMs());

    _setParameter(QStringLiteral("AP_LAND_RATE"), 30);
    if (QTest::currentTestFailed()) {
        return;
    }
    _flushCommandQueue();
    QCOMPARE(mockLink()->receivedMavCommandCount(MAV_CMD_PREFLIGHT_STORAGE), 0);

    mockLink()->setArmed(false);
    QVERIFY_TRUE_WAIT(mockLink()->receivedMavCommandCount(MAV_CMD_PREFLIGHT_STORAGE) == 1, TestTimeout::mediumMs());
}

void BetaflightFirmwarePluginTest::_setupHasSafetyPage()
{
    _connectBetaflightVehicle();
    if (QTest::currentTestFailed()) {
        return;
    }

    QStringList names;
    VehicleComponent* safety = nullptr;
    for (const QVariant& componentVariant : vehicle()->autopilotPlugin()->vehicleComponents()) {
        VehicleComponent* const component = componentVariant.value<VehicleComponent*>();
        names += component->name();
        if (component->name() == QStringLiteral("Safety")) {
            safety = component;
        }
    }
    QCOMPARE(names, QStringList({QStringLiteral("Safety"), QStringLiteral("Joystick")}));

    const QList<VehicleSummaryItem> items = safety->summaryItems();
    QCOMPARE(items.count(), 2);
    QCOMPARE(items[0].value, QStringLiteral("OFF"));
    QCOMPARE(items[0].state, VehicleSummaryItem::Muted);
    QCOMPARE(items[1].value, QStringLiteral("DISABLE"));
}
