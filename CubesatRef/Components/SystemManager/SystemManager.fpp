module Managers {

    # monitors health of all sensor components, manages system state (nominal/degraded/reboot)
    queued component SystemManager {

        state machine instance systemMgrSm: SystemManagerStateMachine

        # rate group tick
        sync input port run: Svc.Sched

        # async so health signals go on SystemManager's queue and return immediately
        # - avoids blocking the sensor component's thread while SystemManager processes the fault
        async input port tempHealth: Managers.ComponentHealth
        async input port gpsHealth: Managers.ComponentHealth
        async input port magHealth: Managers.ComponentHealth
        async input port imuHealth: Managers.ComponentHealth

        # heartbeat from PacketBuilder, one per beacon built - watchdog reboots if it stops
        async input port packetHeartbeat: Managers.ComponentHealth

        # imu readings for landing detection
        async input port imuData: Managers.ImuSample

        # gpio for status led
        output port statusLedSet: Drv.GpioWrite

        # tells the camera to stop on the ground and resume if the landing was a false alarm
        output port cameraEnable: Managers.CameraEnable

        @ output for for system telem to PacketBuilder
        output port systemSample: Managers.SystemSample

        # commands
        async command REPORT_STATUS opcode 0
        async command INJECT_COMPONENT_FAULT opcode 1
        async command CLEAR_FAULT opcode 2
        async command ESCALATE opcode 3
        async command CLEAR_TEMP_FAULT opcode 4
        async command CLEAR_GPS_FAULT opcode 5
        async command CLEAR_MAG_FAULT opcode 6
        async command CLEAR_IMU_FAULT opcode 7
        async command ARM_FLIGHT opcode 8
        async command DISARM_FLIGHT opcode 9
        async command SET_LANDED opcode 10
        async command CLEAR_LANDED opcode 11

        # events
        event HealthCheckComplete \
            severity diagnostic \
            format "Health check completed"

        event EnteredDegraded(
            faultCount: U32
        ) severity warning high \
          format "System degraded - component fault detected (total faults: {})"

        event EscalatedToReboot \
            severity warning high \
            format "Fault persisted - escalating to REBOOT"

        event ComponentFaultDetected(
            faultCount: U32
        ) severity warning high \
          format "Component fault detected - entering REBOOT mode (total faults: {})"

        event LandingDetected(
            uptimeSeconds: U64
        ) severity activity high \
          format "IMU stationary - landing detected at uptime {} s"

        event LandingCancelled(
            uptimeSeconds: U64
        ) severity activity high \
          format "IMU moving - landing cancelled at uptime {} s"

        event RebootComplete \
            severity activity high \
            format "Reboot complete: returned to NOMINAL"

        event SystemRebooting \
            severity warning high \
            format "System rebooting"

        event RebootFailed \
            severity activity high \
            format "Reboot failed: system remains in degraded state"

        event HeartbeatLost(
            seconds: U32
        ) severity warning high \
          format "No beacon built for {} s - watchdog rebooting"

        event FlightArmed \
            severity activity high \
            format "Flight armed"

        event FlightDisarmed \
            severity activity high \
            format "Flight disarmed"

        # telemetry SystemState: 0=nominal, 1=degraded, 2=reboot, 3=landed
        telemetry SystemState: U32
        telemetry CpuUsage: F32
        telemetry MemUsage: F32
        telemetry SystemUptime: U64
        telemetry TotalComponentFaults: U32
        telemetry DegradedTicks: U32
        telemetry SecondsSinceHeartbeat: U32

        # standard fprime ports
        time get port timeCaller
        command reg port cmdRegOut
        command recv port cmdIn
        command resp port cmdResponseOut
        text event port logTextOut
        event port logOut
        telemetry port tlmOut
        param get port prmGetOut
        param set port prmSetOut

    }

}
