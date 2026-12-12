module CubesatRef {
    @ Serializes data into RAP packet: inner TAP/Beacon/DAP, header, 2 Fletcher checksums, and tail
    active component PacketBuilder {

        @ Port for requesting the current time
        time get port timeCaller

        @ Enables command handling
        import Fw.Command

        @ Enables event handling
        import Fw.Event

        @ Enables telemetry channels handling
        import Fw.Channel

        @ Port to return the value of a parameter
        param get port prmGetOut

        @Port to set the value of a parameter
        param set port prmSetOut

        @ Rate Group Tick - build and send one RAP packet per tick
        @ if the queue is full, old sample is dropped
        async input port run: Svc.Sched drop

        @ Sync latest readings from the managers
            @ async so we use the PacketBuilder's own queue (no mutex needed)
            @ note: if queue is ever full, old sample is dropped
        async input port imuIn: Managers.ImuSample drop
        async input port magIn: Managers.MagSample drop
        async input port tempIn: Managers.TempSample drop
        async input port pduIn: Managers.PduSample drop
        async input port gpsIn: Managers.GpsSample drop
        async input port sysIn: Managers.SystemSample drop
        async input port nodeIn: CubesatRef.NodeSample drop

        @ Output port to send the RAP packet to the radio
        output port rapOut: Fw.Com

        @ Heartbeat to SystemManager, sent once per beacon built - SystemManager reboots if it stops
        output port heartbeatOut: Managers.ComponentHealth

        @ Output port for RAP packets sent on command over S-band
        output port sbandOut: Fw.Com

        @ Build one beacon from the latest readings and send it once over S-band (sbandOut)
        async command SEND_SBAND_BEACON

        @ A beacon was handed to the S-band radio
        event SbandBeaconSent(numBytes: U32) \
            severity activity high \
            format "Beacon ({} bytes) sent to S-band radio"

        @ SEND_SBAND_BEACON was sent but nothing is connected to sbandOut
        event SbandNotConnected \
            severity warning low \
            format "SEND_SBAND_BEACON: sbandOut is not connected"

        @ test watchdog by simulating a hang in PacketBuilder
        async command testWatchdogHang

        @ Receive the latest AprilTag pose
        async input port poseIn: Managers.PoseSample drop

        @ Receive the latest ADCS data
        async input port adcsIn: Managers.AdcsSample drop

    }
}