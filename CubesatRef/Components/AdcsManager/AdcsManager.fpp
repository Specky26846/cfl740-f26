module Managers {
    @ Manages Attitude Determination data
    active component AdcsManager {

        # One async command/port is required for active components
        # This should be overridden by the developers with a useful command/port
        @ TODO
        async command pullData opcode 0

        ##############################################################################
        # Telemetry
        ##############################################################################

        # four floating point numbers for quaternion - this is first 4 numbers in numpy array
        telemetry quatScalar: F32
        telemetry quatX: F32
        telemetry quatY: F32
        telemetry quatZ: F32

        # three floating point numbers for sun vector - last 3 numbers in numpy array
        telemetry sunVectorX: F32
        telemetry sunVectorY: F32
        telemetry sunVectorZ: F32

        event AdcsDataPulled(quatScalar: F32, quatX: F32, quatY: F32, quatZ: F32, sunVectorX: F32, sunVectorY: F32, sunVectorZ: F32) \
            severity diagnostic \
            format "ADCS data pulled: Quaternion: [{f}, {f}, {f}, {f}], Sun Vector: [{f}, {f}, {f}]"

        ###############################################################################
        # Standard AC Ports: Required for Channels, Events, Commands, and Parameters  #
        ###############################################################################
        
        async input port dataIn: CubesatRef.OutToPacketizer  # Port to receive the data from UdpManger
        
        async input port magIn: Managers.MagSample  # Port to receive the magnetometer data

        async input port imuIn: Managers.ImuSample  # Port to receive the IMU data

        async input port gpsIn: Managers.GpsSample  # Port to receive the GPS data
        
        output port dataOut: CubesatRef.OutToPacketizer  # Port to send the data to UdpManger

        output port adcsSample: Managers.AdcsSample  # quaternion + sun vector to PacketBuilder
        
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

    }
}