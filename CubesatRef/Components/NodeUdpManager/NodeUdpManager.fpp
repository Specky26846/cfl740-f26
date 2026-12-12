module CubesatRef {
    @ Component for F Prime FSW framework.
    active component NodeUdpManager {

        # One async command/port is required for active components
        # This should be overridden by the developers with a useful command/port
        @ TODO
        async input port udp_receive: Drv.ByteStreamData

        # Give the buffer back after parsing
        output port bufferDeallocate: Fw.BufferSend

        event ReceivedU32(value: U32, seq: U16) severity activity high \
            format "Got U32 {} (seq {})"
        
        event RecievedTemp(value: F32, seq: U16) severity activity high \
            format "Got temp {} (sec {})"
        
        event ReceivedBlob(msgType: U8, seq: U16, $size: U32) severity activity low \
            format "Got type {} seq {} size {}"
        
        event BadPacket(reason: string size 40) severity warning high \
            format "Bad packet: {}"
        
        event SequenceGap(expected: U16, got: U16) severity warning low \
            format "Seq gap: expected {} got {}"

        output port nodeTempOut: CubesatRef.NodeSample

        ##############################################################################
        #### Uncomment the following examples to start customizing your component ####
        ##############################################################################

        # @ Example async command
        # async command COMMAND_NAME(param_name: U32)

        # @ Example telemetry counter
        # telemetry ExampleCounter: U64

        # @ Example event
        # event ExampleStateEvent(example_state: Fw.On) severity activity high id 0 format "State set to {}"

        # @ Example port: receiving calls from the rate group
        # sync input port run: Svc.Sched

        # @ Example parameter
        # param PARAMETER_NAME: U32

        ###############################################################################
        # Standard AC Ports: Required for Channels, Events, Commands, and Parameters  #
        ###############################################################################
        @ Port for requesting the current time
        time get port timeCaller

        @ Enables command handling
        @ import Fw.Command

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