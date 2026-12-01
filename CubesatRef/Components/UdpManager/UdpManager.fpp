module CubesatRef {
    @ ADCS Component that handles sending and recieving UDP data 
    active component UdpManager {

        # One async command/port is required for active components
        # This should be overridden by the developers with a useful command/port
        @ TODO
        #async command send_message_tester (msg: string size 40)

        event print_sent_message_to_console(msg: string size 40) severity activity high id 1 \
            format "Sending message: {}"

        output port sendUdp: Drv.ByteStreamSend

        async input port receive_from_other_components: OutToPacketizer     # Used to packetize data for sending out

        event print_received_message(msg: string size 40) severity activity high id 2 \
            format "Received message: {}"

        sync input port udpDataIn: Drv.ByteStreamData   # Port to receive the data
        output port bufferReturnOut: Fw.BufferSend      # weird port returning thing that I still don't get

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
        import Fw.Command

        @ Enables event handling
        import Fw.Event

    }
}