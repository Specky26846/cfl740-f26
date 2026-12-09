module CubesatRef {
    @ ADCS Component that handles sending and recieving UDP data 
    active component AdcsUdpManager {

        # One async command/port is required for active components
        # This should be overridden by the developers with a useful command/port
        #async command send_message_tester (msg: string size 40)

        event print_sent_message_to_console(msg: string size 40) \
            severity diagnostic id 1 \
            format "Sending message: {}"

        output port sendUdp: Drv.ByteStreamSend

        output port adcsDataOut: OutToPacketizer  # port to send the data to AdcsManager

        async input port receive_from_other_components: OutToPacketizer     # Used to packetize data for sending out

        event print_received_message(msg: string size 40) \
            severity diagnostic id 2 \
            format "Received message: {}"

        sync input port udpDataIn: Drv.ByteStreamData   # Port to receive the data
        output port bufferReturnOut: Fw.BufferSend      # weird port returning thing that I still don't get

        ###############################################################################
        # Standard AC Ports: Required for Channels, Events, Commands, and Parameters  #
        ###############################################################################
        @ Port for requesting the current time
        time get port timeCaller

        @ Enables command handling
        @ import Fw.Command

        @ Enables event handling
        import Fw.Event

    }
}