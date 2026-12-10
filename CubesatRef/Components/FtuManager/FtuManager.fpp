module Managers {
    @ Component for Loonatec FTU
    active component FtuManager {

        # One async command/port is required for active components
        # This should be overridden by the developers with a useful command/port
        @ TODO
        async command FTU_CUT (
            cut: Fw.On
        )

        ##############################################################################
        #### Uncomment the following examples to start customizing your component ####
        ##############################################################################

        # gpio output to drive the led
        output port gpioSet: Drv.GpioWrite

        event FtuCutSignalSent \
            severity activity high \
            format "FTU cut signal sent to GPIO"

        event FtuGpioWriteFailed(status: Drv.GpioStatus) \
            severity warning high \
            format "FTU GPIO write failed: {}"

        event FtuGpioNotConnected \
            severity warning high \
            format "FTU gpioSet port is not connected"

        @ Current FTU cut state
        telemetry FtuState: Fw.On

        ###############################################################################
        # Standard AC Ports: Required for Channels, Events, Commands, and Parameters  #
        ###############################################################################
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