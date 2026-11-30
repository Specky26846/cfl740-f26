module Managers {

    # every sensor manager follows this same shape: INIT probes real hardware and only
    # falls to FAULT/retry on a genuine i2c error, so behavior on target hardware is the
    # default path, not an opt-in. SIM is reachable only via ENABLE_SIM/DISABLE_SIM commands,
    # for dev builds with no bus wired or for demoing without hardware.
    state machine CameraComponentStateMachine {

        initial enter RUNNING

        signal tick         # rateGroup4 fires this once a minute
        signal success      # last action worked, move forward
        signal fault        # i2c error, transitions to FAULT
        signal disable      # SystemManager says we've landed
        signal enable       # SystemManager says the landing was a false alarm

        action takePhoto          # take a photo with the next camera in the 0-3 rotation
        action doFaultRecovery    # retry the last failed i2c command

        state RUNNING {
            on tick do { takePhoto }  # one camera per tick -> each camera every 4 ticks
            on fault enter FAULT    # any i2c failure goes here
            on disable enter IDLE
        }

        state FAULT {
            on tick do { doFaultRecovery }  # keep retrying each tick until the bus comes back
            on success enter RUNNING
            on disable enter IDLE
        }

        state IDLE {
        on enable enter RUNNING         # no tick handler: ticks are ignored, so no photos
        }

    }

}