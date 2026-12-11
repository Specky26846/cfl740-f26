module fprimecubesat {

  # ----------------------------------------------------------------------
  # Base ID Convention
  # ----------------------------------------------------------------------
  #
  # All Base IDs follow the 8-digit hex format: 0xDSSCCxxx
  #
  # Where:
  #   D   = Deployment digit (1 for this deployment)
  #   SS  = Subtopology digits (00 for main topology, 01-05 for subtopologies)
  #   CC  = Component digits (00, 01, 02, etc.)
  #   xxx = Reserved for internal component items (events, commands, telemetry)
  #

  # ----------------------------------------------------------------------
  # Defaults
  # ----------------------------------------------------------------------

  module Default {
    constant QUEUE_SIZE = 10
    constant STACK_SIZE = 64 * 1024
  }

  # ----------------------------------------------------------------------
  # Active component instances
  # ----------------------------------------------------------------------
  instance gpioDriver: Drv.LinuxGpioDriver base id 0x10015000
  instance gpioDriver2: Drv.LinuxGpioDriver base id 0x10017000
  # led2's pin - placeholder BCM 27, not yet confirmed against real wiring
  instance gpioDriver3: Drv.LinuxGpioDriver base id 0x10018000

  instance led: Managers.Led base id 0x10005000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 95

  instance led2: Managers.Led base id 0x10008000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 95

  instance rateGroup1: Svc.ActiveRateGroup base id 0x10001000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 120

  instance rateGroup2: Svc.ActiveRateGroup base id 0x10002000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 119

  instance rateGroup3: Svc.ActiveRateGroup base id 0x10003000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 118

  instance rateGroup4: Svc.ActiveRateGroup base id 0x10007000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 116

  instance cmdSeq: Svc.CmdSequencer base id 0x10004000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 117

  # Camera
  instance camera: Managers.CameraComponent base id 0x10029000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 30

  # AprilTag processing
  instance aprilTag: Vision.AprilTag base id 0x1002A000 \
    queue size 8 \
    stack size 256 * 1024 \
    priority 30
  
  # ADCS data flow and management
  instance adcsUdpManager: CubesatRef.AdcsUdpManager base id 0x1002B000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 40

  instance adcsManager: Managers.AdcsManager base id 0x1002C000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 40

  instance nodeUdpManager: CubesatRef.NodeUdpManager base id 0x1002D000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 40

  # ----------------------------------------------------------------------
  # Manager component instances (1Hz rate group)
  # ----------------------------------------------------------------------

  instance systemManager: Managers.SystemManager base id 0x10020000 \
    queue size 50 \

  instance tempManager: Managers.TempManager base id 0x10025000 \
    queue size 50 \
    stack size Default.STACK_SIZE \
    priority 90

  # eddy pdu - runs on rateGroup3 (2.5Hz) since rateGroup1 has no free output ports
  instance pduManager: Managers.PduManager base id 0x10026000 \
    queue size 50 \
    stack size Default.STACK_SIZE \
    priority 90

  instance radioManager: Managers.RadioManager base id 0x10027000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 60

  # S-band radio (SX1280 / LAMBDA80)
  instance sbandRadio: Managers.SbandRadioManager base id 0x1002E000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 59

  instance packetBuilder: CubesatRef.PacketBuilder base id 0x10028000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 40

  instance ftuManager: Managers.FtuManager base id 0x1002F000 \
    queue size Default.QUEUE_SIZE \
    stack size Default.STACK_SIZE \
    priority 40

  # ----------------------------------------------------------------------
  # Manager component instances (originally 10Hz rate group)
  #
  # imuManager, navigationManager, and magnetometerManager actually run on
  # rateGroup1 (1Hz) - see connections RateGroups in topology.fpp. They were moved off the 10Hz group because blocking
  # usleep() calls in the mag/gps read handlers were stalling everything
  # else scheduled on that rate group.
  # ----------------------------------------------------------------------

  instance imuManager: Managers.IMUManager base id 0x10022000 \
    queue size 50 \
    stack size Default.STACK_SIZE \
    priority 100

  instance navigationManager: Managers.NavigationManager base id 0x10023000 \
    queue size 50 \
    stack size Default.STACK_SIZE \
    priority 100

  instance magnetometerManager: Managers.MagnetometerManager base id 0x10024000 \
    queue size 50 \
    stack size Default.STACK_SIZE \
    priority 100

  # ----------------------------------------------------------------------
  # Queued component instances
  # ----------------------------------------------------------------------


  # ----------------------------------------------------------------------
  # Passive component instances
  # ----------------------------------------------------------------------

  instance chronoTime: Svc.ChronoTime base id 0x10010000

  instance rateGroupDriver: Svc.RateGroupDriver base id 0x10011000

  instance systemResources: Svc.SystemResources base id 0x10012000

  instance timer: Svc.LinuxTimer base id 0x10013000
  
  instance radioSpi: Drv.LinuxSpiDriver base id 0x10016000
  instance radioResetGpio: Drv.LinuxGpioDriver base id 0x10019000

  # S-band (SX1280 / LAMBDA80) hardware
  instance sbandSpi: Drv.LinuxSpiDriver base id 0x1001A000
  instance sbandResetGpio: Drv.LinuxGpioDriver base id 0x1001B000
  instance sbandBusyGpio: Drv.LinuxGpioDriver base id 0x1001C000

  # FTU cut signal (GPIO19)
  instance ftuGpio: Drv.LinuxGpioDriver base id 0x1001D000

  # Bus driver instances
  instance imuI2cDriver: Drv.LinuxI2cDriver base id 0x10030000
  instance magI2cDriver: Drv.LinuxI2cDriver base id 0x10031000
  instance gpsI2cDriver: Drv.LinuxI2cDriver base id 0x10033000
  instance tempI2cDriver: Drv.LinuxI2cDriver base id 0x10034000
  instance pduI2cDriver: Drv.LinuxI2cDriver base id 0x10035000
  instance udp: Drv.Udp base id 0x10036000 

  instance udpBufferManager: Svc.BufferManager base id 0x10037000 

  instance nodeUdp: Drv.Udp base id 0x10038000
  instance nodeUdpBufferManager: Svc.BufferManager base id 0x10039000 

}
