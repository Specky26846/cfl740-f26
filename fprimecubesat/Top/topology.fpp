module fprimecubesat {

  # ----------------------------------------------------------------------
  # Symbolic constants for port numbers
  # ----------------------------------------------------------------------

  enum Ports_RateGroups {
    rateGroup1
    rateGroup2
    rateGroup3
    rateGroup4
  }

  deployment topology fprimecubesat {

  # ----------------------------------------------------------------------
  # Subtopology imports
  # ----------------------------------------------------------------------
    import CdhCore.Subtopology
    import ComCcsds.FramingSubtopology
    import DataProducts.Subtopology
    import FileHandling.Subtopology

  # ----------------------------------------------------------------------
  # Instances used in the topology
  # ----------------------------------------------------------------------
    instance led
    instance led2
    instance gpioDriver
    instance gpioDriver2
    instance gpioDriver3
    instance chronoTime
    instance rateGroup1
    instance rateGroup2
    instance rateGroup3
    instance rateGroup4
    instance rateGroupDriver
    instance systemResources
    instance timer

    instance cmdSeq
    instance camera
    instance aprilTag

    instance radioResetGpio
    instance sbandResetGpio
    instance sbandBusyGpio
    instance ftuGpio

    # Manager instances
    instance systemManager
    instance imuManager
    instance navigationManager
    instance magnetometerManager
    instance tempManager
    instance pduManager
    instance radioManager
    instance sbandRadio
    instance packetBuilder
    instance adcsUdpManager
    instance adcsManager
    instance ftuManager

    # Bus driver instances
    instance imuI2cDriver
    instance magI2cDriver
    instance gpsI2cDriver
    instance tempI2cDriver
    instance pduI2cDriver
    instance radioSpi
    instance sbandSpi
    instance udp
    instance udpBufferManager

    instance nodeUdpManager
    instance nodeUdp
    instance nodeUdpBufferManager

  # ----------------------------------------------------------------------
  # Pattern graph specifiers
  # ----------------------------------------------------------------------

    command connections instance CdhCore.cmdDisp
    event connections instance CdhCore.events
    telemetry connections instance CdhCore.tlmSend
    text event connections instance CdhCore.textLogger
    health connections instance CdhCore.$health
    param connections instance FileHandling.prmDb
    time connections instance chronoTime

  # ----------------------------------------------------------------------
  # Telemetry packets (only used when TlmPacketizer is used)
  # ----------------------------------------------------------------------

    include "fprimecubesatPackets.fppi"

  # ----------------------------------------------------------------------
  # Direct graph specifiers
  # ----------------------------------------------------------------------
    connections Images {
      # Send the saved image path from Camera to AprilTag
      camera.imageCaptured -> aprilTag.processImage

      systemManager.cameraEnable -> camera.enableIn

      # Send  latest pose to PacketBuilder
      aprilTag.poseOut -> packetBuilder.poseIn
    }

    connections fprimecubesat {
      # Rate Group 1 (1Hz cycle) output is connected to led's run input
      rateGroup1.RateGroupMemberOut[4] -> led.run
      rateGroup2.RateGroupMemberOut[5] -> led2.run
      # led's gpioSet output is connected to gpioDriver's gpioWrite input
      led.gpioSet -> gpioDriver.gpioWrite
      # led2's pin isn't confirmed yet - see gpioDriver3 note in instances.fpp
      led2.gpioSet -> gpioDriver3.gpioWrite
      # gpioDriver2 is driven by SystemManager state machine:
      #   HIGH (LED on)  = NOMINAL
      #   LOW  (LED off) = REBOOT / fault
      systemManager.statusLedSet -> gpioDriver2.gpioWrite
    }

    connections ComCcsds_CdhCore {
      # Core events and telemetry to communication queue
      CdhCore.events.PktSend -> ComCcsds.comQueue.comPacketQueueIn[ComCcsds.Ports_ComPacketQueue.EVENTS]
      CdhCore.tlmSend.PktSend -> ComCcsds.comQueue.comPacketQueueIn[ComCcsds.Ports_ComPacketQueue.TELEMETRY]

      # Router to Command Dispatcher
      ComCcsds.fprimeRouter.commandOut -> CdhCore.cmdDisp.seqCmdBuff
      CdhCore.cmdDisp.seqCmdStatus -> ComCcsds.fprimeRouter.cmdResponseIn

    }

    connections ComCcsds_FileHandling {
      # File Downlink to Communication Queue
      FileHandling.fileDownlink.bufferSendOut -> ComCcsds.comQueue.bufferQueueIn[ComCcsds.Ports_ComBufferQueue.FILE]
      ComCcsds.comQueue.bufferReturnOut[ComCcsds.Ports_ComBufferQueue.FILE] -> FileHandling.fileDownlink.bufferReturn

      # Router to File Uplink
      ComCcsds.fprimeRouter.fileOut -> FileHandling.fileUplink.bufferSendIn
      FileHandling.fileUplink.bufferSendOut -> ComCcsds.fprimeRouter.fileBufferReturnIn
    }

    connections FileHandling_DataProducts {
      # Data Products to File Downlink
      DataProducts.dpCat.fileOut -> FileHandling.fileDownlink.SendFile
      FileHandling.fileDownlink.FileComplete -> DataProducts.dpCat.fileDone
    }

    connections RateGroups {
      # timer to drive rate group
      timer.CycleOut -> rateGroupDriver.CycleIn

      # Rate group 1 (1Hz - slow periodic)
      rateGroupDriver.CycleOut[Ports_RateGroups.rateGroup1] -> rateGroup1.CycleIn
      rateGroup1.RateGroupMemberOut[0] -> CdhCore.tlmSend.Run
      rateGroup1.RateGroupMemberOut[1] -> FileHandling.fileDownlink.Run
      rateGroup1.RateGroupMemberOut[2] -> systemResources.run
      rateGroup1.RateGroupMemberOut[3] -> ComCcsds.comQueue.run
      rateGroup1.RateGroupMemberOut[5] -> systemManager.run
      rateGroup1.RateGroupMemberOut[6] -> tempManager.run
      rateGroup1.RateGroupMemberOut[7] -> navigationManager.run
      rateGroup1.RateGroupMemberOut[8] -> packetBuilder.run

      # Rate group 2 (10Hz - fast periodic)
      rateGroupDriver.CycleOut[Ports_RateGroups.rateGroup2] -> rateGroup2.CycleIn
      rateGroup2.RateGroupMemberOut[0] -> cmdSeq.schedIn
      rateGroup2.RateGroupMemberOut[1] -> radioManager.run
      rateGroup2.RateGroupMemberOut[2] -> magnetometerManager.run
      rateGroup2.RateGroupMemberOut[3] -> sbandRadio.run
      rateGroup2.RateGroupMemberOut[4] -> imuManager.run

      # Rate group 3 (2.5Hz - infrastructure)
      rateGroupDriver.CycleOut[Ports_RateGroups.rateGroup3] -> rateGroup3.CycleIn
      rateGroup3.RateGroupMemberOut[0] -> CdhCore.$health.Run
      rateGroup3.RateGroupMemberOut[1] -> ComCcsds.commsBufferManager.schedIn
      rateGroup3.RateGroupMemberOut[2] -> DataProducts.dpBufferManager.schedIn
      rateGroup3.RateGroupMemberOut[3] -> DataProducts.dpWriter.schedIn
      rateGroup3.RateGroupMemberOut[4] -> DataProducts.dpMgr.schedIn
      rateGroup3.RateGroupMemberOut[5] -> pduManager.run
      rateGroup3.RateGroupMemberOut[6] -> ComCcsds.aggregator.timeout

      # Rate group 4 (1/60 Hz - camera)
      rateGroupDriver.CycleOut[Ports_RateGroups.rateGroup4] -> rateGroup4.CycleIn
      rateGroup4.RateGroupMemberOut[0] -> camera.run

    }

    connections CdhCore_cmdSeq {
      # Command Sequencer
      cmdSeq.comCmdOut -> CdhCore.cmdDisp.seqCmdBuff
      CdhCore.cmdDisp.seqCmdStatus -> cmdSeq.cmdResponseIn
    }

    connections BusDrivers {
      # IMU I2C bus connections
      imuManager.busWriteRead -> imuI2cDriver.writeRead
      imuManager.busWrite -> imuI2cDriver.write

      # Magnetometer I2C bus connections
      magnetometerManager.busWriteRead -> magI2cDriver.writeRead
      magnetometerManager.busWrite -> magI2cDriver.write

      # GPS I2C bus connections (same physical bus as mag, separate driver instance)
      navigationManager.busWriteRead -> gpsI2cDriver.writeRead
      navigationManager.busWrite -> gpsI2cDriver.write

      # TMP102 I2C bus connections
      tempManager.busWriteRead -> tempI2cDriver.writeRead
      tempManager.busWrite -> tempI2cDriver.write

      # Eddy PDU (2x ADS7828) I2C bus connections
      pduManager.busWriteRead -> pduI2cDriver.writeRead
      pduManager.busWrite -> pduI2cDriver.write

      # Component health reporting to SystemManager
      imuManager.healthOut -> systemManager.imuHealth
      tempManager.healthOut -> systemManager.tempHealth
      navigationManager.healthOut -> systemManager.gpsHealth
      magnetometerManager.healthOut -> systemManager.magHealth

      # Beacon heartbeat - SystemManager reboots if PacketBuilder goes quiet for 60 s
      packetBuilder.heartbeatOut -> systemManager.packetHeartbeat

      # IMU readings to SystemManager for landing detection
      imuManager.motionOut -> systemManager.imuData

    }

    connections fprimecubesat {
      packetBuilder.rapOut -> radioManager.rapIn

      systemManager.systemSample -> packetBuilder.sysIn
      
      imuManager.dataOut -> packetBuilder.imuIn
      magnetometerManager.dataOut -> packetBuilder.magIn
      tempManager.dataOut -> packetBuilder.tempIn
      pduManager.dataOut -> packetBuilder.pduIn
      navigationManager.dataOut -> packetBuilder.gpsIn
      adcsManager.adcsSample -> packetBuilder.adcsIn
      nodeUdpManager.nodeTempOut -> packetBuilder.nodeIn

      # RadioManager -> reset GPIO (RST pin, GPIO25)
      radioManager.resetPin -> radioResetGpio.gpioWrite

      # FTU GPIO output to drive the FTU cut signal (GPIO19)
      ftuManager.gpioSet -> ftuGpio.gpioWrite

      # RadioManager -> SPI driver
      radioManager.spiWriteRead -> radioSpi.SpiWriteRead

      # RadioManager RX buffers
      radioManager.allocate   -> ComCcsds.commsBufferManager.bufferGetCallee
      radioManager.deallocate -> ComCcsds.commsBufferManager.bufferSendIn

      # Downlink: framer -> radio
      ComCcsds.FramingSubtopology.dataOut  -> radioManager.dataIn
      radioManager.dataReturnOut           -> ComCcsds.FramingSubtopology.dataReturnIn
      radioManager.comStatusOut            -> ComCcsds.FramingSubtopology.comStatusIn

      # Uplink: radio -> frame accumulator
      radioManager.dataOut                 -> ComCcsds.FramingSubtopology.dataIn
      ComCcsds.FramingSubtopology.dataReturnOut -> radioManager.dataReturnIn
    

      # ADCS UDP Comms
      #adcsUdpManager.udpSendOut -> udp.$send
      magnetometerManager.dataOut[1] -> adcsManager.magIn
      imuManager.dataOut[1] -> adcsManager.imuIn
      navigationManager.dataOut[1] -> adcsManager.gpsIn

      adcsUdpManager.sendUdp -> udp.$send
      adcsUdpManager.adcsDataOut -> adcsManager.dataIn
      adcsManager.dataOut -> adcsUdpManager.receive_from_other_components

      # Below is an example of how to send info via the UDP system
      #testHelper.send_to_other_component -> adcsUdpManager.receive_from_other_components

      # Buffer allocation and return path
      udp.allocate -> udpBufferManager.bufferGetCallee
      udp.deallocate -> udpBufferManager.bufferSendIn
      adcsUdpManager.bufferReturnOut -> udp.recvReturnIn

      # Data delivery and ready signal
      udp.$recv -> adcsUdpManager.udpDataIn

      # S-band radio (SX1280 / LAMBDA80)
      sbandRadio.spiWriteRead -> sbandSpi.SpiWriteRead
      sbandRadio.resetPin     -> sbandResetGpio.gpioWrite
      sbandRadio.busyPin      -> sbandBusyGpio.gpioRead

      # PacketBuilder beacons sent on command (packetBuilder.SEND_SBAND_BEACON)
      packetBuilder.sbandOut  -> sbandRadio.rapIn

      # S-band RX buffers
      sbandRadio.allocate     -> ComCcsds.commsBufferManager.bufferGetCallee
      sbandRadio.deallocate   -> ComCcsds.commsBufferManager.bufferSendIn


      nodeUdp.$recv -> nodeUdpManager.udp_receive
      # Buffer allocation and return path
      nodeUdp.allocate          -> nodeUdpBufferManager.bufferGetCallee
      nodeUdp.deallocate        -> nodeUdpBufferManager.bufferSendIn
      nodeUdpManager.bufferDeallocate -> nodeUdp.recvReturnIn
    }

  }

}
