// ======================================================================
// \title  fprimecubesatTopology.cpp
// \brief cpp file containing the topology instantiation code
//
// ======================================================================
// Provides access to autocoded functions
#include <fprimecubesat/Top/fprimecubesatTopologyAc.hpp>
// Note: Uncomment when using Svc:TlmPacketizer
//#include <fprimecubesat/Top/fprimecubesatPacketsAc.hpp>

// Necessary project-specified types
#include <Fw/Types/MallocAllocator.hpp>
#include <cstdio>
#include <Fw/Logger/Logger.hpp>

// Allows easy reference to objects in FPP/autocoder required namespaces
using namespace fprimecubesat;

// Instantiate a malloc allocator for cmdSeq buffer allocation
Fw::MallocAllocator mallocator;

// rate group divisors: timer ticks at 10hz (100ms)
//   rateGroup1: divider 10 -> 1hz  (system, radio, temp, nav, imu, mag managers)
//   rateGroup2: divider 1  -> 10hz (cmdSeq)
//   rateGroup3: divider 4  -> 2.5hz (health, buffers, data products, eddy pdu)
Svc::RateGroupDriver::DividerSet rateGroupDivisorsSet{{{10, 0}, {1, 0}, {4, 0}, {600, 0}}};

// Rate groups may supply a context token to each of the attached children whose purpose is set by the project. The
// reference topology sets each token to zero as these contexts are unused in this project.
Svc::ActiveRateGroup::ContextArray rateGroup1Context(0);
Svc::ActiveRateGroup::ContextArray rateGroup2Context(0);
Svc::ActiveRateGroup::ContextArray rateGroup3Context(0);
Svc::ActiveRateGroup::ContextArray rateGroup4Context(0);

enum TopologyConstants {
    COMM_PRIORITY = 100,
};

/**
 * \brief configure/setup components in project-specific way
 *
 * This is a *helper* function which configures/sets up each component requiring project specific input. This includes
 * allocating resources, passing-in arguments, etc. This function may be inlined into the topology setup function if
 * desired, but is extracted here for clarity.
 */
void configureTopology() {
    // Rate group driver needs a divisor list
    rateGroupDriver.configure(rateGroupDivisorsSet);

    // Rate groups require context arrays.
    rateGroup1.configure(rateGroup1Context);
    rateGroup2.configure(rateGroup2Context);
    rateGroup3.configure(rateGroup3Context);
    rateGroup4.configure(rateGroup4Context);

    // Command sequencer needs to allocate memory to hold contents of command sequences
    cmdSeq.allocateBuffer(0, mallocator, 5 * 1024);

    // GPIO drivers for LEDs
    Os::File::Status status =
        gpioDriver.open("/dev/gpiochip4", 13, Drv::LinuxGpioDriver::GpioConfiguration::GPIO_OUTPUT);
    if (status != Os::File::Status::OP_OK) {
        Fw::Logger::log("[ERROR] Failed to open GPIO pin 13\n");
    }
    Os::File::Status status2 =
        gpioDriver2.open("/dev/gpiochip4", 16, Drv::LinuxGpioDriver::GpioConfiguration::GPIO_OUTPUT);
    if (status2 != Os::File::Status::OP_OK) {
        Fw::Logger::log("[ERROR] Failed to open GPIO pin 16\n");
    }

    Os::File::Status status3 =
        gpioDriver3.open("/dev/gpiochip4", 26, Drv::LinuxGpioDriver::GpioConfiguration::GPIO_OUTPUT);
    if (status3 != Os::File::Status::OP_OK) {
        Fw::Logger::log("[ERROR] Failed to open GPIO pin 26\n");
    }

    // I2C driver for IMU (IMUManager) - Raspberry Pi 4 I2C bus 1
    bool i2cImuOk = imuI2cDriver.open("/dev/i2c-1");
    if (!i2cImuOk) {
        Fw::Logger::log("[ERROR] Failed to open I2C for IMU\n");
    }

    // I2C driver for Magnetometer - Raspberry Pi 4 I2C bus 1
    bool i2cMagOk = magI2cDriver.open("/dev/i2c-1");
    if (!i2cMagOk) {
        Fw::Logger::log("[ERROR] Failed to open I2C for Magnetometer\n");
    }

    // I2C driver for GPS (NEO-M9N) - same physical bus as Magnetometer
    bool i2cGpsOk = gpsI2cDriver.open("/dev/i2c-1");
    if (!i2cGpsOk) {
        Fw::Logger::log("[ERROR] Failed to open I2C for GPS\n");
    }

    // I2C driver for TMP102 temperature sensor
    bool i2cTempOk = tempI2cDriver.open("/dev/i2c-1");
    if (!i2cTempOk) {
        Fw::Logger::log("[ERROR] Failed to open I2C for temperature sensor\n");
    }

    // I2C driver for Eddy PDU (ADS7828s at 0x48 / 0x49)
    bool i2cPduOk = pduI2cDriver.open("/dev/i2c-1");
    if (!i2cPduOk) {
        Fw::Logger::log("[ERROR] Failed to open I2C for Eddy PDU\n");
    }

    // SPI driver for Radio - Raspberry Pi 4 SPI bus 0, chip select 0
    /*
    bool spiOk = radioSpiDriver.open(0, 0, Drv::SPI_FREQUENCY_1MHZ);
    if (!spiOk) {
        Fw::Logger::log("[ERROR] Failed to open SPI for Radio\n");
    }
    */

    // Configure manager I2C addresses
    imuManager.configure(0x69);
    magnetometerManager.configure(0x21);
    navigationManager.configure();

     if (!radioSpi.open(0, 1, Drv::SpiFrequency::SPI_FREQUENCY_1MHZ)) {
        printf("[RADIO] Failed to open /dev/spidev0.1\n");
    } else {
        printf("[RADIO] Opened /dev/spidev0.1\n");
    }

    // Radio RST pin: GPIO25 on the Pi 4's main GPIO chip, output, starting HIGH (radio running)
    if (radioResetGpio.open("/dev/gpiochip0", 25,
                            Drv::LinuxGpioDriver::GpioConfiguration::GPIO_OUTPUT,
                            Fw::Logic::HIGH) != Os::File::Status::OP_OK) {
        printf("[RADIO] Failed to open reset GPIO25\n");
    } else {
        printf("[RADIO] Opened reset GPIO25\n");
    }

    // FTU pin: GPIO19 on the Pi 4's main GPIO chip, output, starting low (FTU not cut)
    if (ftuGpio.open("/dev/gpiochip0", 19,
                            Drv::LinuxGpioDriver::GpioConfiguration::GPIO_OUTPUT,
                            Fw::Logic::LOW) != Os::File::Status::OP_OK) {
        printf("[FTU] Failed to open FTU GPIO19\n");
    } else {
        printf("[FTU] Opened FTU GPIO19\n");
    }

    // S-band radio (SX1280 / LAMBDA80): SPI0 CE0 = /dev/spidev0.0 (433 radio is on CE1)
    if (!sbandSpi.open(0, 0, Drv::SpiFrequency::SPI_FREQUENCY_1MHZ)) {
        printf("[SBAND] Failed to open /dev/spidev0.0\n");
    } else {
        printf("[SBAND] Opened /dev/spidev0.0\n");
    }

    // S-band NRESET: GPIO17, output, starting HIGH (radio running)
    if (sbandResetGpio.open("/dev/gpiochip0", 17,
                            Drv::LinuxGpioDriver::GpioConfiguration::GPIO_OUTPUT,
                            Fw::Logic::HIGH) != Os::File::Status::OP_OK) {
        printf("[SBAND] Failed to open reset GPIO17\n");
    } else {
        printf("[SBAND] Opened reset GPIO17\n");
    }

    // S-band BUSY: GPIO27, input
    if (sbandBusyGpio.open("/dev/gpiochip0", 27,
                           Drv::LinuxGpioDriver::GpioConfiguration::GPIO_INPUT) != Os::File::Status::OP_OK) {
        printf("[SBAND] Failed to open BUSY GPIO27\n");
    } else {
        printf("[SBAND] Opened BUSY GPIO27\n");
    }

    //udp.configureSend("127.0.0.1", 50000);
    //Drv::SocketIpStatus udp_status = udp.open();
}

// Public functions for use in main program are namespaced with deployment name fprimecubesat
namespace fprimecubesat {
void setupTopology(const TopologyState& state) {
    // Autocoded initialization. Function provided by autocoder.
    initComponents(state);
    // Autocoded id setup. Function provided by autocoder.
    setBaseIds();
    // Autocoded connection wiring. Function provided by autocoder.
    connectComponents();
    // Autocoded command registration. Function provided by autocoder.
    regCommands();
    // Autocoded configuration. Function provided by autocoder.
    configComponents(state);
    // if (state.hostname != nullptr && state.port != 0) {
    //     comDriver.configure(state.hostname, state.port);
    // }
    // Project-specific component configuration. Function provided above. May be inlined, if desired.
    configureTopology();
    // Autocoded parameter loading. Function provided by autocoder.
    loadParameters();
    // Autocoded task kick-off (active components). Function provided by autocoder.
    startTasks(state);
    // Initialize socket communication if and only if there is a valid specification
    // if (state.hostname != nullptr && state.port != 0) {
    //     Os::TaskString name("ReceiveTask");
    //     // Uplink is configured for receive so a socket task is started
    //     // replaced by radio
    // }


    Svc::BufferManager::BufferBins udpBins;
    memset(&udpBins, 0, sizeof(udpBins));
    udpBins.bins[0].bufferSize = 1024; // Note the [0] index
    udpBins.bins[0].numBuffers = 10;  // Note the [0] index
    udpBufferManager.setup(0x100, 0, mallocator, udpBins);
    
    udp.configureSend("127.0.0.1", 50010);  // Testing sending information to this port 
    udp.configureRecv("0.0.0.0", 50005);  // Listen on my own port
    Drv::SocketIpStatus udp_status = udp.open();
    Os::TaskString taskName("UdpRecvTask");
    udp.start(taskName);

    Svc::BufferManager::BufferBins nodeUdpBins;
    memset(&nodeUdpBins, 0, sizeof(nodeUdpBins));
    nodeUdpBins.bins[0].bufferSize = 1024;
    nodeUdpBins.bins[0].numBuffers = 10;
    nodeUdpBufferManager.setup(0x101, 0, mallocator, nodeUdpBins);

    nodeUdp.configureSend("127.0.0.1", 60010);  // Testing sending information to this port 
    nodeUdp.configureRecv("192.168.1.1", 60005);  // Listen on my own port
    Drv::SocketIpStatus nodeUdp_status = nodeUdp.open();
    Os::TaskString nodetaskName("NodeUdpRecvTask");
    nodeUdp.start(nodetaskName);
}

void startRateGroups(Fw::TimeInterval interval) {
    // The timer component drives the fundamental tick rate of the system.
    // Svc::RateGroupDriver will divide this down to the slower rate groups.
    // This call will block until the stopRateGroups() call is made.
    // For this Linux demo, that call is made from a signal handler.
    // Set timer to 10Hz (100ms period)
    timer.startTimer(interval);  // 100 ms = 10Hz
}

void stopRateGroups() {
    timer.quit();
}

void teardownTopology(const TopologyState& state) {
    // Autocoded (active component) task clean-up. Functions provided by topology autocoder.
    stopTasks(state);
    freeThreads(state);

    // // Other task clean-up.
    // comDriver.terminate();
    // comDriver.stop();
    // (void)comDriver.join();

    // Resource deallocation
    cmdSeq.deallocateBuffer(mallocator);

    tearDownComponents(state);

    udp.stop();
    (void) udp.join();

    nodeUdp.stop();
    (void) nodeUdp.join();
}
};  // namespace fprimecubesat
