// IMUManager.cpp

#include <cmath>
#include <unistd.h>
#include "CubesatRef/Components/IMUManager/IMUManager.hpp"


namespace Managers {

IMUManager::IMUManager(const char* const compName)
    : IMUManagerComponentBase(compName),
      m_simTick(0) {}

IMUManager::~IMUManager() {}

void IMUManager::configure(U32 i2cAddress) {
    this->m_i2cAddress = i2cAddress;
}

void IMUManager::run_handler(FwIndexType portNum, U32 context) {
    this->imuSm_sendSignal_tick();
}

// state machine actions

// probe the real bus first, same as every other manager - only FAULT/SIM should
// produce fake data, not a hardcoded skip. on the stubbed (non-Linux) I2C driver
// used for Mac dev builds this always reads back zeros, matching Temp/Nav/Mag.
void IMUManager::Managers_IMUManagerStateMachine_action_doInit(
    SmId smId, Managers_IMUManagerStateMachine::Signal signal)
{
    FW_ASSERT(smId == SmId::imuSm);
    F32 ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, temp = 0;
    Drv::I2cStatus status = this->wakeImu(); // chip is woken up on init
    if (status == Drv::I2cStatus::I2C_OK) {
        status = this->readImuData(ax, ay, az, gx, gy, gz, temp);
    }
    if (status == Drv::I2cStatus::I2C_OK) {
        this->log_ACTIVITY_HI_StateChange(IMUManager_SensorState::RUNNING);
        this->imuSm_sendSignal_success();
    } else {
        this->log_ACTIVITY_HI_StateChange(IMUManager_SensorState::FAULT);
        if (this->isConnected_healthOut_OutputPort(0)) {
            this->healthOut_out(0, false);
        }
        this->imuSm_sendSignal_fault();
    }
}

// grab accel, gyro, and temp and push telemetry, transition to FAULT on i2c error
void IMUManager::Managers_IMUManagerStateMachine_action_doRead(
    SmId smId, Managers_IMUManagerStateMachine::Signal signal)
{
    FW_ASSERT(smId == SmId::imuSm);
    F32 ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, temp = 0;
    Drv::I2cStatus status = this->readImuData(ax, ay, az, gx, gy, gz, temp);

    if (status == Drv::I2cStatus::I2C_OK) {
        this->tlmWrite_AccelX(ax);
        this->tlmWrite_AccelY(ay);
        this->tlmWrite_AccelZ(az);
        this->tlmWrite_GyroX(gx);
        this->tlmWrite_GyroY(gy);
        this->tlmWrite_GyroZ(gz);
        this->tlmWrite_ImuTemp(temp);

        // if connected to output port, send the latest reading to PacketBuilder
        if (this->isConnected_dataOut_OutputPort(0)) {
            this->dataOut_out(0, Types::ImuData(Types::GeometricVector3(ax, ay, az),
                                                Types::GeometricVector3(gx, gy, gz), temp));
        }
        if (this->isConnected_motionOut_OutputPort(0)) {
            this->motionOut_out(0, Types::ImuData(Types::GeometricVector3(ax, ay, az),
                                                  Types::GeometricVector3(gx, gy, gz), temp));
        }

        // output ports to ADCS Python
        if (this->isConnected_dataOut_OutputPort(1)) {
            this->dataOut_out(1, Types::ImuData(Types::GeometricVector3(ax, ay, az),
                                                Types::GeometricVector3(gx, gy, gz), temp));
        }

    } else {
        this->log_ACTIVITY_HI_StateChange(IMUManager_SensorState::FAULT);
        if (this->isConnected_healthOut_OutputPort(0)) {
            this->healthOut_out(0, false);
        }
        this->imuSm_sendSignal_fault();
    }
}

// retry the read, if it comes back we flip back to running
void IMUManager::Managers_IMUManagerStateMachine_action_doFaultRecovery(
    SmId smId, Managers_IMUManagerStateMachine::Signal signal)
{
    FW_ASSERT(smId == SmId::imuSm);
    F32 ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, temp = 0;
    Drv::I2cStatus status = this->wakeImu(); // chip is re-woken if there is a fault
    if (status == Drv::I2cStatus::I2C_OK) {
        status = this->readImuData(ax, ay, az, gx, gy, gz, temp);
    }
    if (status == Drv::I2cStatus::I2C_OK) {
        this->log_ACTIVITY_HI_StateChange(IMUManager_SensorState::RUNNING);
        if (this->isConnected_healthOut_OutputPort(0)) {
            this->healthOut_out(0, true);
        }
        this->imuSm_sendSignal_success();
    } else {
        if (this->isConnected_healthOut_OutputPort(0)) {
            this->healthOut_out(0, false);
        }
    }
}

// fake sinusoidal imu data when there's no hardware
void IMUManager::Managers_IMUManagerStateMachine_action_doSimRead(
    SmId smId, Managers_IMUManagerStateMachine::Signal signal)
{
    FW_ASSERT(smId == SmId::imuSm);
    F32 ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, temp = 0;
    this->simulateImuData(ax, ay, az, gx, gy, gz, temp);
    m_simTick++;

    this->tlmWrite_AccelX(ax);
    this->tlmWrite_AccelY(ay);
    this->tlmWrite_AccelZ(az);
    this->tlmWrite_GyroX(gx);
    this->tlmWrite_GyroY(gy);
    this->tlmWrite_GyroZ(gz);
    this->tlmWrite_ImuTemp(temp);

    // if connected to output port, send the latest reading to PacketBuilder
    if (this->isConnected_dataOut_OutputPort(0)) {
        this->dataOut_out(0, Types::ImuData(Types::GeometricVector3(ax, ay, az),
                                            Types::GeometricVector3(gx, gy, gz), temp));
    }
    if (this->isConnected_motionOut_OutputPort(0)) {
        this->motionOut_out(0, Types::ImuData(Types::GeometricVector3(ax, ay, az),
                                              Types::GeometricVector3(gx, gy, gz), temp));
    }

}

// command handlers

void IMUManager::CALIBRATE_IMU_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->log_ACTIVITY_HI_ImuCalibrationStarted();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void IMUManager::ENABLE_SIM_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    m_simTick = 0;
    this->log_ACTIVITY_HI_StateChange(IMUManager_SensorState::SIM);
    this->imuSm_sendSignal_enableSim();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void IMUManager::DISABLE_SIM_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->log_ACTIVITY_HI_StateChange(IMUManager_SensorState::INIT);
    this->imuSm_sendSignal_disableSim();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// ICM-20649 boots into sleep mode by default to save power
// select bank 0, then clear the sleep bit in PWR_MGMT_1. without this the icm-20649 stays
// asleep - reads still ACK but every data register is 0 (which decodes to a plausible-looking 20.94C temp)
Drv::I2cStatus IMUManager::wakeImu() {
    U8 bankSel[2] = {REG_BANK_SEL, 0x00};
    Fw::Buffer bankBuffer(bankSel, sizeof(bankSel));
    Drv::I2cStatus status = this->busWrite_out(0, this->m_i2cAddress, bankBuffer);
    if (status != Drv::I2cStatus::I2C_OK) {
        return status;
    }

    U8 pwrMgmt[2] = {PWR_MGMT_1, PWR_MGMT_1_WAKE};
    Fw::Buffer pwrBuffer(pwrMgmt, sizeof(pwrMgmt));
    status = this->busWrite_out(0, this->m_i2cAddress, pwrBuffer);
    if (status == Drv::I2cStatus::I2C_OK) {
        usleep(50000);  // gyro start-up time is 35ms typical per datasheet, give it some margin
    }
    return status;
}

// burst read 14 bytes from ACCEL_XOUT_H: ax(2), ay(2), az(2), gx(2), gy(2), gz(2), temp(2) - big-endian signed
// note the icm-20649 puts temp after gyro, unlike the mpu-6050 which puts it between accel and gyro
Drv::I2cStatus IMUManager::readImuData(F32& ax, F32& ay, F32& az,
                                           F32& gx, F32& gy, F32& gz,
                                           F32& temp) {
    U8 regAddr = ACCEL_XOUT_H;  // starting register - auto-increments through all 7 channels
    Fw::Buffer writeBuffer(&regAddr, sizeof(regAddr));

    U8 rawData[DATA_SIZE] = {};
    Fw::Buffer readBuffer(rawData, sizeof(rawData));

    Drv::I2cStatus status = this->busWriteRead_out(0, this->m_i2cAddress, writeBuffer, readBuffer);

    if (status == Drv::I2cStatus::I2C_OK) {
        // combine MSB and LSB pairs into signed 16-bit values (big-endian from the icm-20649)
        I16 rawAx   = static_cast<I16>((rawData[0]  << 8) | rawData[1]);
        I16 rawAy   = static_cast<I16>((rawData[2]  << 8) | rawData[3]);
        I16 rawAz   = static_cast<I16>((rawData[4]  << 8) | rawData[5]);
        I16 rawGx   = static_cast<I16>((rawData[6]  << 8) | rawData[7]);
        I16 rawGy   = static_cast<I16>((rawData[8]  << 8) | rawData[9]);
        I16 rawGz   = static_cast<I16>((rawData[10] << 8) | rawData[11]);
        I16 rawTemp = static_cast<I16>((rawData[12] << 8) | rawData[13]);

        // icm-20649 power-on defaults: ACCEL_FS_SEL=0 -> +-4g (8192 LSB/g), GYRO_FS_SEL=0 -> +-500dps (65.5 LSB/dps)
        ax = static_cast<F32>(rawAx) / 8192.0f;
        ay = static_cast<F32>(rawAy) / 8192.0f;
        az = static_cast<F32>(rawAz) / 8192.0f;
        gx = static_cast<F32>(rawGx) / 65.5f;
        gy = static_cast<F32>(rawGy) / 65.5f;
        gz = static_cast<F32>(rawGz) / 65.5f;
        temp = static_cast<F32>(rawTemp) / 333.87f + 21.0f;  // icm-20649 datasheet: (TEMP_OUT - RoomTemp_Offset)/333.87 + 21, offset 0
    
        // throttle the event log - event bandwidth over the radio is limited
        if (++m_readCount % READ_LOG_INTERVAL == 0) {
            log_ACTIVITY_LO_ImuReading(ax, ay, az, gx, gy, gz, temp);
        }
    }

    return status;
}

// az biased to 1g for gravity, gyro at half oscillation speed, temp wobbles slowly
void IMUManager::simulateImuData(F32& ax, F32& ay, F32& az,
                                     F32& gx, F32& gy, F32& gz,
                                     F32& temp) {
    float t = static_cast<float>(m_simTick) * 0.1f;

    ax = 0.5f * sinf(t);           // +-0.5g
    ay = 0.5f * sinf(t + 1.0f);
    az = 1.0f + 0.1f * sinf(t + 2.0f);  // 1g steady + small wobble

    gx = 2.0f * sinf(t * 0.5f);        // +-2 deg/s, slower oscillation
    gy = 2.0f * sinf(t * 0.5f + 1.0f);
    gz = 1.0f * sinf(t * 0.5f + 2.0f);

    temp = 25.0f + 5.0f * sinf(t * 0.05f);  // very slow wobble, 20-30C range
}

}  // namespace Managers
