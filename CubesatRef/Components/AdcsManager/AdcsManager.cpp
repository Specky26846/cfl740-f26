// ======================================================================
// \title  AdcsManager.cpp
// \author lauraf26846
// \brief  cpp file for AdcsManager component implementation class
// ======================================================================

#include "CubesatRef/Components/AdcsManager/AdcsManager.hpp"
#include <cstring>
#include <cmath>

namespace Managers {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

AdcsManager ::AdcsManager(const char* const compName) : AdcsManagerComponentBase(compName) {}

AdcsManager ::~AdcsManager() {}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

void AdcsManager ::pullData_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    // TODO
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void AdcsManager ::magIn_handler(FwIndexType portNum, const Types::GeometricVector3& data) {
    m_mag = data;
}

void AdcsManager :: gpsIn_handler(FwIndexType portNum, const Types::GpsData& data) {
    m_gps = data;
}

void AdcsManager ::imuIn_handler(FwIndexType portNum, const Types::ImuData& data) {
    m_imu = data;
    CubesatRef::PacketData packet;

    const Types::GeometricVector3& accel = m_imu.get_accel();
    const Types::GeometricVector3& gyro = m_imu.get_gyro();

    const F32 values[] = {
        accel.get_x(), accel.get_y(), accel.get_z(),  // slots 0-2
        gyro.get_x(),  gyro.get_y(),  gyro.get_z(),   // slots 3-5
        m_mag.get_x(), m_mag.get_y(), m_mag.get_z(),  // slots 6-8 (latest mag reading)
        static_cast<F32>(m_gps.get_latitude()),
        static_cast<F32>(m_gps.get_longitude()),
        m_gps.get_altitude()  // slots 9-11 (latest gps reading)
    };

    // copy each float's raw bits into a U32 slot (memcpy, not a cast, so the bits are kept)
    for (FwIndexType i = 0; i < static_cast<FwIndexType>(sizeof(values) / sizeof(values[0])); ++i) {
        std::memcpy(&packet[i], &values[i], sizeof(F32));
    }

    // send to AdcsUdpManager to be sent over UDP
    this->dataOut_out(0, 1, packet); // port number is 0 bc only one port, uuid is 1 for imu data
}

void AdcsManager ::dataIn_handler(FwIndexType portNum, U32 uuid, const CubesatRef::PacketData& data){
    //convert the data to floats and log it
    F32 quatScalar;
    std::memcpy(&quatScalar, &data[0], sizeof(F32));
    F32 quatX;
    std::memcpy(&quatX, &data[1], sizeof(F32));
    F32 quatY;
    std::memcpy(&quatY, &data[2], sizeof(F32));
    F32 quatZ;
    std::memcpy(&quatZ, &data[3], sizeof(F32));
    F32 sunVectorX;
    std::memcpy(&sunVectorX, &data[4], sizeof(F32));
    F32 sunVectorY;
    std::memcpy(&sunVectorY, &data[5], sizeof(F32));
    F32 sunVectorZ;
    std::memcpy(&sunVectorZ, &data[6], sizeof(F32));
    this->log_DIAGNOSTIC_AdcsDataPulled(quatScalar, quatX, quatY, quatZ, sunVectorX, sunVectorY, sunVectorZ);

    // send the ADCS data to the PacketBuilder
    Types::AdcsData adcsData;
    adcsData.set_q0(quatScalar);
    adcsData.set_q1(quatX);
    adcsData.set_q2(quatY);
    adcsData.set_q3(quatZ);
    adcsData.set_sunX(sunVectorX);
    adcsData.set_sunY(sunVectorY);
    adcsData.set_sunZ(sunVectorZ);
    if (this->isConnected_adcsSample_OutputPort(0)) {
        this->adcsSample_out(0, adcsData);
    }
}

}  // namespace Managers
