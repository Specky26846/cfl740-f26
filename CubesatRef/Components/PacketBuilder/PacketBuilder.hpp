// ======================================================================
// \title  PacketBuilder.hpp
// \author lauraf26846
// \brief  hpp file for PacketBuilder component implementation class
// ======================================================================

#ifndef CubesatRef_PacketBuilder_HPP
#define CubesatRef_PacketBuilder_HPP

#include "CubesatRef/Components/PacketBuilder/PacketBuilderComponentAc.hpp"

#include <iostream>
#include <ostream>
#include <sstream>
#include <string>
#include <fstream>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace CubesatRef {

class PacketBuilder final : public PacketBuilderComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct PacketBuilder object
    PacketBuilder(const char* const compName  //!< The component name
    );

    //! Destroy PacketBuilder object
    ~PacketBuilder();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    void run_handler(FwIndexType portNum, U32 context) override;

    void imuIn_handler(FwIndexType portNum, const Types::ImuData& data) override;
    void magIn_handler(FwIndexType portNum, const Types::GeometricVector3& data) override;
    void tempIn_handler(FwIndexType portNum, F32 temperature) override;
    void pduIn_handler(FwIndexType portNum, const Types::PowerData& data) override;
    void gpsIn_handler(FwIndexType portNum, const Types::GpsData& data) override;
    void poseIn_handler(FwIndexType portNum, const Types::TagPose& data) override;
    void adcsIn_handler(FwIndexType portNum, const Types::AdcsData& data) override;
    void sysIn_handler(FwIndexType portNum, const Types::SystemData& data) override;
    void nodeIn_handler(FwIndexType portNum, const Types::NodeData& data) override;

    // serialize the beacon fields in the same order as BEACON_DEFINITION in the encode.py
    void serializeBeacon(Fw::ComBuffer& beacon, std::ostream& csv);

    //! Build a full RAP-wrapped beacon from the latest readings (and the matching CSV line)
    void buildRap(Fw::ComBuffer& rap, std::ostream& csv);

    void SEND_SBAND_BEACON_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;

    void testWatchdogHang_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;

    // store latest readings in a csv file on the SD card
    void storeData(const std::string& line);

    // Rpi soc temperature in C, 0 if it can't be read
    F64 readCpuTemp();

    // latest readings - zero until each manager reports in
    Types::ImuData m_imu;
    Types::GeometricVector3 m_mag;
    F32 m_temp = 0.0f;
    Types::PowerData m_power;
    Types::GpsData m_gps;
    Types::TagPose m_pose;
    Types::AdcsData m_adcs;
    Types::SystemData m_sys;
    Types::NodeData m_node;
    U32 m_beaconCount = 0;

    bool m_simulateHang = false;

  };
}  // namespace CubesatRef

#endif
