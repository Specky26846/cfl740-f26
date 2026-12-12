// ======================================================================
// \title  PacketBuilder.cpp
// \author lauraf26846
// \brief  cpp file for PacketBuilder component implementation class
// ======================================================================

#include "CubesatRef/Components/PacketBuilder/PacketBuilder.hpp"
#include "CubesatRef/Components/PacketBuilder/RapEncoder.hpp"

#include <Os/File.hpp>
#include <Os/FileSystem.hpp>
#include <Os/Memory.hpp>

#include <iostream>
#include <cstdio>
#include <ctime>
#include <ostream>
#include <sstream>
#include <string>
#include <fstream>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <iomanip>

namespace CubesatRef {

// sensor scale factors back to raw counts - same numbers the managers divide by
static constexpr F64 IMU_ACCEL_LSB_PER_G = 8192.0;   // icm-20649 at +-4g
static constexpr F64 IMU_GYRO_LSB_PER_DPS = 65.5;    // icm-20649 at +-500 dps
static constexpr F64 RM3100_COUNTS_PER_UT = 75.0;    // rm3100 at cycle count 200

static const char* const CPU_TEMP_PATH = "/sys/class/thermal/thermal_zone0/temp";

static const char* const FLIGHT_DATA_PATH = "/home/cfl740/Documents/flightData_%Y-%m-%d.csv";
// flightData.csv is a csv file on the SD card that stores the latest readings from each manager

static const char* const CSV_HEADER =
    "unix_time,packet_count,num_resets,"
    "gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z,"
    "mag_x,mag_y,mag_z,tmp1,tmp2,bme_temp,bme_pressure,bme_humidity,"
    "used_memory,free_memory,used_disk,free_disk,cpu_load,cpu_temp,"
    "batt_v,batt_i,v_3v3,i_3v3,v_5v0,i_5v0,v_vbatt,i_vbatt,temp_3v3_reg,temp_5v0_reg,"
    "latitude,longitude,altitude,ground_speed,num_satellites,"
    "rm3100_x,rm3100_y,rm3100_z,"
    "pose_tag_id,pose_timestamp,pose_valid,"
    "pose_tx,pose_ty,pose_tz,"
    "pose_r11,pose_r12,pose_r13,"
    "pose_r21,pose_r22,pose_r23,"
    "pose_r31,pose_r32,pose_r33,"
    "quat_q0,quat_q1,quat_q2,quat_q3,sun_x,sun_y,sun_z,node_temp";

// same as python's struct.pack(fmt, int(value)): truncate toward zero, little-endian,
// and if the value doesn't fit (or isn't a number) python's except branch writes zeros

// truncates floating point value to integer, checks for overflow, and serializes to buffer
// this is done to match Python truncation behavior in encode.py
// also appends the truncated value to csv so the stored line matches the downlink
template <typename T>
static void packField(Fw::ComBuffer& buf, std::ostream& csv, F64 value) {
    F64 truncated = std::trunc(value);
    if (!std::isfinite(truncated) || truncated < static_cast<F64>(std::numeric_limits<T>::min()) ||
        truncated > static_cast<F64>(std::numeric_limits<T>::max())) {
        truncated = 0.0;
    }
    const Fw::SerializeStatus stat = buf.serializeFrom(static_cast<T>(truncated), Fw::Endianness::LITTLE);
    FW_ASSERT(stat == Fw::FW_SERIALIZE_OK, stat);

    csv << static_cast<I64>(truncated) << ',';
}

// pdu adc conversions from the python encoder - volts/amps back to 12-bit ads7828 counts
static F64 voltageToCounts(F64 volts, F64 rTop, F64 rBottom) {
    return volts * (rBottom / (rTop + rBottom)) / 2.5 * 4095;
}

static F64 currentToCounts(F64 amps, F64 shuntOhms) {
    return amps * (shuntOhms * 100.0) / 2.5 * 4095;
}

static F64 regTempToCounts(F64 tempC) {
    const F64 counts = ((1.8639 - 3.88e-6 * ((tempC + 1481.96) * (tempC + 1481.96) - 2.1962e6)) / 2.5) * 4095;
    return std::fmax(0.0, std::fmin(4095.0, counts));
}

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

PacketBuilder ::PacketBuilder(const char* const compName): PacketBuilderComponentBase(compName) {
    m_pose.set_valid(false);
}

PacketBuilder ::~PacketBuilder() {}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

// each handler just stores the latest reading from each manager, used to build next RAP packet in run_handler()
void PacketBuilder ::imuIn_handler(FwIndexType portNum, const Types::ImuData& data) {
    m_imu = data;
}

void PacketBuilder ::magIn_handler(FwIndexType portNum, const Types::GeometricVector3& data) {
    m_mag = data;
}

void PacketBuilder ::tempIn_handler(FwIndexType portNum, F32 temperature) {
    m_temp = temperature;
}

void PacketBuilder ::pduIn_handler(FwIndexType portNum, const Types::PowerData& data) {
    m_power = data;
}

void PacketBuilder ::gpsIn_handler(FwIndexType portNum, const Types::GpsData& data) {
    m_gps = data;
}

void PacketBuilder ::poseIn_handler(FwIndexType portNum, const Types::TagPose& data) {
    m_pose = data;
}

void PacketBuilder ::adcsIn_handler(FwIndexType portNum, const Types::AdcsData& data) {
    m_adcs = data;
}

void PacketBuilder ::sysIn_handler(FwIndexType portNum, const Types::SystemData& data) {
    m_sys = data;
}

void PacketBuilder ::nodeIn_handler(FwIndexType portNum, const Types::NodeData& data) {
    m_node = data;
}

void PacketBuilder ::buildRap(Fw::ComBuffer& rap, std::ostream& csv) {
    Fw::ComBuffer beacon;
    this->serializeBeacon(beacon, csv);

    // wrap the beacon straight into the output buffer's memory
    const FwSizeType rapLen = Rap::encode(Rap::FLAG_BEACON, beacon.getBuffAddr(), beacon.getSize(),
                                          rap.getBuffAddr(), rap.getCapacity());
    FW_ASSERT(rapLen > 0, static_cast<FwAssertArgType>(beacon.getSize()));
    
    // tell ComBuffer how many bytes are valid (avoids radio receiving 0 byte packet)
    const Fw::SerializeStatus stat = rap.setBuffLen(rapLen);
    
    FW_ASSERT(stat == Fw::FW_SERIALIZE_OK, stat); // only asserts if someone changed beacon fields so they don't fit in the buffer
}

void PacketBuilder ::run_handler(FwIndexType portNum, U32 context) {
    Fw::ComBuffer rap;
    std::ostringstream csv;
    this->buildRap(rap, csv);
    this->storeData(csv.str());

    if (m_simulateHang) { // for watchdog testing
        // Os::Task::delay(Fw::TimeInterval(60, 0));
        return;  // no beacon, no heartbeat
    }

    if (this->isConnected_rapOut_OutputPort(0)) {
        this->rapOut_out(0, rap, 0);
        this->sbandOut_out(0, rap, 0);
    }

    // tell SystemManager's watchdog we're still alive
    if (this->isConnected_heartbeatOut_OutputPort(0)) {
        this->heartbeatOut_out(0, true);
    }

    m_beaconCount++;
}

void PacketBuilder :: testWatchdogHang_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    m_simulateHang = true;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void PacketBuilder ::SEND_SBAND_BEACON_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (!this->isConnected_sbandOut_OutputPort(0)) {
        this->log_WARNING_LO_SbandNotConnected();
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }

    // Same beacon as the periodic one, built from the latest readings (not logged to CSV again)
    Fw::ComBuffer rap;
    std::ostringstream csv;
    this->buildRap(rap, csv);

    this->sbandOut_out(0, rap, 0);
    this->log_ACTIVITY_HI_SbandBeaconSent(static_cast<U32>(rap.getSize()));
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}


// field order and formats match BEACON_DEFINITION in ALPHA_TX_LORA.py
void PacketBuilder ::serializeBeacon(Fw::ComBuffer& beacon, std::ostream& csv) {
    // memory and disk in KiB - bytes overflow the U32 fields on the pi
    Os::Memory::Usage mem = {0, 0};
    if (Os::Memory::getUsage(mem) != Os::Generic::OP_OK) {
        mem = {0, 0};
    }
    FwSizeType diskTotal = 0;
    FwSizeType diskFree = 0;
    if (Os::FileSystem::getFreeSpace("/", diskTotal, diskFree) != Os::FileSystem::OP_OK) {
        diskTotal = 0;
        diskFree = 0;
    }

    packField<U32>(beacon, csv, this->getTime().getSeconds()); // unix_time
    packField<U16>(beacon, csv, m_beaconCount); // packet_count
    packField<U16>(beacon, csv, m_sys.get_rebootCount());  // num_resets

    // imu as raw counts
    packField<I16>(beacon, csv, m_imu.get_gyro().get_x() * IMU_GYRO_LSB_PER_DPS);
    packField<I16>(beacon, csv, m_imu.get_gyro().get_y() * IMU_GYRO_LSB_PER_DPS);
    packField<I16>(beacon, csv, m_imu.get_gyro().get_z() * IMU_GYRO_LSB_PER_DPS);
    packField<I16>(beacon, csv, m_imu.get_accel().get_x() * IMU_ACCEL_LSB_PER_G);
    packField<I16>(beacon, csv, m_imu.get_accel().get_y() * IMU_ACCEL_LSB_PER_G);
    packField<I16>(beacon, csv, m_imu.get_accel().get_z() * IMU_ACCEL_LSB_PER_G);

    // mag_x/y/z - the icm-20649 has no magnetometer, the rm3100 goes in its own fields below
    packField<I16>(beacon, csv, 0);
    packField<I16>(beacon, csv, 0);
    packField<I16>(beacon, csv, 0);

    packField<I16>(beacon, csv, m_temp);            // tmp1 - tmp102, whole degrees C
    packField<I16>(beacon, csv, m_imu.get_temp());  // tmp2 - imu die temp, whole degrees C

    // no bme280 on this board
    packField<I16>(beacon, csv, 0);  // bme_temp
    packField<U32>(beacon, csv, 0);  // bme_pressure
    packField<U16>(beacon, csv, 0);  // bme_humidity

    packField<U32>(beacon, csv, static_cast<F64>(mem.used) / 1024.0);              // used_memory
    packField<U32>(beacon, csv, static_cast<F64>(mem.total - mem.used) / 1024.0);  // free_memory
    packField<U32>(beacon, csv, static_cast<F64>(diskTotal - diskFree) / 1024.0);  // used_disk
    packField<U32>(beacon, csv, static_cast<F64>(diskFree) / 1024.0);              // free_disk
    packField<U16>(beacon, csv, 0);                                                // cpu_load - TODO
    packField<I16>(beacon, csv, this->readCpuTemp() * 10);                         // cpu_temp

    // power - batt_* is the raw battery input, v/i_vbatt is after the switch
    packField<U16>(beacon, csv, voltageToCounts(m_power.get_vbattRawV(), 100.0, 12.0));
    packField<U16>(beacon, csv, currentToCounts(m_power.get_vbattRawI(), 0.012));
    packField<U16>(beacon, csv, voltageToCounts(m_power.get_v3v3(), 100.0, 60.4));
    packField<U16>(beacon, csv, currentToCounts(m_power.get_i3v3(), 0.005));
    packField<U16>(beacon, csv, voltageToCounts(m_power.get_v5v0(), 100.0, 33.2));
    packField<U16>(beacon, csv, currentToCounts(m_power.get_i5v0(), 0.012));
    packField<U16>(beacon, csv, voltageToCounts(m_power.get_vbattV(), 100.0, 12.0));
    packField<U16>(beacon, csv, currentToCounts(m_power.get_vbattI(), 0.012));
    packField<U16>(beacon, csv, regTempToCounts(m_power.get_temp3v3Reg()));
    packField<U16>(beacon, csv, regTempToCounts(m_power.get_temp5v0Reg()));

    // gps
    packField<I32>(beacon, csv, m_gps.get_latitude() * 1e7);
    packField<I32>(beacon, csv, m_gps.get_longitude() * 1e7);
    packField<U32>(beacon, csv, m_gps.get_altitude() * 1e5);
    packField<U16>(beacon, csv, m_gps.get_groundSpeed() * 1000);
    packField<U8>(beacon, csv, m_gps.get_numSatellites());

    // rm3100 as raw counts
    packField<I32>(beacon, csv, m_mag.get_x() * RM3100_COUNTS_PER_UT);
    packField<I32>(beacon, csv, m_mag.get_y() * RM3100_COUNTS_PER_UT);
    packField<I32>(beacon, csv, m_mag.get_z() * RM3100_COUNTS_PER_UT);
    
    // Add the latest pose to the beacon
    packField<U16>(beacon, csv, m_pose.get_tagId());
    packField<U32>(beacon, csv, m_pose.get_timestamp());
    packField<U8>(beacon, csv, m_pose.get_valid() ? 1 : 0);

    const F32 poseValues[] = {
        m_pose.get_tx(), m_pose.get_ty(), m_pose.get_tz(),
        m_pose.get_r11(), m_pose.get_r12(), m_pose.get_r13(),
        m_pose.get_r21(), m_pose.get_r22(), m_pose.get_r23(),
        m_pose.get_r31(), m_pose.get_r32(), m_pose.get_r33()
    };

    // Add the latest ADCS data to the beacon
    const F32 adcsValues[] = {
        m_adcs.get_q0(), m_adcs.get_q1(), m_adcs.get_q2(), m_adcs.get_q3(),
        m_adcs.get_sunX(), m_adcs.get_sunY(), m_adcs.get_sunZ()
    };

    // Add the latest Node temperature to the beacon
    packField<F32>(beacon, csv, m_node.get_temperature());

    // Keep decimal values in the packet and CSV
    csv << std::setprecision(std::numeric_limits<F32>::max_digits10);

    for (F32 value : poseValues) {
        const Fw::SerializeStatus status =
            beacon.serializeFrom(value, Fw::Endianness::LITTLE);
        FW_ASSERT(status == Fw::FW_SERIALIZE_OK, status);
        csv << value << ',';
    }

    for (F32 value : adcsValues) {
        const Fw::SerializeStatus status =
            beacon.serializeFrom(value, Fw::Endianness::LITTLE);
        FW_ASSERT(status == Fw::FW_SERIALIZE_OK, status);
        csv << value << ',';
    }
}

void PacketBuilder::storeData(const std::string& line) {

    const time_t now = this->getTime().getSeconds();
    struct tm utc;
    gmtime_r(&now, &utc);
    char new_path[128];
    strftime(new_path, sizeof(new_path), FLIGHT_DATA_PATH, &utc);

    const bool newFile = !std::ifstream(new_path).good();

    std::ofstream outFile(new_path, std::ios::app);
    if (!outFile) {
        return;  // later: log an event here
    }
    if (newFile) {
        outFile << CSV_HEADER << '\n';
    }

    // drop the trailing comma from the last packField
    outFile << line.substr(0, line.empty() ? 0 : line.size() - 1) << std::endl;
}

// sysfs reports millidegrees as ascii, e.g. "48312\n"
F64 PacketBuilder ::readCpuTemp() {
    Os::File file;
    if (file.open(CPU_TEMP_PATH, Os::File::OPEN_READ) != Os::File::OP_OK) {
        return 0.0;
    }
    char text[16] = {};
    FwSizeType size = sizeof(text) - 1;
    const Os::File::Status status = file.read(reinterpret_cast<U8*>(text), size);
    file.close();
    if (status != Os::File::OP_OK || size == 0) {
        return 0.0;
    }
    return std::strtod(text, nullptr) / 1000.0;
}

}  // namespace CubesatRef
