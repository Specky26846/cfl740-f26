// ======================================================================
// \title  AdcsUdpManager.cpp
// \author ganymede
// \brief  cpp file for AdcsUdpManager component implementation class
// ======================================================================

#include "CubesatRef/Components/AdcsUdpManager/AdcsUdpManager.hpp"

namespace CubesatRef {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

AdcsUdpManager ::AdcsUdpManager(const char* const compName) : AdcsUdpManagerComponentBase(compName) {}

AdcsUdpManager ::~AdcsUdpManager() {}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------

void AdcsUdpManager ::receive_from_other_components_handler(FwIndexType portNum,
                                                        U32 uuid,
                                                        const CubesatRef::PacketData& data) {
    // TODO
    Fw::Buffer toSend = packetize(data);    // Packetize the data to be sent
    //Fw::String str;
    //str.format("%" PRIu32, data[0]);
    //this->log_ACTIVITY_HI_print_sent_message_to_console(str);
    Drv::ByteStreamStatus status = this->sendUdp_out(0, toSend);
}

Fw::Buffer AdcsUdpManager::packetize(const CubesatRef::PacketData& data)
{
    // Have to keep a saved piece of data so that we can send to it
    Fw::ExternalSerializeBuffer serializer(this->m_txData, sizeof(this->m_txData));
    Fw::SerializeStatus status = serializer.serializeFrom(data);
    FW_ASSERT(status == Fw::FW_SERIALIZE_OK);

    Fw::Buffer sendBuffer(
        this->m_txData,
        static_cast<Fw::Buffer::SizeType>(serializer.getSize())
    );
    return sendBuffer;
}

void AdcsUdpManager ::udpDataIn_handler(FwIndexType portNum, Fw::Buffer& buffer, const Drv::ByteStreamStatus& status) {
    auto deserializer = buffer.getDeserializer();
    U32 uuid = 1; // set for the ADCS data
    CubesatRef::PacketData payloadArray;
    Fw::SerializeStatus serStatus = deserializer.deserializeTo(uuid);
    for (FwIndexType i = 0; i < 15 && serStatus == Fw::FW_SERIALIZE_OK; ++i) {
      serStatus = deserializer.deserializeTo(payloadArray[i]);
    }
    Fw::String str;
    str.format("%" PRIu32, uuid);
    this->log_ACTIVITY_HI_print_sent_message_to_console(str);
    // Currently not doing anything with this data
    this->adcsDataOut_out(0, uuid, payloadArray); // port number is 0 bc only one port
    this->bufferReturnOut_out(0, buffer);
    this->log_ACTIVITY_HI_print_received_message(str);
}

}  // namespace CubesatRef
