// ======================================================================
// \title  UdpManager.cpp
// \author ganymede
// \brief  cpp file for UdpManager component implementation class
// ======================================================================

#include "CubesatRef/Components/UdpManager/UdpManager.hpp"

namespace CubesatRef {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

UdpManager ::UdpManager(const char* const compName) : UdpManagerComponentBase(compName) {}

UdpManager ::~UdpManager() {}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------

void UdpManager ::receive_from_other_components_handler(FwIndexType portNum,
                                                        U32 uuid,
                                                        const CubesatRef::PacketData& data) {
    // TODO
    Fw::Buffer toSend = packetize(data);    // Packetize the data to be sent
    //Fw::String str;
    //str.format("%" PRIu32, data[0]);
    //this->log_ACTIVITY_HI_print_sent_message_to_console(str);
    Drv::ByteStreamStatus status = this->sendUdp_out(0, toSend);
}

Fw::Buffer UdpManager::packetize(const CubesatRef::PacketData& data)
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

void UdpManager ::udpDataIn_handler(FwIndexType portNum, Fw::Buffer& buffer, const Drv::ByteStreamStatus& status) {
    // TODO
    auto deserializer = buffer.getDeserializer();
    U32 uuid = 0;
    CubesatRef::PacketData payloadArray;
    Fw::SerializeStatus serStatus = deserializer.deserializeTo(uuid);
    for (FwIndexType i = 0; i < 15 && serStatus == Fw::FW_SERIALIZE_OK; ++i) {
      serStatus = deserializer.deserializeTo(payloadArray[i]);
    }
    Fw::String str;
    str.format("%" PRIu32, uuid);
    this->log_ACTIVITY_HI_print_sent_message_to_console(str);
    // Currently not doing anything with this data

    this->bufferReturnOut_out(0, buffer);
}

}  // namespace CubesatRef
