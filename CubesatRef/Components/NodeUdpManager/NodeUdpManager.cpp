// ======================================================================
// \title  NodeUdpManager.cpp
// \author ganymede
// \brief  cpp file for NodeUdpManager component implementation class
// ======================================================================

#include "CubesatRef/Components/NodeUdpManager/NodeUdpManager.hpp"

namespace CubesatRef {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

NodeUdpManager ::NodeUdpManager(const char* const compName) : NodeUdpManagerComponentBase(compName), m_lastSeq(0), m_haveSeq(false) {}

NodeUdpManager ::~NodeUdpManager() {}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------
void NodeUdpManager::parse(const U8* p, FwSizeType size) {
    if (size < HEADER_SIZE) {
        this->log_WARNING_HI_BadPacket(Fw::LogStringArg("runt packet"));
        return;
    }

    // Big-endian, mirroring how the Pico packs it
    const U8  msgType = p[0];
    const U16 seq     = static_cast<U16>((U16(p[1]) << 8) | p[2]);
    const U32 len     = (U32(p[3]) << 24) | (U32(p[4]) << 16) |
                        (U32(p[5]) << 8)  |  U32(p[6]);
    const U8* payload = p + HEADER_SIZE;

    if (len != size - HEADER_SIZE) {
        this->log_WARNING_HI_BadPacket(Fw::LogStringArg("length mismatch"));
        return;
    }

    // Loss detection (U16 wraps naturally)
    if (this->m_haveSeq) {
        const U16 expected = static_cast<U16>(this->m_lastSeq + 1);
        if (seq != expected) {
            this->log_WARNING_LO_SequenceGap(expected, seq);
        }
    }
    this->m_lastSeq = seq;
    this->m_haveSeq = true;

    switch (msgType) {
        case 0:  // U32 from the Pico's testUdp command
            if (len == 4) {
                const U32 v = (U32(payload[0]) << 24) | (U32(payload[1]) << 16) |
                              (U32(payload[2]) << 8)  |  U32(payload[3]);
                this->log_ACTIVITY_HI_ReceivedU32(v, seq);
            } else {
                this->log_WARNING_HI_BadPacket(Fw::LogStringArg("type 0 wrong size"));
            }
            break;
        case 2:
            if (len == 4) {
            const U32 bits = (U32(payload[0]) << 24) | (U32(payload[1]) << 16) |
                             (U32(payload[2]) << 8)  |  U32(payload[3]);
            F32 temp;
            memcpy(&temp, &bits, sizeof(temp));
            this->log_ACTIVITY_HI_RecievedTemp(temp, seq);
            } else {
                this->log_WARNING_HI_BadPacket(Fw::LogStringArg("type 2 wrong size"));
            }
            break;
        case 1:  // test pattern / image chunks
        default:
            this->log_ACTIVITY_LO_ReceivedBlob(msgType, seq, len);
            // Hand payload/len to whatever consumes it (file writer, etc.)
            break;
    }
}

void NodeUdpManager ::udp_receive_handler(FwIndexType portNum,
                                          Fw::Buffer& buffer,
                                          const Drv::ByteStreamStatus& status) {
    // TODO
    if (status == Drv::ByteStreamStatus::OP_OK) {
        this->parse(buffer.getData(), buffer.getSize());
    }
    this->bufferDeallocate_out(0, buffer);   // always return it
}

}  // namespace CubesatRef
