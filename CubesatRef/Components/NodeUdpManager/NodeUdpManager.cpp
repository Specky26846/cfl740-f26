// ======================================================================
// \title  NodeUdpManager.cpp
// \author ganymede
// \brief  cpp file for NodeUdpManager component implementation class
// ======================================================================

#include "CubesatRef/Components/NodeUdpManager/NodeUdpManager.hpp"
#include <Fw/Log/LogString.hpp>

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
        case 0:  
        {
            // U32 from the Pico's testUdp command
            if (len == 4) {
                const U32 v = (U32(payload[0]) << 24) | (U32(payload[1]) << 16) |
                              (U32(payload[2]) << 8)  |  U32(payload[3]);
                this->log_ACTIVITY_HI_ReceivedU32(v, seq);
            } else {
                this->log_WARNING_HI_BadPacket(Fw::LogStringArg("type 0 wrong size"));
            }
            break;
        }
        case 1: {
                std::vector<U8> image;
                U16 imgId = 0;
                if (this->addChunk(payload, len, image, imgId)) {
                    const Fw::Time now = this->getTime();

                    char name[96];
                    snprintf(name, sizeof(name), "photo_%u_%lu_%06lu.jpg",
                            static_cast<unsigned>(imgId),
                            static_cast<unsigned long>(now.getSeconds()),
                            static_cast<unsigned long>(now.getUSeconds()));

                    const std::string path = this->m_photoDir + "/" + name;
                    if (!saveImage(path, image)) {
                        this->log_WARNING_HI_BadPacket(Fw::LogStringArg("image save failed"));
                    }
                }
                break;
            }
        case 2:
        {
            if (len == 4) {
            const U32 bits = (U32(payload[0]) << 24) | (U32(payload[1]) << 16) |
                             (U32(payload[2]) << 8)  |  U32(payload[3]);
            F32 temp;
            memcpy(&temp, &bits, sizeof(temp));
            this->nodeTempOut_out(0, temp);
            this->log_ACTIVITY_HI_RecievedTemp(temp, seq);
            } else {
                this->log_WARNING_HI_BadPacket(Fw::LogStringArg("type 2 wrong size"));
            }
            break;
        }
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

bool NodeUdpManager::addChunk(const U8* payload, U32 len, std::vector<U8>& out, U16& imgIdOut) {
        if (len < 6) return false;

        const U16 imgId = (U16(payload[0]) << 8) | payload[1];
        const U16 idx   = (U16(payload[2]) << 8) | payload[3];
        const U16 cnt   = (U16(payload[4]) << 8) | payload[5];
        if (cnt == 0 || idx >= cnt) return false;

        // New image (or first ever): reset
        if (!m_active || imgId != m_imgId || cnt != m_cnt) {
            m_active   = true;
            m_imgId    = imgId;
            m_cnt      = cnt;
            m_received = 0;
            m_chunks.assign(cnt, std::vector<U8>());
            m_have.assign(cnt, false);
        }

        // Ignore duplicates
        if (!m_have[idx]) {
            m_chunks[idx].assign(payload + 6, payload + len);
            m_have[idx] = true;
            ++m_received;
        }

        if (m_received < m_cnt) return false;

        // Complete: concatenate in index order
        out.clear();
        for (U16 i = 0; i < m_cnt; ++i) {
            out.insert(out.end(), m_chunks[i].begin(), m_chunks[i].end());
        }
        imgIdOut = m_imgId;
        m_active = false;   // ready for the next image
        return true;
    }

    bool NodeUdpManager::saveImage(const std::string& path, const std::vector<U8>& image) {
        std::ofstream file(path, std::ios::binary);   // binary mode is important
        if (!file) return false;

        file.write(reinterpret_cast<const char*>(image.data()), image.size());
        return file.good();
    }

}  // namespace CubesatRef
