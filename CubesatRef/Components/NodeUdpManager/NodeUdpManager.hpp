// ======================================================================
// \title  NodeUdpManager.hpp
// \author ganymede
// \brief  hpp file for NodeUdpManager component implementation class
// ======================================================================

#ifndef CubesatRef_NodeUdpManager_HPP
#define CubesatRef_NodeUdpManager_HPP

#include "CubesatRef/Components/NodeUdpManager/NodeUdpManagerComponentAc.hpp"
#include <cstring>
#include <Fw/Types/BasicTypes.hpp>
#include <vector>
#include <fstream>
#include <string>

namespace CubesatRef {

class NodeUdpManager final : public NodeUdpManagerComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct NodeUdpManager object
    NodeUdpManager(const char* const compName  //!< The component name
    );

    //! Destroy NodeUdpManager object
    ~NodeUdpManager();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------
    static constexpr FwSizeType HEADER_SIZE = 7;

    U16  m_lastSeq;
    bool m_haveSeq;

    // Stuff for the image capturing
    bool m_active = false;
    U16  m_imgId = 0, m_cnt = 0, m_received = 0;
    std::vector<std::vector<U8>> m_chunks;
    std::vector<bool>            m_have;
    std::string m_photoDir = "/home/cfl740/Desktop/node_photos";

    void parse(const U8* p, FwSizeType size);
    //! Handler implementation for udp_receive
    //!
    //! TODO
    void udp_receive_handler(FwIndexType portNum,  //!< The port number
                             Fw::Buffer& buffer,
                             const Drv::ByteStreamStatus& status) override;

    bool addChunk(const U8* payload, U32 len, std::vector<U8>& out, U16& imgIdOut);
    bool saveImage(const std::string& path, const std::vector<U8>& image);
};

}  // namespace CubesatRef

#endif
