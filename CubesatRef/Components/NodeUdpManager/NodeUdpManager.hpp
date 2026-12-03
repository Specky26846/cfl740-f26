// ======================================================================
// \title  NodeUdpManager.hpp
// \author ganymede
// \brief  hpp file for NodeUdpManager component implementation class
// ======================================================================

#ifndef CubesatRef_NodeUdpManager_HPP
#define CubesatRef_NodeUdpManager_HPP

#include "CubesatRef/Components/NodeUdpManager/NodeUdpManagerComponentAc.hpp"
#include <cstring>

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

    void parse(const U8* p, FwSizeType size);
    //! Handler implementation for udp_receive
    //!
    //! TODO
    void udp_receive_handler(FwIndexType portNum,  //!< The port number
                             Fw::Buffer& buffer,
                             const Drv::ByteStreamStatus& status) override;
};

}  // namespace CubesatRef

#endif
