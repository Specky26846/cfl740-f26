// ======================================================================
// \title  UdpManager.hpp
// \author ganymede
// \brief  hpp file for UdpManager component implementation class
// ======================================================================

#ifndef CubesatRef_UdpManager_HPP
#define CubesatRef_UdpManager_HPP

#include "CubesatRef/Components/UdpManager/UdpManagerComponentAc.hpp"
#include <cstring>

namespace CubesatRef {

class UdpManager final : public UdpManagerComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct UdpManager object
    UdpManager(const char* const compName  //!< The component name
    );

    //! Destroy UdpManager object
    ~UdpManager();

    
  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------


    static constexpr FwSizeType HEADER_SIZE = 7;

    U16  m_lastSeq;
    bool m_haveSeq;

    void parse(const U8* p, FwSizeType size);
    void udp_receive_handler(FwIndexType portNum,  //!< The port number
                             Fw::Buffer& buffer,
                             const Drv::ByteStreamStatus& status) override;
};

}  // namespace CubesatRef

#endif
