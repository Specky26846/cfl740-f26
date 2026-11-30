// ======================================================================
// \title  UdpManager.hpp
// \author ganymede
// \brief  hpp file for UdpManager component implementation class
// ======================================================================

#ifndef CubesatRef_UdpManager_HPP
#define CubesatRef_UdpManager_HPP

#include "CubesatRef/Components/UdpManager/UdpManagerComponentAc.hpp"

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

    U8 m_txData[PacketData::SERIALIZED_SIZE]; // Used to store data for the 

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for receive_from_other_components
    void receive_from_other_components_handler(FwIndexType portNum,                //!< The port number
                                               U32 uuid,                           //!< a unique device identifier
                                               const CubesatRef::PacketData& data  //!< The data to be transferred
                                               ) override;

    //! Handler implementation for udpDataIn
    void udpDataIn_handler(FwIndexType portNum,  //!< The port number
                           Fw::Buffer& buffer,
                           const Drv::ByteStreamStatus& status) override;

    Fw::Buffer packetize(const CubesatRef::PacketData& data);
};

}  // namespace CubesatRef

#endif
