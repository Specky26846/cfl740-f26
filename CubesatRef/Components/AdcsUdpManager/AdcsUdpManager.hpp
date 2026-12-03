// ======================================================================
// \title  AdcsUdpManager.hpp
// \author ganymede
// \brief  hpp file for AdcsUdpManager component implementation class
// ======================================================================

#ifndef CubesatRef_AdcsUdpManager_HPP
#define CubesatRef_AdcsUdpManager_HPP

#include "CubesatRef/Components/AdcsUdpManager/AdcsUdpManagerComponentAc.hpp"

namespace CubesatRef {

class AdcsUdpManager final : public AdcsUdpManagerComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct AdcsUdpManager object
    AdcsUdpManager(const char* const compName  //!< The component name
    );

    //! Destroy AdcsUdpManager object
    ~AdcsUdpManager();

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
