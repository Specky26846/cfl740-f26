// ======================================================================
// \title  AdcsManager.hpp
// \author lauraf26846
// \brief  hpp file for AdcsManager component implementation class
// ======================================================================

#ifndef Managers_AdcsManager_HPP
#define Managers_AdcsManager_HPP

#include "CubesatRef/Components/AdcsManager/AdcsManagerComponentAc.hpp"

namespace Managers {

class AdcsManager final : public AdcsManagerComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct AdcsManager object
    AdcsManager(const char* const compName  //!< The component name
    );

    //! Destroy AdcsManager object
    ~AdcsManager();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    //! Handler implementation for command pullData
    //!
    //! TODO
    void pullData_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                             U32 cmdSeq            //!< The command sequence number
                             ) override;
    
    void dataIn_handler(FwIndexType portNum, U32 uuid, const CubesatRef::PacketData& data) override;
};

}  // namespace Managers

#endif
