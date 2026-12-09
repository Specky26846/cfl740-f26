// ======================================================================
// \title  FtuManager.hpp
// \author lauraf26846
// \brief  hpp file for FtuManager component implementation class
// ======================================================================

#ifndef Managers_FtuManager_HPP
#define Managers_FtuManager_HPP

#include "CubesatRef/Components/FtuManager/FtuManagerComponentAc.hpp"

namespace Managers {

class FtuManager final : public FtuManagerComponentBase {
  public:
    // ----------------------------------------------------------------------
    // Component construction and destruction
    // ----------------------------------------------------------------------

    //! Construct FtuManager object
    FtuManager(const char* const compName  //!< The component name
    );

    //! Destroy FtuManager object
    ~FtuManager();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------
    Fw::On m_state = Fw::On::OFF;
    
    //! Handler implementation for command FTU_CUT
    //!
    //! TODO
    void FTU_CUT_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                            U32 cmdSeq,           //!< The command sequence number
                            const Fw::On& cut) override;
};

}  // namespace Managers

#endif
