// ======================================================================
// \title  FtuManager.cpp
// \author lauraf26846
// \brief  cpp file for FtuManager component implementation class
// ======================================================================

#include "CubesatRef/Components/FtuManager/FtuManager.hpp"

namespace Managers {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

FtuManager ::FtuManager(const char* const compName) : FtuManagerComponentBase(compName) {}

FtuManager ::~FtuManager() {}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

void FtuManager ::FTU_CUT_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, const Fw::On& cut) {
    const bool on = (cut == Fw::On::ON);
    if (this->isConnected_gpioSet_OutputPort(0)) {
        this->gpioSet_out(0, on ? Fw::Logic::HIGH : Fw::Logic::LOW);  // HIGH triggers the cut
    }
    if (on) {
        this->log_ACTIVITY_HI_FtuCutSignalSent();  // send event message
    }
    this->m_state = cut;  // update internal state
    this->tlmWrite_FtuState(this->m_state); // update telemetry
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

}  // namespace Managers
