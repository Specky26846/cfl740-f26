// ======================================================================
// \title  FtuManager.cpp
// \author lauraf26846
// \brief  cpp file for FtuManager component implementation class
// ======================================================================

#include "CubesatRef/Components/FtuManager/FtuManager.hpp"
#include "Os/Task.hpp"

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
    if (cut == Fw::On::ON) {
        // Drive the pin HIGH, hold it for FTU_CUT_HOLD_SECONDS, then release.
        // FtuManager is active, so this delay only blocks this component's own thread
        this->setPin(Fw::Logic::HIGH);
        this->m_state = Fw::On::ON;
        this->tlmWrite_FtuState(this->m_state);
        this->log_ACTIVITY_HI_FtuCutSignalSent();

        Os::Task::delay(Fw::TimeInterval(FTU_CUT_HOLD_SECONDS, 0));
    }

    // OFF command, or the end of the hold time: drive the pin LOW
    this->setPin(Fw::Logic::LOW);
    this->m_state = Fw::On::OFF;
    this->tlmWrite_FtuState(this->m_state);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FtuManager ::setPin(Fw::Logic level) {
    if (!this->isConnected_gpioSet_OutputPort(0)) {
        this->log_WARNING_HI_FtuGpioNotConnected();
        return;
    }
    const Drv::GpioStatus status = this->gpioSet_out(0, level);
    if (status != Drv::GpioStatus::OP_OK) {
        this->log_WARNING_HI_FtuGpioWriteFailed(status);
    }
}

}  // namespace Managers
