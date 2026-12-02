// ======================================================================
// \title  AdcsManager.cpp
// \author lauraf26846
// \brief  cpp file for AdcsManager component implementation class
// ======================================================================

#include "CubesatRef/Components/AdcsManager/AdcsManager.hpp"

namespace Managers {

// ----------------------------------------------------------------------
// Component construction and destruction
// ----------------------------------------------------------------------

AdcsManager ::AdcsManager(const char* const compName) : AdcsManagerComponentBase(compName) {}

AdcsManager ::~AdcsManager() {}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

void AdcsManager ::pullData_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    // TODO
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void AdcsManager ::dataIn_handler(FwIndexType portNum, U32 uuid, const CubesatRef::PacketData& data){

}

}  // namespace Managers
