module CubesatRef {

  @ Port for requesting packetization
  array PacketData = [15] U32
  port OutToPacketizer(
    uuid: U32   @< a unique device identifier
    data: PacketData @< The data to be transferred
  )
}