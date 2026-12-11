#!/usr/bin/env python3
"""
ground_bridge.py - LoRa <-> TCP bridge between the F' GDS and the flight RadioManager.

One Raspberry Pi with an Adafruit RFM96 (433 MHz) LoRa Radio Bonnet does both directions:

    GDS --TCP--> bridge --> cut stream into CCSDS TC frames --> LoRa (to=FLIGHT, from=GROUND)
    GDS <--TCP-- bridge <-- keep only from == FLIGHT        <-- LoRa (RadioHead header stripped)

The GDS connects to this script as if it were the flight software:
    fprime-gds -n --dictionary <dict.json> --ip-client --ip-address <this-pi-ip> --ip-port 50000

Radio settings below MUST match the flight RadioManager parameters (FREQUENCY_HZ, SPREADING_FACTOR,
BANDWIDTH, CODING_RATE) and its RadioHead addresses (RH_ADDR_FLIGHT / RH_ADDR_GROUND).

Requires (on the ground Pi):
    pip install adafruit-circuitpython-rfm9x     (pulls in Adafruit Blinka)
"""

import select
import socket
import time

import board
import busio
from digitalio import DigitalInOut

import adafruit_rfm9x

# ----------------------------------------------------------------------------------------------
# Configuration - keep in sync with the flight side
# ----------------------------------------------------------------------------------------------

# Radio (must match flight parameters)
FREQUENCY_MHZ = 437.075          # FREQUENCY_HZ = 437000000
SPREADING_FACTOR = 7           # SPREADING_FACTOR = 7
SIGNAL_BANDWIDTH_HZ = 125000   # BANDWIDTH index 7 = 125 kHz
CODING_RATE = 5                # CODING_RATE 1 = 4/5  (Adafruit uses the denominator: 5..8)
ENABLE_CRC = True              # flight sets RxPayloadCrcOn
TX_POWER_DBM = 13              # bench value; PA_BOOST range on the bonnet is 5..23

# RadioHead addresses (must match RH_ADDR_* in RadioManager.hpp)
ADDR_FLIGHT = 0x01
ADDR_GROUND = 0x02

# LoRa / framing limits
RH_HEADER_LEN = 4
MAX_FRAME_LEN = 251            # 255-byte LoRa payload minus the 4-byte RadioHead header

# TCP server for the GDS
TCP_HOST = "0.0.0.0"
TCP_PORT = 50000

# The F' GDS TCP adapter may send this keepalive text on the socket; it is not a frame.
GDS_KEEPALIVE = b"sitting well"

# How long each radio receive poll waits (seconds). Shorter = uplink sent sooner.
RX_POLL_TIMEOUT_S = 0.1

# CCSDS TC frame primary header is 5 bytes; the length field holds (total frame length - 1)
TC_HEADER_LEN = 5


# ----------------------------------------------------------------------------------------------
# Radio
# ----------------------------------------------------------------------------------------------

def setup_radio():
    """Initialize the RFM96 on the LoRa Radio Bonnet (CS = CE1, RST = GPIO25)."""
    cs = DigitalInOut(board.CE1)
    reset = DigitalInOut(board.D25)
    spi = busio.SPI(board.SCK, MOSI=board.MOSI, MISO=board.MISO)

    rfm9x = adafruit_rfm9x.RFM9x(spi, cs, reset, FREQUENCY_MHZ)

    # Set everything explicitly - do not rely on library defaults
    rfm9x.spreading_factor = SPREADING_FACTOR
    rfm9x.signal_bandwidth = SIGNAL_BANDWIDTH_HZ
    rfm9x.coding_rate = CODING_RATE
    rfm9x.enable_crc = ENABLE_CRC
    rfm9x.tx_power = TX_POWER_DBM

    # RadioHead addressing: we are the ground node, we send to the flight node
    rfm9x.node = ADDR_GROUND
    rfm9x.destination = ADDR_FLIGHT

    print(
        f"[radio] {FREQUENCY_MHZ} MHz, SF{rfm9x.spreading_factor}, "
        f"BW {rfm9x.signal_bandwidth} Hz, CR 4/{rfm9x.coding_rate}, "
        f"CRC {'on' if rfm9x.enable_crc else 'off'}, {rfm9x.tx_power} dBm, "
        f"node 0x{ADDR_GROUND:02X} -> 0x{ADDR_FLIGHT:02X}"
    )
    return rfm9x


# ----------------------------------------------------------------------------------------------
# Uplink: cut the GDS byte stream into whole TC frames
# ----------------------------------------------------------------------------------------------

def extract_tc_frames(buffer):
    """
    Pull complete CCSDS TC frames off the front of `buffer` (a bytearray, modified in place).

    TC primary header (5 bytes):
        byte 0: version(2) bypass(1) control(1) spare(2) SCID[9:8](2)
        byte 1: SCID[7:0]
        byte 2: VCID(6) frame_length[9:8](2)
        byte 3: frame_length[7:0]
        byte 4: frame sequence number
    frame_length field = total frame length in bytes - 1

    Returns a list of frames (bytes). Incomplete trailing data stays in `buffer`.
    """
    frames = []

    # Drop any GDS keepalive text that ended up in the stream
    while True:
        idx = buffer.find(GDS_KEEPALIVE)
        if idx < 0:
            break
        del buffer[idx:idx + len(GDS_KEEPALIVE)]

    while len(buffer) >= TC_HEADER_LEN:
        version = buffer[0] >> 6
        frame_len = (((buffer[2] & 0x03) << 8) | buffer[3]) + 1

        # Not a plausible TC frame start: drop one byte and try to resync
        if version != 0 or frame_len < TC_HEADER_LEN:
            del buffer[0]
            continue

        if len(buffer) < frame_len:
            break  # wait for the rest of this frame

        frame = bytes(buffer[:frame_len])
        del buffer[:frame_len]

        if frame_len > MAX_FRAME_LEN:
            print(f"[uplink] DROPPED {frame_len}-byte TC frame (max {MAX_FRAME_LEN} per LoRa packet)")
            continue

        frames.append(frame)

    return frames


# ----------------------------------------------------------------------------------------------
# Main loop
# ----------------------------------------------------------------------------------------------

def serve_client(conn, rfm9x):
    """Bridge one connected GDS until it disconnects."""
    conn.setblocking(False)
    uplink_buffer = bytearray()
    up_count = 0
    down_count = 0

    while True:
        # ---- Uplink: GDS -> radio ------------------------------------------------------------
        readable, _, _ = select.select([conn], [], [], 0)
        if readable:
            try:
                data = conn.recv(4096)
            except (BlockingIOError, InterruptedError):
                data = None
            except ConnectionResetError:
                data = b""

            if data == b"":
                print("[tcp] GDS disconnected")
                return

            if data:
                uplink_buffer.extend(data)
                for frame in extract_tc_frames(uplink_buffer):
                    ok = rfm9x.send(frame, keep_listening=True,
                                    destination=ADDR_FLIGHT, node=ADDR_GROUND)
                    up_count += 1
                    print(f"[uplink #{up_count}] {len(frame)} bytes "
                          f"{'sent' if ok else 'SEND TIMEOUT'}: {frame[:16].hex(' ')}"
                          f"{' ...' if len(frame) > 16 else ''}")

        # ---- Downlink: radio -> GDS ----------------------------------------------------------
        packet = rfm9x.receive(keep_listening=True, with_header=True, timeout=RX_POLL_TIMEOUT_S)
        if packet is None:
            continue

        if len(packet) <= RH_HEADER_LEN:
            print(f"[downlink] ignored {len(packet)}-byte packet (header only)")
            continue

        sender = packet[1]
        if sender != ADDR_FLIGHT:
            print(f"[downlink] ignored packet from 0x{sender:02X} (not flight)")
            continue

        frame = bytes(packet[RH_HEADER_LEN:])

        # RAP beacons (sync AB CD) are for MIDAS, not the F' GDS.
        # A CCSDS TM frame can never start with 0xAB (its version bits must be 00).
        if frame[:2] == b"\xab\xcd":
            print(f"[beacon] {len(frame)} bytes, RSSI {rfm9x.last_rssi} dBm, SNR {rfm9x.last_snr} dB")
            continue

        down_count += 1
        print(f"[downlink #{down_count}] {len(frame)} bytes, "
              f"RSSI {rfm9x.last_rssi} dBm, SNR {rfm9x.last_snr} dB")

        try:
            conn.sendall(frame)
        except (BrokenPipeError, ConnectionResetError):
            print("[tcp] GDS disconnected while sending")
            return


def main():
    rfm9x = setup_radio()

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((TCP_HOST, TCP_PORT))
    server.listen(1)
    print(f"[tcp] waiting for GDS on {TCP_HOST}:{TCP_PORT} ...")

    try:
        while True:
            conn, addr = server.accept()
            print(f"[tcp] GDS connected from {addr[0]}:{addr[1]}")
            try:
                serve_client(conn, rfm9x)
            finally:
                conn.close()
            print(f"[tcp] waiting for GDS on {TCP_HOST}:{TCP_PORT} ...")
    except KeyboardInterrupt:
        print("\n[bridge] stopped")
    finally:
        server.close()


if __name__ == "__main__":
    main()
