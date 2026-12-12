module Types {
@ defines common data types used by multiple components

    @ 3D vector for geometric data (acceleration, rotation, magnetic field)
    struct GeometricVector3 {
        x: F32
        y: F32
        z: F32
    }

        @ One IMU sample (accel in g, gyro in deg/s, temp in C)
    struct ImuData {
        accel: GeometricVector3
        gyro: GeometricVector3
        temp: F32
    }

    @ One pass over the PDU board (volts, amps, C)
    struct PowerData {
        vbattRawV: F32
        vbattRawI: F32
        v3v3: F32
        i3v3: F32
        v5v0: F32
        i5v0: F32
        vbattV: F32
        vbattI: F32
        temp3v3Reg: F32
        temp5v0Reg: F32
    }

    @ Latest GPS fix (degrees, m, m/s)
    struct GpsData {
        latitude: F64
        longitude: F64
        altitude: F32
        groundSpeed: F32
        numSatellites: U8
    }

    struct SystemData {
        rebootCount: U32
    }

    struct NodeData {
        temperature: F32
    }
    
    struct AdcsData {
        @ quaternion
        q0: F32
        q1: F32
        q2: F32
        q3: F32

        @ sun vector
        sunX: F32
        sunY: F32
        sunZ: F32
    }

    @ Latest pose from one AprilTag
    struct TagPose {
        tagId: U16

        @ Time the pose was calculated in seconds
        timestamp: U32

        @ Whether the latest image produced a pose
        valid: bool

        @ Position in meters
        tx: F32
        ty: F32
        tz: F32

        @ Rotation matrix
        r11: F32
        r12: F32
        r13: F32
        r21: F32
        r22: F32
        r23: F32
        r31: F32
        r32: F32
        r33: F32
    }

}

module Managers {
@ defines port types for managers to send data to PacketBuilder

    @ Health status reported by a component to SystemManager each tick.
    @ healthy = true means the component is operating normally.
    @ healthy = false means a fault was detected (e.g. I2C read failure)
    port ComponentHealth(healthy: bool)

    @ Latest sensor readings pushed from each manager to PacketBuilder
    port ImuSample(data: Types.ImuData)
    port MagSample(data: Types.GeometricVector3)
    port TempSample(temperature: F32)
    port PduSample(data: Types.PowerData)
    port GpsSample(data: Types.GpsData)
    port CameraEnable(enabled: bool)

    @ Data from SystemManager to PacketBuilder
    port SystemSample(data: Types.SystemData)

    @ Path to a completed image that is ready to read
    port ImageFile(imagePath: string size 512)

    @ Send a pose estimate to PacketBuilder
    port PoseSample(data: Types.TagPose)

    @ Send the latest quaternion + sun vector to PacketBuilder
    port AdcsSample(data: Types.AdcsData)

}

module CubesatRef {
    @ Latest readings from NodeUdpManager to PacketBuilder
    port NodeSample(data: Types.NodeData)
}
