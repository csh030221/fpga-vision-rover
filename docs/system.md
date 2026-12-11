# How the rover makes a pickup

[Back to the project](../README.md)

```mermaid
flowchart LR
    PC["Windows console"] --> USB["Leonardo + radio"]
    USB -->|57,600 baud| RC
    CAM["HuskyLens"] <-->|9,600 baud| UART
    subgraph DE2["DE2 · Cyclone II · 50 MHz"]
        CPU["RV32 core<br/>IF → ID → EX → MEM → WB"]
        RAM["16 KiB shared memory<br/>two physical read copies"]
        CPU -->|fetch| RAM
        CPU <-->|data| RAM
        CPU <--> BUS["Memory-mapped I/O"]
        BUS <--> UART["Camera UART"]
        RC["Radio RX"] --> BUS
        BUS <--> AX["AX-12A packet engine"]
        JTAG["JTAG loader"] <-->|CPU held| RAM
    end
    AX <-->|1 Mbaud| SH["Level translation + half-duplex shield"]
    SH <--> ACT["4 track motors + 5 arm servos"]
```

The [pipeline](../rtl/rv32/rv32_core.sv) stalls on unresolved register dependencies and bypasses writeback data to decode. Each write updates both M4K memory copies. This costs 32 KiB of physical storage for 16 KiB of software-visible memory. The [linker script](../firmware/linker.ld) reserves at least 1,184 bytes for stack growth.

## From a camera frame to a motor command

1. **Teach.** Set the HuskyLens to Tag Recognition and serial 9,600 baud. Enable multiple learning for IDs 1–3. Select an ID in the console. For a new tag, show just that marker near the image center and press **T** to register it. For a known ID, place the object at the intended stop point and press **T** to collect the reference. The firmware stores median X, Y and width using at least 20 valid observations in 60 frames.
2. **Patrol.** **A** drives slowly when the path appears clear. At least 10 of 30 distinct camera frames must contain an eligible tag before tracking begins. The widest eligible tag wins within a frame. Multiple boxes still count as one vote. Use equal-size tags and calibrate every ID in view.
3. **Approach.** The controller uses mean X and width over 20-frame windows. It needs five valid samples to steer and can carry partial votes into a subsequent window. Width below the taught value requests forward motion. Width above the reference by more than three pixels requests reverse. **P** previews alignment and stopping without picking up the object. It can move the chassis.
4. **Confirm and choose a grasp.** Two stationary windows each need at least 15 aligned, in-range samples and a valid final sample. The median center Y from the final window selects side grasp at Y ≤ 120 or overhead grasp at Y > 120. Overhead pickup also requires recentering at X = 160 ± 8 pixels.
5. **Grasp and place.** The arm follows [joint waypoints](../firmware/grasp_paths.h) with eased motion. From the nominal 190 mm stop, the final timed approach lasts 2.3 s for a standing can or 4.7 s for a lying can. The gripper checks position and requires three consecutive load readings at or above 130 or 120 respectively. The base then pivots right, advances, releases, reverses and restores its heading before patrolling again.

The 190 mm reference is measured from the lens face to the can axis. Tag width estimates range only for a fixed marker size and comparable viewing angles. Servo load is an indirect contact signal. Track travel and pivots use elapsed time, so slip can accumulate across cycles. Retune [camera and travel settings](../firmware/autonomy.h) and [grip settings](../firmware/manipulator.h) for different hardware.

## Board connections

Directions are relative to the FPGA. The [Quartus assignments](../fpga/de2_vision_soc.qsf) target the original DE2 with 3.3 V LVTTL I/O.

| JP2 pins | FPGA signals in pin order | Interface |
| --- | --- | --- |
| 1, 2, 3 | `DXL_TX`, `DXL_RX`, `DXL_TX_EN` | Level shifter and DYNAMIXEL Shield, half-duplex TTL Protocol 1.0 |
| 4, 5 | `CAM_TX`, `CAM_RX` | HuskyLens RX and TX |
| 6, 7 | `ZIG_RX`, `ZIG_TX` | Radio TX and RX. The [PC bridge](../bridge/RadioBridge/RadioBridge.ino) sends commands only. |

The prototype uses separate supplies for the board and servos with a common signal ground. Keep 5 V signals off the DE2 GPIO. Left track IDs are 2 and 4. Right track IDs are 1 and 3. The arm uses IDs 8, 7, 6, 15 and 9 for shoulder, elbow, tilt, wrist roll and gripper.

## CPU interface and diagnostics

The firmware polls the [register map](../rtl/de2_vision_soc.sv) at `0x10000000`. Offsets below are in bytes.

| Offset | Purpose |
| --- | --- |
| `0x00`, `0x04`, `0x08` | Camera status, byte I/O and millisecond timer |
| `0x10` | Firmware state LEDs |
| `0x14`, `0x18`, `0x3C` | Servo payload, command/status and last readback |
| `0x20` to `0x30` | Radio receive status, input, timestamp, errors and interface ID |
| `0x34`, `0x38` | Radio transmit status and data |

The [console](../operator/OperatorConsole.cs) displays outgoing commands. **3** prepares the arm from its supported, indexed neutral pose. **1** and **2** trigger the manual side and overhead sequences. **4** or **Space** requests a software stop. **R** returns to idle before the next **3**. Keep the work area clear and motor power independently accessible. Radio commands and CPU reset cannot guarantee a physical stop.

With the robot already stationary, the arm supported and **SW17 ON**, a USB-Blaster can access the in-system RAM of a configured board. Use the matching HEX to read the previous run before replacing the firmware.

```sh
quartus_stp -t tools/read_status.tcl build/firmware.hex
quartus_stp -t tools/load_firmware.tcl build/firmware.hex
```

The first command reads diagnostics. The second replaces and verifies RAM, including calibration data. **SW17 OFF** restarts execution at address zero. **KEY0** resets the CPU. A power cycle or full RAM reload clears the taught stop references even if the camera retains its tag IDs.
