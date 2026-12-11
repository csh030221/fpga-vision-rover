# AI Vision EOD Tracked Robot with a RISC-V SoC on DE2, HuskyLens and DYNAMIXEL AX-12A Servos

A tracked robot that finds tagged cans, chooses a side or overhead grasp, and places each can beside its path. A **five-stage RISC-V processor on a Terasic DE2** runs the control loop. The camera supplies tag coordinates, and the robot makes its own steering and grasp decisions.

![Three-quarter view of the tracked robot with its gripper extended to the left above the blue chassis and black tracks](docs/rover.jpg)

**My role** — I worked across the FPGA design, embedded firmware, mechanical design and system integration. That included fitting the arm and camera to the chassis, linking the processor to the camera and nine servos, and testing the complete pickup cycle.

## Inside the design

| Engineering decision | Implementation |
| --- | --- |
| Run vision-guided control on a Cyclone II | The [processor](rtl/rv32/rv32_core.sv) shares a 16 KiB address space for code and data. Two synchronized [RAM copies](rtl/rv32/rv32_program_ram.sv) allow concurrent instruction fetch and data reads. |
| Keep serial timing independent of control software | The [SoC](rtl/de2_vision_soc.sv) exposes memory-mapped UARTs and a [DYNAMIXEL transaction engine](rtl/ax12a_motion.sv). Firmware polls status and submits commands. |
| Avoid reacting to one noisy frame | [Autonomy](firmware/autonomy.h) counts distinct frames, compares tag width against a taught stop reference and confirms arrival while stationary. |
| Pick up standing and lying cans | The median vertical position of the tag center selects one of two [arm paths](firmware/grasp_paths.h). The [gripper controller](firmware/manipulator.h) checks servo load and position before lifting. |
| Test the full control loop without the chassis | A [SystemVerilog testbench](tests/tag_patrol_tb.sv) runs the compiled C firmware on the processor RTL with a simulated camera, radio frames and actuator feedback. |

[Architecture, board interfaces and calibration](docs/system.md) · [Windows operator console](operator/OperatorConsole.cs) · [USB radio bridge](bridge/RadioBridge/RadioBridge.ino)

## Build and test

Run commands from the repository root. Use Python 3.9+ and a bare-metal RISC-V GCC toolchain with RV32I/ILP32 multilib support, including `objcopy` and `libgcc`. The default prefix is `riscv64-unknown-elf-`. Set `CROSS_COMPILE` to change it.

```sh
python build.py          # build/firmware.hex and build/firmware.mif
python build.py --fpga   # rebuild firmware, then compile the DE2 project
python tests/run.py      # rebuild firmware and run all four RTL scenarios
```

The FPGA build uses **Quartus II 13.0 SP1** with Cyclone II device support and `quartus_sh` on PATH. It writes `de2_vision_soc.sof` and `de2_vision_soc.pof` under `build/output_files/`. The simulation runner uses Verilator 5 with timing support, Make and a C++20 compiler in a POSIX environment. It does not need Quartus or a connected board.

On Windows, build the WinForms console and run its serial packet tests with the .NET Framework 4.x compiler.

```powershell
.\operator\build.ps1
```

The script produces `build/OperatorConsole.exe`. Tests use a mock transmitter and never open a serial port.

For the USB-to-radio bridge, select Arduino Leonardo in the Arduino IDE or compile with Arduino CLI and the Arduino AVR Boards package.

```sh
arduino-cli compile --fqbn arduino:avr:leonardo bridge/RadioBridge
```

## Verification

| Check | Result for this source snapshot |
| --- | --- |
| Firmware rebuild | GCC 13.4.0 generated 14,988 bytes before padding. All 4,096 words matched the project's reference image. |
| FPGA fit | 5,123 of 33,216 logic elements (15%) and 262,144 of 483,840 memory bits (54%) on EP2C35F672C6 |
| Timing | 50 MHz clock, slow-model setup slack +6.202 ns and hold slack +0.391 ns |
| RTL simulation | Four scenarios passed, including two automatic collection cycles, stops during approach and return, five-joint manual control and a ball pickup. |
| Console tests | Passed packet encoding, key release, stale input, stop priority and recovery checks. |
| Radio bridge | Compiled for Leonardo with Arduino AVR Boards 1.8.8. The sketch uses 4,450 bytes of flash and 324 bytes of static RAM. |
| JTAG tools | Verified a full RAM write, readback and status decode against a mock probe. |

**Hardware scope.** The team observed two consecutive pickups in each of three runs during development. Those runs preceded the current 190 mm calibration. The results above cover the exported source and simulated peripherals. Track slip, lighting and grip contact still require bench testing. The smallest stack margin observed in the automatic simulations was 112 bytes.

This is a supervised educational prototype for lightweight, tagged objects. Its timed turns and return path depend on the floor surface.
