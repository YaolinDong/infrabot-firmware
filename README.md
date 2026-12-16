# InfraBot Firmware

English · [简体中文](README.zh-CN.md)

STM32H743 firmware for the InfraBot H7C seven-axis arm, with a 1 kHz motor loop, onboard touchscreen and Ethernet SDK interface.

![InfraBot H7C at its zero configuration](docs/images/h7c.png)

## Hardware and control

- Fire H743 Challenger V2 with LAN8720A Ethernet, SDRAM and a 4.3-inch 480×272 or 5-inch 800×480 RGB touch panel. [4.3-inch baseboard](https://github.com/YaolinDong/infrabot-pcb-4p3)
- Seven Damiao CAN FD joints and an optional J8 gripper. The controller combines the [H7C bare-arm model](https://github.com/YaolinDong/infrabot-description) with the applied tool’s TCP and payload parameters.
- Joint and Cartesian RT/NRT commands, local inverse kinematics, gravity compensation, impedance and admittance control. The LCD shows drive status, network configuration and a 3D arm view. Signed A/B updates support trial boot and rollback.

## Tool profiles and calibration in [v0.3.1](https://github.com/YaolinDong/infrabot-firmware/releases/tag/v0.3.1)

Open **Settings → Tools** on the 4.3-inch panel or **SETTINGS** on the 5-inch panel. Save up to eight named tools, estimate mass and center of mass, and teach the tool center point (TCP) using 4–9 poses. You can calibrate orientation separately and preview the TCP axes and center of mass in 3D. The firmware keeps the H7C bare-arm model and applies the selected tool at runtime.

**Tapping “Start identification” moves the arm automatically.** Check clearance for the entire path, including the folded zero pose. Read the [calibration guide](docs/lcd.md#工具负载辨识与-tcp-标定) before starting. The [signed update](https://github.com/YaolinDong/infrabot-firmware/releases/download/v0.3.1/infrabot_firmware.ifw) uses protocol 1.2.

## PC Cartesian control

**Check your firmware and SDK before switching modes.** With released firmware v0.3.0 and SDK 0.2.1, a nonzero TCP can make a Cartesian hold command move the tool. Avoid PC Cartesian modes with this combination. SDK versions 0.2.2 and 0.2.3 refuse PC Cartesian entry on v0.3.0 because that firmware cannot report the selected TCP.

Use firmware v0.3.1 with [SDK v0.2.3](https://github.com/YaolinDong/infrabot-sdk/releases/tag/v0.2.3) and protocol 1.2. SDK 0.2.2 introduced the tool API. Identify the payload and calibrate TCP position and orientation on the [controller screen](docs/lcd.md#工具负载辨识与-tcp-标定). Use the SDK to [read, edit and switch tool profiles](https://github.com/YaolinDong/infrabot-sdk/blob/v0.2.3/docs/tools.md).

Before entering a PC Cartesian mode, the SDK reads the applied tool. The controller [checks the TCP](docs/protocol.md#工具快照与笛卡尔模式切换) at mode entry. After a successful switch, use `robot.cartesian_hold()` for the initial target. `Robot.forward(q)` always returns the bare flange pose. Use `Robot.forward_tcp(q, tool)` for the tool pose.

[SDK guides](https://github.com/YaolinDong/infrabot-sdk/blob/v0.2.3/docs/README.md) · [SDK firmware update guide](https://github.com/YaolinDong/infrabot-sdk/blob/v0.2.3/docs/firmware-update.md) · [Tool protocol](docs/protocol.md#工具管理)

## Quick start

On Ubuntu, install the toolchain and build both application slots and the loader.

```sh
sudo apt install cmake ninja-build gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib python3 build-essential
cmake --preset Release
cmake --build --preset Release --parallel 4
```

For a new board provision the matching factory image over SWD. On a provisioned board use the SDK's `./flash-net --package /path/to/infrabot_firmware.ifw` or `./flash-swd --package /path/to/infrabot_firmware.ifw`. Support the arm, disable drives and disconnect motor power first. [Build options](docs/build.md) · [Signing, provisioning and updates](docs/flashing.md) · [Ethernet recovery (Chinese)](docs/ethernet-update.md)

## Firmware layout

| Directory | Responsibility |
| --- | --- |
| `boards/`, `drivers/` | Board startup, HAL adapters, CAN, Ethernet, display and touch |
| `app/`, `control/` | RTOS tasks, supervision, trajectories, kinematics and control laws |
| `ui/`, `models/` | Panel pages and generated assets, robot model inputs |
| `protocol/`, `bootloader/` | Wire formats, signed A/B boot and recovery |
| `third_party/`, `tools/`, `tests/` | Pinned dependencies, build utilities and offline tests |

## Operation and safety

The controller boots with motors disabled. STOP normally brakes to an enabled hold. Feedback, stream, speed and joint limits are software supervision. Provide an independent hardware emergency stop for drive-power isolation. [Safety and stop behavior](docs/safety.md)

[Architecture (Chinese)](docs/architecture.md) · [Control modes (Chinese)](docs/control-modes.md) · [Blocking motion (Chinese)](docs/blocking-motion.md) · [Impedance](docs/impedance-control.md) · [Admittance (Chinese)](docs/admittance-control.md) · [LCD (Chinese)](docs/lcd.md) · [Protocol (Chinese)](docs/protocol.md) · [Testing](docs/testing.md)

Project code is licensed under Apache-2.0. Third-party software and fonts retain their own terms. [License](LICENSE) · [Third-party notices](THIRD_PARTY.md)
