# Seeed reBot Arm B601-RS: getting started, CAN interface and motor protocol notes

Compiled 2026-12-19 from Seeed wiki pages, Seeed product pages, Seeed and community GitHub repos, and RobStride's own manuals. Every section names its sources, and the full URL list is in section 10.

Labels used throughout:

- **Docs:** something an official source states. The page or file is named.
- **Code:** behaviour read from source code (motorbridge, MotorBridge Studio, reBotArm_control_py and others), not from prose docs.
- **Inference:** my own reasoning. No source states it. Check it before relying on it.

Status: complete. Open questions that public sources cannot settle are listed in section 9.3.

---

## 0. Priority answers for the current bring-up

Host-side facts reported by the coordinator:
- can0 is up at 1 Mbit/s on a PCAN-USB-compatible clone. It reports "XCAN-USB" and is classic CAN only, no FD.
- The arm is powered.
- The bus is silent when idle.
- The user first reported 57 kOhm between CAN_H and CAN_L. Photos of the power-off measurement show 2.76 kOhm (section 11.1). Both values mean no termination.

### 0.1 Bitrate and frame format: confirmed as 1 Mbit/s classic CAN 2.0B with 29-bit extended IDs

- **Docs, RobStride RS00 and RS06 User Manuals (260713), section 4:** "The motor communication is the CAN 2.0 communication interface, the baud rate is 1Mbps, and the extended frame format is adopted". The driver spec table also lists "CAN bus bit rate 1Mbps".
- **Docs, Seeed MIT control page spec table:** "CAN @ 1 Mbps" (https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/).
- **Docs, Seeed getting-started page:** sets up `bitrate 1000000` (https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/).
- **Docs, Seeed course chapter 5:** "RS motors use CAN 2.0 extended data frame format" (https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_chapter_5/).
- No Seeed or RobStride source for this arm mentions CAN FD. Plain `type can bitrate 1000000` with no `dbitrate`/`fd on` is correct.
- **Caveat (Docs, RobStride manual 4.1.10):** the motor baud rate can be changed with communication type 23 to 1M (01), 500K (02), 250K (03) or 125K (04). The change takes effect after re-power-on. Persistent parameter `0x2009 motor_baud` holds it. If a previous owner or tool changed it, that motor stays silent at 1M. Factory default is 1M.
- **Docs, RobStride manual 4.1.11:** active reporting (type 24) is **off by default** ("00 is to disable active reporting (default)"). A silent idle bus is therefore expected. Motors only talk when addressed, unless a tool has turned active reporting on, and that setting is volatile unless saved.

### 0.2 Termination and connector

What the sources say:

| Item | Statement | Source |
|---|---|---|
| Seeed adapter termination | "set the PCAN DIP switch to **120R**" (USB2CAN module). After firmware flashing, "switch back to 120R". | Getting started: https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/ |
| Seeed adapter hardware | The photo shows "USB-TO-CAN MODEL: UTC-T01". It has a **3-position slide switch silkscreened `120R` / `0R` / `BOOT`**, screw terminals **CANH, CANL, GND**, and PWR/TXD/RXD LEDs. So `120R` = run with a 120 Ohm terminator, `0R` = run with **no** terminator, `BOOT` = STM32 DFU. | https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/pcan_firmware/04-usb2can-boot-switch.jpg (image on the getting-started page) |
| Seeed adapter firmware identity | Seeed's PCAN firmware image `pcan/pcan_canable_hw.bin` (in `USB2CAN.zip`) contains the USB product string **"XCAN-USB"**. After flashing, the flash script expects PEAK VID `0c72`. | https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/pcan_firmware/USB2CAN.zip (strings read, nothing executed) |
| Expected resistance (third party) | NVIDIA's reBot B601-RS guide, which uses its own SN65HVD230 transceiver instead of a USB adapter: "Termination - ~60 Ohm across CANH-CANL with the bus unpowered. ~120 Ohm means only one terminator is present; an open circuit means a broken link." Its SKILL.md lists "no termination" as a cause of "scan 0 motors; `cansend` -> `No buffer space available`; `TX packets=0`". | https://nvidia.github.io/IsaacCapture/release/1.5.x/getting_started/lerobot/rebot.html, https://github.com/NVIDIA/IsaacTeleop/blob/main/examples/rebot/SKILL.md |
| RobStride's own USB-CAN module | "When DIP switch 2 is in the ON position, a 120 Ohm terminal resistor is connected". DIP 1 = Boot. | RS00/RS06 User Manual section 3.1 |
| Terminators needed | "a 120-ohm resistor is connected at each end of the bus" (general CAN theory, ISO 11898). | Course ch. 5: https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_chapter_5/ |
| Troubleshooting | "Verify CAN_H, CAN_L, and GND ... configure the termination resistor according to the hardware requirements". The FAQ for no feedback / BUS-OFF says to check "termination resistors at both ends". | Web simulator guide: https://wiki.seeedstudio.com/rebot_arm_b601_rs_web_simulator_developer_guide/ |
| Troubleshooting | Parameter read timeouts: check wiring, termination and power. | MIT control page |
| Built-in termination in the arm or in J7 | **No source says the arm, any motor or the gripper end has a built-in 120 Ohm resistor or a termination switch.** The RobStride RS00/RS06 manuals mention termination only on the USB-CAN module. | (absence across all sources read) |
| Gripper connector blank | The DevArm BOM has an "XT30 blank plug" for the gripper connector when running without the gripper. It covers the 48 V power pins; the CAN pins are left uncovered. No resistor is mentioned. | https://github.com/Seeed-Projects/reBot-DevArm/tree/main/hardware/reBot_B601_RS |

Connector and pinout:

- **Docs, RobStride manual 2.2 and 2.3 (page 11, image):** the motor connector is AMASS **XT30PB(2+2)-M.G.B** (board end), mating **XT30(2+2)-F.G.B** (cable end).
  - The pinout drawing shows two large power pins labelled **VBAT+** and **GND**, then two small signal pins stacked beside them: **CAN-L** (upper) and **CAN-H** (lower).
  - The drawing does not say which side you are viewing from (board face or mating face). Check continuity before relying on the upper/lower order.
  - The same connector and pinout apply to RS00 and RS06.
- **Docs, Seeed getting started:** the arm's XT30 2+2 lead goes from Motor 1 (J1, base) to the "power-signal splitter board" (XT30 2+2 Power Separation Board, Seeed p-6707). This board splits it into an XT30 power input (to the 48 V supply) and a 2-pin signal lead. You "cut the 2-pin cable; red goes to H and black goes to L" on the USB-CAN screw terminal. So on Seeed's harness, **red = CAN_H and black = CAN_L**.
- **Docs, Rebotic Bleeder (e-stop) module:** its pins are GND/L/H (CAN), R-/R+ (braking resistor), 48 V XT30 in, and arm XT30(2+2) out. CAN passes through this module when it is fitted.
- **Docs, reBot-DevArm issue #89:** the external USB-CAN, splitter and bare H/L screw-terminal wiring are fragile. Seeed says an MCU-integrated revision is coming.
- **Docs:** none of the Seeed wiring steps wire a GND reference from the adapter. Only H and L are connected, although the UTC-T01 has a GND terminal. The Digital Twin FAQ does say to check "common ground".

**The host's "XCAN-USB" adapter is very likely Seeed's own UTC-T01 USB2CAN running Seeed's PCAN firmware.** (Inference, strong.) Seeed's firmware image carries that exact USB product string. If so, its termination is set only by the slide switch: `120R` / `0R` / `BOOT`. A reading in the kOhm range fits the switch sitting at **`0R`**, or the adapter being disconnected when the reading was taken.

Inference about the 57 kOhm measurement:

| Measured between H and L, power off | Meaning |
|---|---|
| about 60 Ohm | Terminated at both ends (correct) |
| about 120 Ohm | Terminated at one end only. Usually works on a short (under about 2 m) bus at 1 Mbit/s, but the margin is reduced. |
| kOhm range (for example 57 kOhm) | **No termination anywhere.** The reading is just transceiver input resistance in parallel. |

- At 1 Mbit/s with no termination, reflections and slow recessive edges commonly cause bit, stuff and form errors, error frames, ERROR-PASSIVE and BUS-OFF. To the host this looks like "lossy CAN". It is consistent with the original symptom. (Inference.)
- Seeed's documented setup terminates only at the adapter end, through the UTC-T01 `120R` switch position. That gives about 120 Ohm, not 60 Ohm. NVIDIA's guide treats about 60 Ohm as "good", but that guide uses a different transceiver board, and NVIDIA does not say where the second terminator lives. No source confirms a terminator inside the arm. If the 57 kOhm was measured across the arm's own H/L leads with the adapter disconnected, **the arm itself has no built-in terminator.** (Inference.)
- Suggested next steps, for the user and not run by me:
  1. With power off, check the UTC-T01 slide switch is at `120R`. Going by the photo, `120R` is the end farthest from `BOOT`; `0R` is the middle.
  2. Re-measure H/L at the screw terminal with the arm connected. Expect about 120 Ohm.
  3. Optionally fit a second 120 Ohm at the far end (J7/gripper) for a textbook about 60 Ohm bus. Seeed documents no place for it.
- A resistance measured while the arm is powered is not reliable. Re-measure with power off. (Inference.)
- When nothing ACKs a frame (no powered node, no termination, or H/L swapped), the controller retransmits forever and the TX queue fills. `cansend` then reports "No buffer space available" (ENOBUFS) with `TX packets=0`. NVIDIA's fix for a "stuck TX after ENOBUFS" is `ip link set can0 down && up`. (Docs: NVIDIA SKILL.md.)

### 0.3 Safe read-only probe: communication type 0, "Get device ID"

**Docs, RobStride RS00/RS06 manual 4.1.1.** This command "gets the device's ID and 64-bit MCU unique identifier".

29-bit extended ID layout for every private-protocol frame (manual section 4):

| Bits | 28..24 | 23..8 | 7..0 |
|---|---|---|---|
| Field | communication type (5 bits) | "data area 2" (16 bits) | destination address |
| Host to motor | type | bits 15..8 = host (master) CAN_ID; bits 23..16 type-specific | motor CAN_ID |
| Motor to host | type | bits 15..8 = motor CAN_ID; bits 23..16 = status or flags | host CAN_ID (0xFE for type 0 replies) |

Type 0 request and reply:

| | 29-bit ID | Data (8 bytes) |
|---|---|---|
| Request | `(0x00<<24) \| (host<<8) \| motor_id` | all zero (motorbridge sends DLC 8, all 0x00) |
| Reply | `(0x00<<24) \| (motor_id<<8) \| 0xFE` | 64-bit MCU unique identifier |

- **Code:** motorbridge `ping_with_host_id()` sends exactly this: type 0, extra = host, 8 zero bytes. It accepts a type 0 reply whose bits 15..8 equal the motor id. `motor_vendors/robstride/src/motor.rs`.
- **Docs and code:** the host/master ID used by every Seeed B601-RS config is **0xFD**:
  - `host_id: 0xFD` in `rebot_control/config/rebotarm_rs.yaml`;
  - `feedback_id: 0xFD` in `reBotArm_control_py/config/rebotarm_rs.yaml`;
  - `0xFD` in `motor_can_ids` in lerobot-robot-seeed-b601;
  - MotorBridge Studio.
- motorbridge falls back to host IDs 0xFF and 0xFE when 0xFD gets no answer.

Joint to motor ID map (**Docs**, MIT control page, confirmed by every Seeed config):

| Joint | Motor CAN ID | Model | Type 0 request ID (host 0xFD) | Expected reply ID |
|---|---|---|---|---|
| J1 base yaw | 0x01 | RobStride 06 | `0x0000FD01` | `0x000001FE` |
| J2 shoulder | 0x02 | RobStride 06 | `0x0000FD02` | `0x000002FE` |
| J3 elbow | 0x03 | RobStride 06 | `0x0000FD03` | `0x000003FE` |
| J4 wrist | 0x04 | RobStride 00 | `0x0000FD04` | `0x000004FE` |
| J5 wrist | 0x05 | RobStride 00 | `0x0000FD05` | `0x000005FE` |
| J6 wrist roll | 0x06 | RobStride 00 | `0x0000FD06` | `0x000006FE` |
| J7 gripper | 0x07 | RobStride 00 | `0x0000FD07` | `0x000007FE` |
| Unconfigured motor (factory default) | 0x7F (127) | | `0x0000FD7F` | `0x00007FFE` |

- **Docs:** the getting-started page (commented-out section) and Welt-liu/reBot-B601-Agent-Guide say the factory ID may be 127. "Some batches ship pre-set to 1-7".
- **Example, Inference (not run):** `cansend can0 0000FD01#0000000000000000`. With can-utils an 8-hex-digit ID is sent as an extended frame. Watch with `candump -td -x can0` and expect `000001FE [8] <UID>`.
- An all-ID sweep is 7 request frames. motorbridge's scan uses ping plus a type 17 parameter probe, with a 300-500 ms timeout per ID.
- **Inference:** a motor only answers if the 48 V motor rail is powered. Its CAN transceiver is powered from the motor supply, and the USB adapter does not power the bus. The NVIDIA IsaacTeleop/IsaacCapture reBot page (search snippet only, page not read) says the same: "an unpowered arm produces no CAN replies at all".

Other read-only frames (type 17, single parameter read; **Docs**, manual 4.1.6; **Code**, motorbridge):

| Purpose | Request ID (J1) | Request data | Reply |
|---|---|---|---|
| Read mechPos (0x7019, f32 rad) | `0x1100FD01` | `19 70 00 00 00 00 00 00` | ID `0x110001FD`; data `19 70 00 00 <f32 LE>`. Bits 23..16 of the reply ID non-zero means read rejected. |
| Read VBUS (0x701C, f32 V) | `0x1100FD01` | `1C 70 00 00 00 00 00 00` | as above; useful to confirm the 48 V rail is seen |
| Read run_mode (0x7005, i8) | `0x1100FD01` | `05 70 00 00 00 00 00 00` | value in byte 4 |

**Not read-only, even though it looks like a query:** the RobStride "version number read frame" is **communication type 4**, the *stop/disable* frame, with data `00 C4 00 ...`. It would disable a running motor. **Docs**, manual 4.1.4.

### 0.4 Frames that are unsafe to send by accident

Sources:
- RobStride manual sections 4.1.x;
- Seeed Digital Twin guide (`set_zero` rewrites the motor zero);
- motorbridge code and CHANGELOG;
- reBotArm_control_py PR #13 ("fresh() must follow mode_mit, otherwise unsafe motion (cable ripped)");
- reBot-DevArm issues #90 and #91.

| Type | Name | Example (J1, host 0xFD) | Risk |
|---|---|---|---|
| 1 | MIT operation control | `0x01TTTT01` + `PP PP VV VV KK KK DD DD` | **Moves the joint** if the motor is enabled. Wrong kp/kd scaling (for example using the rs-00 range on an rs-06) gives 10x the intended gains. A Studio comment warns about this silently happening. |
| 3 | Enable | `0x0300FD01` + zeros | **Energises the motor.** It acts on whatever setpoint or mode is active. reBotArm_control_py PR #13: enabling without refreshing the MIT setpoint caused an unsafe motion that ripped a cable. |
| 4 | Stop/disable | `0x0400FD01` + zeros | **Removes torque. Joints J2/J3 drop under gravity** (no brakes; issue #91 reports this on the DM arm). With `data[0]=1` it clears faults. The version-read frame is also type 4. |
| 6 | Set mechanical zero | `0x0600FD01` + `01 00 00 00 00 00 00 00` | **Rewrites the zero at the current pose.** All joint limits, kinematics and Seeed's "return to zero" then refer to the wrong pose. Seeed and the motorbridge docs treat zeroing as a deliberate calibration step only. Zeroing is blocked in PP (position) mode (manual). |
| 7 | Set CAN ID | `0x07NNFD01` (NN = new ID) + 8-byte UID | Changes the ID "effective immediately" (manual). It breaks the joint map, and duplicate IDs cause bus collisions. |
| 18 | Write parameter | `0x1200FD01` + `idx_lo idx_hi 00 00 v0 v1 v2 v3` | Takes effect at once. It is lost at power-off unless saved (manual 4.1.7: "lost in power failure"). Examples: `run_mode`, `limit_torque`, `limit_cur`, `canTimeout`. A non-zero `canTimeout` makes the motor drop to reset mode if host frames stop. |
| 22 | Save parameters | `0x1600FD01` + `01 02 03 04 05 06 07 08` | **Persists everything currently in RAM to flash**, including any mistaken type 18 writes, a type 6 zero, or an ID change. |
| 23 | Change baud | `0x1700FD01` + `01 02 03 04 05 06 F_CMD 00` | After a power cycle the motor no longer talks at 1 Mbit/s. |
| 24 | Active report on/off | `0x1800FD01` + `01 02 03 04 05 06 01 00` | Not dangerous, but each motor then broadcasts every 10 ms. Seven motors add about 700 frames/s, about 10% bus load (Inference). |
| 25 | Protocol switch | `0x1900FD01` + `01 02 03 04 05 06 cmd 00` | cmd 0 = private, 1 = CANopen, 2 = MIT protocol. Takes effect after a power cycle (manual 5.10). Afterwards the motor no longer understands any of the frames in this document. |

Seeed operational safety notes (**Docs**, getting started step 7):
- Clamp the base with 2 clamps of 3 inches or more.
- Stay at least 1 m away.
- No hot-plugging; disconnect power before unplugging the XT30 2+2.
- "Set reasonable program parameters and emergency stop function".

There are no software joint limits in rebot_control (MIT control page). Leaving about 70% of the workspace trips J2 stall protection and the arm drops.

---

## 1. Hardware

Sources:
- MIT control page https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/
- Getting started https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/
- Bundle https://www.seeedstudio.com/reBot-Arm-B601-RS-Bundle-p-6898.html
- Course ch. 2 https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_chapter_2/
- Pinocchio page https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/
- reBot-DevArm https://github.com/Seeed-Projects/reBot-DevArm
- RobStride manuals

### 1.1 Arm specs (Docs)

| Item | Value |
|---|---|
| DOF | 6 + 1 (gripper) |
| Reach | 754.7 mm with gripper (587.5 mm without); README says 754 mm |
| Payload | 2.5 kg rated, 5 kg max |
| Repeatability | 0.1 mm |
| Weight | 6.7 kg (spec); URDF total mass 6.5503 kg |
| Bus | CAN @ 1 Mbps |
| Power | DC 48 V (current rating disputed, see 1.4) |
| Motors | RobStride 06 x3 (J1-J3), RobStride 00 x4 (J4-J6 + gripper) |
| Brakes | None documented. The RS manual describes a "damper" post-power-off anti-backdrive feature (param 0x702A / 0x2023). |

### 1.2 Joint ranges (Docs, MIT control page) vs software limits (Code)

| Joint | Spec range (wiki) | MotorBridge Studio limits (rad) | lerobot-robot-seeed-b601 limits (deg) |
|---|---|---|---|
| J1 | +/-150 deg | +/-2.53 | pan +/-145 |
| J2 | 0 to 220 deg | 0 to 2.96 | lift 0 to 170 |
| J3 | 0 to 220 deg | 0 to 3.5 | elbow 0 to 200 |
| J4 | +/-90 deg | -1.39 to 1.57 | wrist_flex -80 to 90 |
| J5 | +/-90 deg | +/-1.57 | yaw +/-90 |
| J6 | +/-180 deg | +/-1.57 | roll +/-130 |
| Gripper (J7) | 0 to 345 deg (motor) | 0 to 4.71 | 0 to 270 |

The gripper's linear travel is 0-71.5 mm in the Digital Twin UI, mapped to 0-5 rad. The ROS2 config uses open 5.0 and closed 0.0.

### 1.3 Motor models (Docs: Seeed MIT and Pinocchio pages, RobStride manuals)

| Parameter | RobStride 00 (J4-J7) | RobStride 06 (J1-J3) |
|---|---|---|
| Rated / peak phase current | 4.7 / 15.5 Apk | 14.3 / 57 Apk |
| Rated / peak torque | 5 / 14 Nm | 11 / 36 Nm |
| No-load speed | 315 rpm | 480 rpm |
| Gear ratio | 10:1 | 9:1 |
| Input voltage | 24-60 V (48 V rated) | 15-60 V (48 V rated) |
| Mass / size | 310 g, 57 mm dia | 621 g, 82 mm dia |
| Encoder | 14-bit absolute (single-turn magnetic) | same |
| Protection thresholds | OV 60 V, UV 12 V, over-temp 145 C (warning 135 C) | same |
| Connector | XT30PB(2+2) | XT30PB(2+2) |
| Debug UART | 921600 (Pinocchio page) | |

### 1.4 Power (Docs, with contradictions)

- The arm ships **without** a power supply (getting started). Seeed recommends a MeanWell **LRS-600-48 (48 V 12.5 A)**, sold as "Power Adapter Kit for reBot Arm B601-RS" (https://www.seeedstudio.com/Power-Adapter-Kit-for-reBot-Arm-B601-RS-p-6873.html). Set the 115/230 V selector to match your mains.
- Current ratings in different sources:

| Rating | Where |
|---|---|
| 48 V 12.5 A | getting started, course ch. 2, ROS2 BOM, DevArm BOM |
| 48 V 15 A | MIT control spec table, bundle product page |
| 48 V 25 A "for full performance" | DevArm README |
| "24 V 14.6 A MeanWell enclosure" | getting started; copy-paste from the DM page, wrong for RS |

- Seeed's power path: 48 V PSU, then XT30, then the XT30 2+2 Power Separation Board, then XT30 2+2 into Motor 1. Power and CAN are daisy-chained through the motors with XT30(2+2) harnesses (Inference from the harness BOM).
- **Regeneration (Docs):** the "Rebotic Bleeder Module" (Circuit Protection and Emergency Stop Switch Module, SKU 100091373, $59.90, https://www.seeedstudio.com/Rebotic-Bleeder-Module-for-reBot-Arm-B601-RS-p-6987.html) prevents "excessive bus voltage" shutdowns. It is not in the bundle, and Seeed publishes no ratings.
- The RobStride discharge module manual gives ratings for RobStride's own bleeder, which may or may not be the same board:
  - 15-60 V operating range;
  - 48 V mode starts discharging at 64 +/- 0.5 V and stops at 59 +/- 0.5 V (24 V mode: 34 V and 31 V);
  - 30 A continuous, 200 A for 100 ms;
  - resistor 3 Ohm/500 W to 10 Ohm/200 W;
  - DIP switch 0 = 24 V, 1 = 48 V.
- RobStride warns that switching PSUs are unidirectional, so a bleeder "must be connected" between a switching PSU and motors. Motor over-voltage protection is 60 V.

### 1.5 What is in the box and which USB-CAN adapter (Docs)

- Bundle page part list:
  - assembled arm with gripper;
  - **"RobStride USB-CAN Driver Board x1"**;
  - **"CANABLE x1"**;
  - XT30 2+2 Power Separation Board;
  - wire kit;
  - power adapter.
- The body motor kit PDF (100091952) lists the same adapter pair.
- The e-stop module is **not** included.
- Seeed's getting-started page calls the adapter "USB2CAN" / "PCAN" and uses the `peak_usb` driver. The PCAN firmware package `USB2CAN.zip` is for a CANable/candleLight-class STM32 board, flashed via DFU (`0483:df11`). After flashing it enumerates as PEAK VID `0c72`. The included `USB-CAN-T01` manual (Shenzhen Shangxin IoT) says the board can run candleLight firmware (gs_usb) or PCAN firmware (peak_usb), and has a BOOT/RUN(120R) DIP switch.
- The RobStride USB-CAN module is a **CH340 USB-serial** device speaking RobStride's "AT mode" serial framing (header `41 54`, tail `0D 0A`). **It is not SocketCAN.** It is meant for RobStride's Windows debugger. The LeRobot plugin explicitly raises NotImplementedError for `can_adapter="robstride"`.
- DevArm hardware BOM: "CAN-USB driver board" linking to an Amazon "Xiusiyt Converter Preloaded PCAN Firmware".
- MIT control page BOM: "CAN adapter (CANABLE / PCAN-USB, etc.)".
- **Docs (photo):** the Seeed adapter is the Shangxin **UTC-T01 "USB-TO-CAN"**. It has a `120R` / `0R` / `BOOT` slide switch and CANH/CANL/GND screw terminals. Seeed's PCAN firmware reports the USB product string "XCAN-USB". **Inference:** the user's "XCAN-USB" adapter is this board. Its termination is set by that switch (see 0.2).

---

## 2. CAN interface on Linux

Sources:
- Getting started (Ubuntu, Jetson, firmware repair)
- MIT control, ROS2, Digital Twin, IsaacSim and Ping-Pong pages
- motorbridge `scripts/` and `docs/en/can_debugging.md` (https://github.com/motorbridge/motorbridge)
- MotorBridge Studio Help
- Agent guide

### 2.1 Bus parameters

| Item | Value | Status |
|---|---|---|
| Bitrate | 1 000 000 bit/s | Docs (RobStride manual and Seeed) |
| CAN FD | Not used | Docs (no mention anywhere); the manual says CAN 2.0 |
| Frame type | 29-bit extended data frames, DLC 8 | Docs (manual and course ch. 5) |
| Sample point | Not specified anywhere | Gap. Kernel default for 1M is usually 75-87.5% (Inference). |
| Host ID | 0xFD | Docs and Code (all Seeed configs) |
| Motor IDs | 1-7 | Docs |

### 2.2 Seeed's bring-up commands

Ubuntu (getting started; also in the Digital Twin README and ROS2 English README):

```bash
sudo modprobe peak_usb
ip -br link
sudo ip link set can0 down 2>/dev/null
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

Variant with auto-recovery from bus-off: Jetson section, ROS2 Chinese doc, IsaacSim and Ping-Pong pages, agent guide.

```bash
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
```

On Jetson, build PEAK driver 9.2.0 with `make netdev` (plain `make` builds the chardev mode, which is useless for SocketCAN). Then:

```bash
sudo make install; sudo depmod -a; sudo modprobe pcan
echo pcan > /etc/modules-load.d/pcan.conf
```

Remove `brltty`. Find the interface by looping over `/sys/class/net/can*` and matching driver `pcan`.

motorbridge `scripts/can_restart.sh` (Code) is the only source that sets txqueuelen:

```bash
sudo ip link set "$ifn" down
sudo ip link set "$ifn" txqueuelen 2000
sudo ip link set "$ifn" type can bitrate 1000000 restart-ms 100 loopback off
sudo ip link set "$ifn" up
```

`canable_restart.sh` is the gs_usb version: txqueuelen 2000, no restart-ms. MotorBridge Studio's Help shows a `can_restart` alias with restart-ms 100 and loopback off.

- **Docs:** after replugging the adapter, re-run the `ip link` setup (MIT control FAQ).
- **Docs:** the MIT control page uses the one-line form `sudo ip link set can0 up type can bitrate 1000000` ("RobStride default").
- **udev:** Seeed provides no udev rule for the CAN netdev. The RobStride Control page's `KERNEL=="can0", MODE="0666"` and the Pinocchio FAQ's `chmod 666 /dev/can0` are meaningless for SocketCAN, which has no device node. (Docs are wrong; Inference.)

### 2.3 Adapter firmware repair (Docs, getting started)

1. Download `USB2CAN.zip` from https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/pcan_firmware/.
2. Set the DIP switch to BOOT.
3. Run `bash flash_pcan_ubuntu.sh`. It uses dfu-util on `0483:df11` and flashes `pcan_canable_hw.bin` at 0x08000000.
4. Set the switch back to 120R and replug.

Windows uses DfuSe and the "STM32 BOOTLOADER" device; macOS uses PCBUSB plus `flash_pcan_mac.sh`.

### 2.4 Identifying the adapter (Inference except where noted)

| lsusb VID:PID | Device | Driver |
|---|---|---|
| 0c72:000c | PEAK PCAN-USB, or Seeed UTC-T01 with PCAN firmware (product string "XCAN-USB"; Seeed's flash script checks only VID 0c72) | `peak_usb`, SocketCAN |
| 1d50:606f | candleLight / CANable gs_usb firmware | `gs_usb`, SocketCAN |
| 1a86:7523 | CH340: RobStride USB-CAN serial module | `ch341` tty, not SocketCAN |
| 0483:df11 | STM32 DFU bootloader (adapter in BOOT) | none (Docs: Seeed flash script) |

### 2.5 Diagnostics recommended by Seeed and motorbridge (Docs)

- `ip -details -statistics link show can0`: check state ERROR-ACTIVE vs ERROR-PASSIVE/BUS-OFF, the berr-counter, and the "re-started" and "bus-off" counts.
- `candump can0`.
- Check:
  - 1 Mbps;
  - H/L swap;
  - termination at both ends;
  - common ground;
  - IDs;
  - the driver.

Sources: Digital Twin FAQ #5 and motorbridge `docs/en/can_debugging.md`.

---

## 3. Motor protocol: RobStride private CAN protocol (what B601-RS uses)

**Full reference: `robstride-protocol.md` in this directory.** It covers every communication type, the complete 0x70xx/0x20xx/0x30xx parameter tables, run-mode sequences, procedures, safety, worked hex examples, Rust driver notes, and all contradictions between sources, each with citations. This section is the short overview. A few items below were corrected on 2026-12-19 to match it; they are marked "(corrected)".

Sources:
- RobStride RS00/RS06 User Manual 260713, section 4:
  - https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS00/RS00User%20Manual260713.pdf
  - https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS06/RS06User%20Manual260713.pdf
- motorbridge `motor_vendors/robstride/src/{protocol.rs,registers.rs,motor.rs}`: https://github.com/motorbridge/motorbridge

Do not use the Seeed "RobStride Control" page (https://wiki.seeedstudio.com/robstride_control/) for protocol details. It is self-contradictory (claims 29-bit IDs and then shows "0x200+ID" MIT frames and an int32 struct).

### 3.1 Identifier

`can_id = (comm_type << 24) | (data_area_2 << 8) | dest_id` (29 bits, extended)

- Code: `build_ext_id(comm_type, extra, node) = (comm_type<<24)|(extra<<8)|node`.
- Host to motor: `dest_id` = motor ID. `data_area_2` bits 7..0 (ID bits 15..8) = host ID 0xFD. Bits 15..8 of `data_area_2` (ID bits 23..16) are type-specific, e.g. new ID for type 7. (Corrected) **Exception, type 1:** all 16 bits of `data_area_2` (ID bits 23..8) are the torque u16, so there is no host ID (see 3.3).
- Motor to host: `dest_id` = host ID (0xFD; or 0xFE for type 0 replies). ID bits 15..8 = motor ID. Bits 23..16 = status (type 2/24) or the read-status byte (type 17).

### 3.2 Communication types

| Type | Hex | Name | Request data | Reply |
|---|---|---|---|---|
| 0 | 0x00 | Get device ID | zeros | type 0, ID low byte 0xFE, 8-byte MCU UID |
| 1 | 0x01 | MIT operation control | pos, vel, kp, kd as u16 BE; torque u16 in ID bits 23..8 | type 2 status |
| 2 | 0x02 | Status feedback (motor to host) | | pos, vel, torque u16 BE; temp u16 BE x10 |
| 3 | 0x03 | Enable | zeros | type 2 |
| 4 | 0x04 | Stop/disable (data[0]=1 clears faults); also version read with `00 C4` | zeros | type 2 (version: `00 C4 56 v v v v`) |
| 6 | 0x06 | Set mechanical zero | `01 00 00 00 00 00 00 00` | type 2 |
| 7 | 0x07 | Set CAN ID (new ID in ID bits 23..16) | not specified by the manual (corrected): RS06-CN example and Python_Sample send zeros; motorbridge sends the UID | type 0 broadcast; exact reply ID not documented |
| 17 | 0x11 | Read single parameter | `idx LE (2), 00 00, 00 00 00 00` | type 17, value LE in bytes 4..7 |
| 18 | 0x12 | Write single parameter (volatile) | `idx LE (2), 00 00, value LE (4)` | type 2 |
| 21 | 0x15 | Fault report (motor to host) | | fault u32 LE bytes 0..3, warning u32 LE bytes 4..7 |
| 22 | 0x16 | Save parameters | `01 02 03 04 05 06 07 08` | type 2 per the manual. (Corrected) motorbridge's test expects a type 0 device reply, which it says some firmware sends. |
| 23 | 0x17 | Change baud (after re-power) | `01 02 03 04 05 06 F_CMD xx` (1=1M, 2=500K, 3=250K, 4=125K). (Corrected) The manual doesn't specify byte 7: the RS00-CN example uses `00` and RobStrideSPC uses `08`. | type 0 |
| 24 | 0x18 | Active report on/off | `01 02 03 04 05 06 EN xx` (default off, 10 ms period; byte 7 as for type 23) | periodic type 24 frames (same layout as type 2) |
| 25 | 0x19 | Protocol switch (after re-power) | `01 02 03 04 05 06 CMD xx` (0 private, 1 CANopen, 2 MIT; byte 7 as for type 23) | type 0 (manual) |

### 3.3 MIT command (type 1) encoding

Code (motorbridge), which agrees with the manual to within 1 LSB (corrected):

- motorbridge: `u16(x) = clamp(x, -max, +max) / max * 32767 + 32767` for position, velocity and torque, that is linear over [-max, +max]. For kp and kd: `u16 = clamp(k, 0, kmax) / kmax * 65535`.
- The manual's sample (`float_to_uint`) is `(int)((x - x_min) * 65535 / (x_max - x_min))`, which truncates. Zero still encodes to 0x7FFF, but full scale is 0xFFFF rather than 0xFFFE. `scripts/move-joints.py` rounds instead, e.g. RS00 kp 50 gives `199A` rather than `1999`. The difference is not observable.
- Data bytes, big-endian: `[pos_hi pos_lo vel_hi vel_lo kp_hi kp_lo kd_hi kd_lo]`.
- Feed-forward torque u16 goes in ID bits 23..8 (high byte first). So the ID is `0x01 << 24 | tau_u16 << 8 | motor_id`, and **the host ID is not in a type 1 frame**.
- Worked example (zero torque, J1): ID `0x017FFF01`. With pos 0, vel 0, kp 0, kd 0 the data is `7F FF 7F FF 00 00 00 00`.

Scaling ranges (Docs, RS00/RS06 manuals; Code, motorbridge `motor.rs`):

| Model | P max (rad) | V max (rad/s) | T max (Nm) | Kp range | Kd range |
|---|---|---|---|---|---|
| rs-00 (J4-J7) | 4*pi (12.57; 12.5 up to and including fw 0.0.2.6, per RS00-CN; corrected) | 33 | 14 | 0-500 | 0-5 |
| rs-06 (J1-J3) | 4*pi | 50 | 36 | 0-5000 | 0-100 |

**Contradiction:** RobStride's `Python_Sample/table.py` uses rs-00 V 50 / T 17 and rs-06 V 20 / T 60, and RobStride's `robstride_ros_sample` uses rs-00 V 50 / T 17 and rs-06 V 20 / T 36. Both contradict the manuals. The hardware on this arm supports the manuals: limit_torque reads 14.0 / 36.0, and the kp 50 holding torques match. motorbridge corrected its values in CHANGELOG 0.4.9/0.5.0 (corrected; previously given as 0.5.x). A MotorBridge Studio comment still says rs-00 tmax 17.

### 3.4 Status (type 2 and type 24) decode

- Data (BE u16): `pos[0..1]`, `vel[2..3]`, `torque[4..5]`, `temp[6..7]` (degrees C x 10). These use the same linear maps as 3.3.
- ID bits:

| Bits | Meaning |
|---|---|
| 23..22 | mode (0 reset, 1 calibration, 2 run) |
| 21 | uncalibrated |
| 20 | stall / overload |
| 19 | magnetic encoder fault |
| 18 | over-temperature |
| 17 | over-current (three-phase current fault). (Corrected) The Chinese manuals call this bit 驱动故障, "driver fault". |
| 16 | under-voltage |
| 15..8 | motor ID |
| 7..0 | host ID |

- Worked example: J1 in run mode with no faults, reply to host 0xFD: ID `0x028001FD`.
- **Code:** there is no single-shot "status request" in the private protocol. motorbridge's `request_feedback()` is a no-op for RobStride. State comes from replies to type 1/3/4/6, from active report (type 24), or from parameter reads (mechPos 0x7019). Seeed's rebot_control reads mechPos synchronously at about 30 Hz for `read_joint_angles`.
- **Docs vs hardware:** the manual's type 24 section shows active-report frames as type 0x18 (RS06-EN 4.1.13 / RS00-EN 4.1.11), but another section (4.2.1) calls them "Type 2". (Corrected) The RS00-CN manual explains this: reports were type 2 for firmware 0.0.3.2 and earlier. motorbridge issue #20 confirmed type 24 by candump on a B601-RS. Before that fix motorbridge dropped them.

### 3.5 Fault report (type 21; Docs, manual RS06-EN 4.1.10 / RS00-EN 4.1.8; Code, motorbridge)

Fault word bytes 0..3 LE:

| Bit | Fault |
|---|---|
| 0 | over-temperature |
| 1 | driver chip |
| 2 | under-voltage |
| 3 | over-voltage |
| 4 | phase B over-current |
| 5 | phase C over-current |
| 7 | encoder not calibrated |
| 8 | hardware ID |
| 9 | position init |
| 14 | stall overload |
| 16 | phase A over-current |

Warning word bytes 4..7: bit 0 = over-temperature warning.

### 3.6 Parameters (type 17/18; Code, motorbridge `registers.rs`; Docs, manual parameter list RS06-EN 4.1.15 / RS00-EN 4.1.13)

| Index | Name | Type | Notes |
|---|---|---|---|
| 0x7005 | run_mode | i8 (manual: uint8; same byte on the wire) | 0 MIT, 1 PP position, 2 velocity, 3 current, 5 CSP position. (Corrected) Change it only while disabled: the manual's sequences stop the motor first, and motorbridge disables first because "some firmware variants" ignore the write while enabled. |
| 0x7006 | iq_ref | f32 | current-mode command |
| 0x700A | spd_ref | f32 | velocity-mode command |
| 0x700B | limit_torque | f32 | |
| 0x7010 / 0x7011 | cur_kp / cur_ki | f32 | |
| 0x7014 | cur_filt_gain | f32 | |
| 0x7016 | loc_ref | f32 | position command (PP/CSP) |
| 0x7017 | limit_spd | f32 | CSP speed limit |
| 0x7018 | limit_cur | f32 | |
| 0x7019 | mechPos | f32 | read-only, rad (load side) |
| 0x701A | iqf | f32 | filtered Iq. Not velocity (reBotArm_control_py PR #33). |
| 0x701B | mechVel | f32 | read-only |
| 0x701C | VBUS | f32 | read-only |
| 0x701E | loc_kp | f32 | |
| 0x701F / 0x7020 | spd_kp / spd_ki | f32 | |
| 0x7021 | spd_filt_gain | f32 | |
| 0x7022 | acc_rad | f32 | |
| 0x7024 | vel_max | f32 | PP |
| 0x7025 | acc_set | f32 | PP |
| 0x7026 | EPScan_time | u16 | active-report period: 1 = 10 ms, each +1 adds 5 ms |
| 0x7028 | canTimeout | u32 | 20000 = 1 s; 0 = disabled (Seeed template uses 0) |
| 0x7029 | zero_sta | u8 | 0: 0..2pi, 1: -pi..pi (motorbridge writes 1 after set-zero) |
| 0x702A | damper | u8 | post-power-off anti-backdrive |
| 0x702B | add_offset | f32 | |
| 0x200A / 0x200B | CAN_ID / CAN_MASTER | | persistent (0x20xx). (Corrected) This is the **RS00 (J4-J7) layout only.** On RS06 (J1-J3) it is 0x2009 CAN_ID, 0x200A CAN_MASTER, 0x200B CAN_TIMEOUT. |
| 0x2009 | motor_baud | u8 | persistent. (Corrected) RS00 only. On RS06 the baud is at 0x2022, and 0x2009 is CAN_ID. |
| 0x30xx | | | (Corrected: contested) motorbridge says the firmware rejects type 17/18 for this block. RobStride's Python_Sample nevertheless reads 0x3016/0x3017/0x302C with type 17. Not tested on this arm. |

### 3.7 Worked frame reference (host 0xFD, J1 = 0x01)

| Action | ID | Data |
|---|---|---|
| Ping (type 0) | `0000FD01` | `00 00 00 00 00 00 00 00` |
| Ping reply | `000001FE` | 8-byte UID |
| Read mechPos | `1100FD01` | `19 70 00 00 00 00 00 00` |
| Read reply (ok) | `110001FD` | `19 70 00 00 xx xx xx xx` (f32 LE) |
| Write run_mode = 0 (MIT) | `1200FD01` | `05 70 00 00 00 00 00 00` |
| Enable | `0300FD01` | `00 00 00 00 00 00 00 00` |
| Disable | `0400FD01` | `00 00 00 00 00 00 00 00` |
| Clear faults | `0400FD01` | `01 00 00 00 00 00 00 00` |
| MIT, tau = 0, all zero | `017FFF01` | `7F FF 7F FF 00 00 00 00` |
| Status reply (run, no fault) | `028001FD` | pos, vel, tau, temp |
| Set zero | `0600FD01` | `01 00 00 00 00 00 00 00` |
| Save | `1600FD01` | `01 02 03 04 05 06 07 08` |
| Active report on | `1800FD01` | `01 02 03 04 05 06 01 00` |
| Set ID 1 to 0x0B | `070BFD01` | UID from ping (motorbridge). (Corrected) The manual doesn't specify the data; Python_Sample sends zeros. |

### 3.8 Other RobStride protocols (not used by B601-RS)

- RobStride "MIT protocol" (protocol switch cmd 2): 11-bit standard IDs `(type<<8)|id`, with enable `FF..FC`, stop `FF..FD` and zero `FF..FE`. motorbridge has an experimental `robstride_mit` crate for it.
- CANopen (cmd 1): CiA402; motorbridge `robstride_cia402`.

The B601-RS uses the private protocol only, according to every Seeed config.

---

## 4. Software

### 4.1 motorbridge (core SDK used by all Seeed RS tooling)

- https://github.com/motorbridge/motorbridge, v0.6.1, MIT licence. PyPI `motorbridge` 0.6.1, Python 3.10 or later.
- **A Rust workspace:**
  - `motor_core` (bus abstractions: `socketcan.rs`, `socketcanfd.rs`, `pcan.rs`, `dm_serial.rs`);
  - `motor_vendors/robstride` (private protocol);
  - `robstride_mit`, `robstride_cia402`;
  - `motor_cli` (`motorbridge-cli`);
  - `motor_abi` (C ABI);
  - `integrations/ws_gateway` (`motorbridge-gateway`);
  - Python bindings.
- `motor_core/src/socketcan.rs` (Code): a plain blocking raw CAN socket. It sets no CAN filters and has no ENOBUFS retry or backoff, so errors bubble up. It hints only for errno 100, 6 and 19.
- CLI examples (Docs):
  - `motorbridge-cli scan --vendor robstride --channel can0 --start-id 1 --end-id 7 --timeout-ms 300`
  - `motorbridge-cli id-set --vendor robstride --channel can0 --motor-id 127 --new-motor-id 5`
  - `id-set` may print "store_parameters failed: response ack timeout" even though the ID was written; verify by scanning (agent guide).
- Python API (Code, `bindings/python/src/motorbridge/core.py`):
  - `add_robstride_motor(motor_id, feedback_id, model)`
  - `enable/disable`, `ensure_mode`, `send_mit(pos, vel, kp, kd, tau)`
  - `set_zero_position`
  - `robstride_ping`
  - `robstride_get_param_*` / `robstride_write_param_*`
  - `robstride_set_active_report`, `robstride_get_fault_report`
  - `robstride_send_pos_vel_pp/csp`
- Known issues from `motor_cli/ROBSTRIDE_API.md` and the CHANGELOG (Docs):
  - pos_vel parameter effectiveness is inconsistent; MIT is more reliable;
  - zero calibration is listed as "unresolved";
  - 0.5.3 added an `enable_all` gate: if motor 7's mechPos is outside +/-5 deg the whole enable is refused (issue #19 discusses this design);
  - 0.5.2 changed set_zero to 8 data bytes.
- Issues:
  - #20: type 24 frames were dropped (fixed);
  - #22: slcan transport (`slcan:/dev/ttyACM0@1000000`, PR open);
  - #28: native peakusb (open);
  - #34: rs00 state stale in pos_vel mode;
  - #35: CANsub.

### 4.2 MotorBridge Studio and gateway: the "web interface" for zeroing and parameters

- UI: https://motorbridge.github.io/motorbridge-studio/ (static page; repo https://github.com/motorbridge/motorbridge-studio).
- It talks to a local `motorbridge-gateway --bind 127.0.0.1:9002` over WebSocket `ws://127.0.0.1:9002`.
- Agent guide form: `motorbridge-gateway -- --bind 127.0.0.1:9002 --transport socketcan --channel can0`. The default `--dt-ms` is 20. Binding off-loopback requires `MOTORBRIDGE_WS_TOKEN`.
- Robot profile `rebot-arm-robstride`: J1-J3 rs-06, J4-J7 rs-00.
- Zero flow (Code, `motorStudioOps.js`), per joint:
  1. disable;
  2. wait 80 ms;
  3. `set_zero_position` (type 6, then zero_sta=1);
  4. wait 120 ms;
  5. `store_parameters` (type 22);
  6. readback.
- The dialog says to place all joints, including the closed gripper, at the URDF zero pose first.
- Default parameter template ("Apply Default Template", then "Write Parameters", then automatic readback; Code, `robotArm.js`):

| Field | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---|---|---|---|---|---|---|
| runMode | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| limitTorque | 36 | 36 | 36 | 14 | 14 | 14 | 14 |
| limitCur | 57 | 57 | 57 | 16 | 16 | 16 | 16 |
| limitSpd | 10 | 10 | 10 | 1 | 33 | 33 | 33 |
| curKp | 0.17 | 0.08 | 0.08 | 0.125 | 0.125 | 0.125 | 0.125 |
| curKi | 0.012 | 0.012 | 0.012 | 0.0158 | 0.0158 | 0.0158 | 0.0158 |
| locKp | 13 | 17 | 17 | 30 | 18 | 10 | 10 |
| spdKp | 12 | 13.5 | 13.5 | 8 | 5 | 5 | 5 |
| spdKi | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 | 0.02 |
| accRad | 12 | 1.5 | 1.5 | 20 | 20 | 20 | 20 |
| velMax | 1 | 0.4 | 0.4 | 1 | 1 | 1 | 1 |
| accSet | 10 | 10 | 10 | 10 | 10 | 10 | 10 |
| epScanTime | 3 | 0 | 0 | 3 | 3 | 3 | 0 |
| canTimeout | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| zeroSta | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| damper | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

- Agent guide (Docs): "The Gateway exclusively occupies the CAN bus". While the gateway runs, the CLI finds 0 motors. **Inference:** SocketCAN does not enforce exclusivity. What actually happens is that two processes interleave requests and replies on the same IDs and confuse each other.

### 4.3 Other Seeed / community software for the RS arm

| Project | URL | Notes |
|---|---|---|
| rebot_control (MIT demo, wiki "MIT control") | https://github.com/LAN-GER/rebot_control | `pip install motorbridge pynput pyyaml`. `config/rebotarm_rs.yaml`: can0, host_id 0xFD, control_hz 200, telemetry_hz 2, return-to-zero 30 deg/s (min 3 s). `connect()` registers motors, switches to MIT, enables, then reads mechPos. On a comms error it emergency-disables without returning to zero. |
| reBotArm_control_py | https://github.com/Seeed-Projects/reBotArm_control_py | `config/rebotarm_rs.yaml`: `rate: 500`, motors 0x01-0x07 feedback 0xFD. MIT kp/kd: J1 50/3, J2 150/10, J3 150/10, J4 50/5, J5 50/4, J6 50/4, gripper 50/4. PRs #12 (retry register writes), #13 (refresh setpoint after mode_mit), #20 (frozen readback fixed with mechPos 0x7019 reads; gravity calibration in `docs/gravity_calibration_rs_2026-07-17.md`), #33. **Correction:** PR #20's first pass reported zero offsets (+0.28/+0.40/+0.30 rad on j2/j3/j4) and a j2 harness spring. Revision 2 of that document **retracts both as table/link contact artifacts**. Motor zeros equal the URDF zeros, and `q_urdf = q_motor` for this repo's URDF (`q_urdf = −q_motor` for the Isaac Sim URDF). Confirmed on this arm, see `motion-trials-2026-12-19.md`. |
| ROS 2 controller | https://github.com/Seeed-Projects/reBotArmController_ROS2, wiki https://wiki.seeedstudio.com/rebot_arm_b601_rs_ros2_integration/ | `ros2 launch rebotarm_bringup bringup.launch.py model:=rs channel:=can0`. `joint_state_rate` 100, MIT. YAML `default_model` may still be `dm`. FAQ: "socketcan write failed: Network is down" means bring up can0; a missing can0 needs `modprobe peak_usb`. |
| Digital Twin / web simulator | https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS, wiki https://wiki.seeedstudio.com/rebot_arm_b601_rs_web_simulator_developer_guide/ | ROS 2 Jazzy, Ubuntu 24.04. Web UI :3002, rosbridge ws :9090, MCP :8081/mcp, agent :8082. MIT at 125 Hz, sync query 20 Hz, JointState 60 Hz. kp [80,150,150,50,50,50], kd [5,10,10,5,4,4]. Real-arm start requires `REBOTARM_RS_HARDWARE_CONFIRM=I_UNDERSTAND_RS_WILL_MOVE ./rebotarm start rs`. |
| LeRobot | https://wiki.seeedstudio.com/rebot_arm_b601_rs_lerobot/, https://github.com/Seeed-Projects/lerobot-robot-seeed-b601 | `pip install lerobot-teleoperator-rebot-arm-102 lerobot-robot-seeed-b601 motorbridge`. Depends on `python-can>=4.2,<5`, `motorbridge>=0.4.4`, `lerobot>=0.4`; PyPI 1.0.5. Calibrate with `lerobot-calibrate --robot.type=seeed_b601_rs_follower --robot.port=can0 --robot.id=follower1 --robot.can_adapter=socketcan` (zero pose with the gripper closed). Gripper kp 12, kd 0.05, torque limit 3.5. |
| SenseCraft Robotics desktop app | https://wiki.seeedstudio.com/sensecraft_robotics_rebot_arm_102_b601_rs/ | macOS and Windows only; binds "PCAN channel (can0)". |
| Agent guide | https://github.com/Welt-liu/reBot-B601-Agent-Guide | ID write, zero write and environment setup recipes. |

### 4.4 Environment (Docs, getting started)

- Ubuntu 24.04 LTS recommended; no VMs.
- Miniforge, then `conda create -y -n rebot python=3.12`, then `pip install motorbridge`.
- Linux also needs `iproute2`, `can-utils` (for candump and cansend; Inference) and the `peak_usb` kernel module.

---

## 5. Bring-up sequence (official flow, then notes)

Sources: getting started steps 1-7 and the agent guide.

1. **Mechanics:** clamp the base to the table with G-clamps or tooling clamps.
2. **Wiring with power off:** XT30 2+2 from Motor 1 to the separation board; 2-pin signal to the USB2CAN H (red) and L (black); adapter DIP switch to **120R**; XT30 power to the 48 V PSU. "Plug in USB only when you reach serial-port binding."
3. **Host:**
   - `modprobe peak_usb`;
   - `ip link ... bitrate 1000000` (plus `restart-ms 100` in some docs);
   - `pip install motorbridge`.
4. **Power on**, then `motorbridge-cli scan ... --start-id 1 --end-id 7`. Expect 7 motors.
5. **Motor IDs** (only for new or unconfigured motors): connect one motor at a time, scan 126-127, then `id-set` 127 to the target ID, then rescan.
6. **Zero calibration:** MotorBridge Studio with robot model `rebot-arm-robstride`. Scan J1-J7, put the arm in the URDF zero pose with the gripper closed, then zero (type 6, zero_sta=1, save).
7. **Parameters:** Read Parameters (keep a record), then Apply Default Template, then Write Parameters, then readback verify. Required before using pos_vel mode; most examples use MIT.
8. **Run:** rebot_control, ROS 2, the Digital Twin or LeRobot.

Safety and limits (Docs):
- There is no hardware e-stop in the bundle; the Rebotic Bleeder/e-stop module is sold separately.
- rebot_control has no software joint limits. Leaving about 70% of the workspace trips J2 stall protection and the arm drops; power-cycle to clear.
- After a power or signal loss, stop the program and return to zero before reconnecting (LeRobot page).
- "Do not mask hardware faults by repeatedly restarting the controller" (Digital Twin).
- The temperature alarm threshold differs: 80 C on the wiki vs `alarm_c: 110` in the rebot_control YAML. The motor shuts down at 145 C.

---

## 6. Known issues, FAQ and GitHub issues

### 6.1 Packet loss, ENOBUFS and bus-off

**Docs:**
- motorbridge docs say ENOBUFS (os error 105, "No buffer space available") happens when the "send rate [is] too high or another process is also writing to CAN". The fix is to increase `--dt-ms` to 30 or 50.
- The motorbridge web README.zh-CN lists "socketcan write failed: No buffer space available (os error 105)" under ws_gateway multi-session load.
- The Digital Twin FAQ covers BUS-OFF: check power, grounding, baud, termination, IDs and wiring.
- Seeed never mentions txqueuelen. Only motorbridge scripts set it, to 2000.

**Inference, bus load at 1 Mbit/s:**
- An extended 8-byte frame is 131 bits before bit stuffing and up to about 160 after, so about 140 us is typical.
- Each MIT command produces one type 2 reply.

| Loop | Frames/s (7 motors, command + reply) | Approx. load |
|---|---|---|
| 500 Hz (reBotArm_control_py `rate: 500`, if one MIT frame per motor per cycle) | 7000 | about 98%, saturated |
| 200 Hz (rebot_control) | 2800 | about 40% |
| 125 Hz (Digital Twin) | 1750 | about 25% |
| Active report on, 10 ms | +700 | +10% |
| Synchronous mechPos polling | +2 frames per motor per read | |

**Inference, how loss arises:**
- When the bus is saturated, or the adapter is error-passive or bus-off, frames back up in the qdisc. At txqueuelen 10 (the default for CAN netdevs) `write()` then fails with ENOBUFS.
- Missing termination (see 0.2) adds error frames and retransmissions. This shrinks real capacity and can push the controller into BUS-OFF; without `restart-ms` the interface then stays down.
- Running the gateway and another tool at the same time doubles the traffic and mixes replies.
- **Docs (NVIDIA SKILL.md):** "scan 0 motors; `cansend` -> `No buffer space available`; `TX packets=0`" means nothing is ACKing. Causes listed: motor power off ("most common"), CANH/CANL swap, no termination, unpowered transceiver. "Stuck TX after ENOBUFS: TX FIFO wedged; `sudo ip link set can0 down && up`". So ENOBUFS also shows up on a bus with no ACKing node, not only under load.

### 6.2 No response / missing feedback

Docs, from the MIT control, ROS2, Digital Twin and agent guide FAQs:
- check 1 Mbps, channel, host_id and IDs;
- re-run `ip link` after a replug;
- check H/L swap, termination, common ground and power;
- check that only one process uses the bus;
- "socketcan write failed: Network is down" means can0 is not up.

Note the Pinocchio FAQ's `/dev/can0` chmod advice is wrong.

### 6.3 GitHub issues (Docs)

| Issue | Summary |
|---|---|
| reBot-DevArm #90 | J2 not working: enable failed with fault 0x00000002 (driver chip). motorbridge did not check enable success; the arm was replaced. Maintainer: wrong Kp/Kd on J2 is a known cause, so flash default params. |
| reBot-DevArm #89 | External USB-CAN, splitter and bare H/L wiring are fragile; an MCU-integrated revision is planned. |
| reBot-DevArm #91 | DM arm drops on power loss (no brakes). |
| reBot-DevArm #42 / #72 / #49 | DM vs RS (RS is 48 V) / assembly screw (KM3 7 mm on motor 6) / XT30 fit. |
| motorbridge #19 / #20 / #22 / #28 / #34 / #35 | J7 zero gate / type 24 frames dropped / slcan / native peakusb / stale rs00 state in pos_vel / CANsub. |
| reBotArm_control_py PR #12 / #13 / #20 / #33 | Write retries / setpoint refresh after mode switch / frozen readback and zero offsets / iqf is not velocity. |
| lerobot-robot-seeed-b601 #12 | Request for POS/VEL mode for VLA (open). |

---

## 7. Gaps and contradictions in the official docs

| Topic | Contradiction or gap |
|---|---|
| Termination | Only the adapter's "120R" switch position is documented (UTC-T01 slide switch: 120R / 0R / BOOT; `0R` silently removes termination). Nothing about a far-end terminator in the arm or J7, though the Digital Twin FAQ says "both ends" and NVIDIA expects about 60 Ohm. The XT30(2+2) pinout is only in an image. |
| Which adapter | The bundle ships both a CH340 RobStride USB-CAN board (not SocketCAN) and a CANable with PCAN firmware. The docs never say explicitly that Linux users must use the CANable/USB2CAN one. |
| Power | 48 V 12.5 A vs 15 A vs 25 A; a "24 V 14.6 A" copy-paste error. |
| Bleeder / e-stop | Sold separately, no ratings published. RobStride says a bleeder is mandatory with switching PSUs. |
| CAN setup | txqueuelen is never mentioned. restart-ms appears only in the Jetson, ROS2-CN, IsaacSim, Ping-Pong and agent-guide variants. No sample-point spec. |
| udev / permissions | Nonsense `/dev/can0` and `KERNEL=="can0"` advice on two pages. |
| Protocol docs | The RobStride Control wiki page is self-contradictory. RobStride Python_Sample ranges differ from the manuals. The manual's active-report type is inconsistent between sections. |
| Zeroing | Official step, but motorbridge docs call RobStride zero calibration "unresolved". The factory zeros are the folded rest pose on the J2/J3 hard stops, and this pose **is** the URDF zero. An earlier claim of +0.28/+0.40/+0.30 rad offsets (PR #20, first pass) was retracted by Seeed as a contact artifact. On this arm the stored zeros match the rest pose to within 1.5° and need no re-zeroing (section 11.6). |
| Temperature alarm | 80 C (wiki) vs 110 C (YAML). |
| Kit composition | The body motor kit lists 3x RS00 but the arm uses 4 (gripper kit separate). |
| Gateway exclusivity | Stated as fact; the real mechanism is not explained. |
| "Web interface" | Ambiguous: MotorBridge Studio (+ gateway :9002), Digital Twin (:3002), or the SenseCraft desktop app. |

---

## 8. Notes for writing your own (Rust) driver (Inference)

- motorbridge is already Rust. Its `motor_vendors/robstride/src/protocol.rs` and `registers.rs` are small and MIT-licensed. Read them first; reuse them as reference or as a dependency.
- Use a single owner of the socket. Issue one request per motor and wait for its reply, or a bounded number in flight, rather than blasting all 7 and polling.
- Install CAN filters for `dest_id == host (0xFD)` and `0xFE` (type 0 replies). Filter on comm type.
- Handle ENOBUFS with backoff instead of failing. Set txqueuelen of at least 100-2000 and `restart-ms`. Watch the error counters.
- Budget bus load: about 200 Hz for 7 motors in MIT with replies is comfortable; 500 Hz is not.
- Never send type 6/7/22/23/25 from normal control paths. Gate them behind explicit calibration commands.
- Before enabling, read mechPos and set the MIT target to the current position with sane kp/kd. Respect rs-00 vs rs-06 scaling per joint.
- On shutdown, return to a safe pose or ramp kp down before disabling (J2/J3 fall).

---

## 9. Status

### 9.1 What was checked

Covered:
- the Seeed wiki RS pages (getting started EN/CN, MIT control, ROS2, Digital Twin, LeRobot, Pinocchio, SenseCraft, IsaacSim, Ping-Pong, course ch. 2 and 5) and the DM getting started page;
- product pages and PDFs;
- the reBot-DevArm repo and issues;
- motorbridge and motorbridge-studio code, docs and issues;
- reBotArm_control_py, lerobot-robot-seeed-b601, the ROS2 and Digital Twin repos;
- the RobStride RS00/RS06 manuals, the discharge module manual and Python_Sample;
- the Seeed USB2CAN firmware zip (read only, nothing executed);
- NVIDIA's reBot B601-RS guide and SKILL.md.

### 9.2 Not done (by design)

No commands were run against CAN or USB on this host.

### 9.3 Open questions (could not be settled from public sources)

- Whether any motor or harness in the arm has a built-in 120 Ohm terminator. No Seeed or RobStride source says so. NVIDIA expects about 60 Ohm but does not say where the second terminator is. A power-off resistance measurement on the arm alone settles it.
- The viewing orientation of RobStride's XT30(2+2) pinout drawing.
- Seeed's recommended sample point and txqueuelen. Neither is documented.

---

## 10. Sources

Seeed wiki:
- https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/ (and https://wiki.seeedstudio.com/cn/rebot_b601_rs_getting_started/)
- https://wiki.seeedstudio.com/rebot_arm_b601_rs_mit_control/
- https://wiki.seeedstudio.com/rebot_arm_b601_rs_web_simulator_developer_guide/
- https://wiki.seeedstudio.com/rebot_arm_b601_rs_ros2_integration/
- https://wiki.seeedstudio.com/rebot_arm_b601_rs_lerobot/
- https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/
- https://wiki.seeedstudio.com/rebot_arm_b601_rs_isaacsim/
- https://wiki.seeedstudio.com/rebot_arm_b601_rs_ping_pong/
- https://wiki.seeedstudio.com/sensecraft_robotics_rebot_arm_102_b601_rs/
- https://wiki.seeedstudio.com/rebot_b601_dm_getting_started/
- https://wiki.seeedstudio.com/robstride_control/
- https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_chapter_2/
- https://wiki.seeedstudio.com/robotics/rebot_physical_ai_course_chapter_5/
- https://wiki.seeedstudio.com/rebot_arm_jetson_bundle/
- Wiki sources: https://github.com/Seeed-Studio/wiki-documents/tree/docusaurus-version/sites/en/docs/Robotics/Robot_Kits/reBot_Arm

Seeed products and files:
- https://www.seeedstudio.com/reBot-Arm-B601-RS-Bundle-p-6898.html
- https://www.seeedstudio.com/reBot-Arm-B601-RS-Body-Motor-Kit-p-6867.html and https://files.seeedstudio.com/Bazaar/product_pdf/100091952.pdf
- https://www.seeedstudio.com/Rebotic-Bleeder-Module-for-reBot-Arm-B601-RS-p-6987.html and https://files.seeedstudio.com/Bazaar/product_pdf/100091373.pdf
- https://www.seeedstudio.com/Power-Adapter-Kit-for-reBot-Arm-B601-RS-p-6873.html
- https://www.seeedstudio.com/XT30-2-2-Power-Separation-Board-p-6707.html
- https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/pcan_firmware/USB2CAN.zip
- https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/pcan_firmware/flash_pcan_ubuntu.sh

GitHub:
- https://github.com/Seeed-Projects/reBot-DevArm (issues #19, #42, #49, #72, #89, #90, #91; hardware/reBot_B601_RS)
- https://github.com/motorbridge/motorbridge (protocol.rs, registers.rs, motor.rs, socketcan.rs, scripts/can_restart.sh, docs/en/can_debugging.md, motor_cli/ROBSTRIDE_API.md, CHANGELOG; issues #19, #20, #22, #28, #34, #35)
- https://github.com/motorbridge/motorbridge-studio and https://motorbridge.github.io/motorbridge-studio/
- https://github.com/LAN-GER/rebot_control
- https://github.com/Seeed-Projects/reBotArm_control_py
- https://github.com/Seeed-Projects/reBotArmController_ROS2
- https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS
- https://github.com/Seeed-Projects/lerobot-robot-seeed-b601 and https://pypi.org/project/lerobot-robot-seeed-b601/
- https://github.com/Seeed-Projects/lerobot
- https://pypi.org/project/motorbridge/
- https://github.com/Welt-liu/reBot-B601-Agent-Guide

RobStride:
- https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS00/RS00User%20Manual260713.pdf
- https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS06/RS06User%20Manual260713.pdf
- https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/dischargeModule/Discharge%20Module%20User%20Manual%20V1.0.pdf
- https://github.com/RobStride/Python_Sample

Third party:
- https://nvidia.github.io/IsaacCapture/release/1.5.x/getting_started/lerobot/rebot.html (the IsaacTeleop URL redirects here)
- https://github.com/NVIDIA/IsaacTeleop/blob/main/examples/rebot/SKILL.md
- https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/pcan_firmware/04-usb2can-boot-switch.jpg (UTC-T01 switch photo)
- https://openelab.io/blogs/learn/seeed-rebot-b601-rs-robstride-motors (search result only, not read)

---

## 11. Measured on this arm and host (2026-12-19)

These are observations from the user's arm on host `bragg`, not from any source.

### 11.1 Setup

- **Adapter:** Seeed USB2CAN, UTC-T01. It enumerates as `XCAN-USB`, 0c72:000c, on the `peak_usb` driver, and is classic CAN only.
- **Link settings:** brought up with `scripts/can-up.sh`: 1 Mbit/s, sample point 0.750, restart-ms 100, txqueuelen 1000.
- **Termination:** with the power off and the 0R switch setting, the bus measured 2.76 kOhm, meaning no terminator anywhere. Seeed specifies 120R. The switch position during the tests below has not been confirmed.

### 11.2 Motor IDs and unique IDs

| Joint | ID | 64-bit unique ID (type 0 reply data) |
|---|---|---|
| J1 | 0x01 | 30 28 30 20 A0 13 33 12 |
| J2 | 0x02 | 4A 75 30 20 A0 13 33 12 |
| J3 | 0x03 | 87 77 30 20 A0 13 33 11 |
| J4 | 0x04 | 1E 3B 30 02 0C 34 37 01 |
| J5 | 0x05 | 37 80 30 02 0C 32 38 19 |
| J6 | 0x06 | 26 5F 30 02 0C 32 38 18 |
| J7 | 0x07 | A7 68 30 02 0C 32 38 17 |

J1–J3 share one ID family and J4–J7 another. This matches RS06 on J1–J3 and RS00 on J4–J7.

### 11.3 Loss test baseline

The test is `scripts/can-loss-test.py`, which sends type 0 queries only.
- **Result:** 16,107 queries, 16,107 replies, 0 lost.
- **One at a time:** median round trip 0.60 ms.
- **Burst, all 7 motors at 200 rounds/s (2800 frames/s, about 40% bus load):** median 1.66 ms, worst 2.58 ms. That's about the wire time of 14 frames.
- **Errors:** no write errors, socket drops or error frames.

### 11.4 Power-on announcements (no host traffic)

Every motor sends two unsolicited type 0 frames when it powers up. Both carry its unique ID:

1. ID `0x00007FFE`, i.e. motor ID 0x7F, the factory default. RS00s (J4–J7) send this 0–5 ms after power-on; RS06s (J1–J3) after 20–26 ms.
2. ID `0x00000NFE` with the configured ID. RS06s send this about 0.52 s after power-on; RS00s after about 1.19 s.

Implications (Inference):
- The second announcement is a per-motor "ready" signal; the whole arm is ready about 1.2 s after power-on.
- An announcement in the middle of a run means that motor reset (for example a brownout), so treat it as a fault.
- A passive "listen for IDs" discovery will wrongly report a motor at 0x7F.

### 11.5 Adapter caveats

- **Error reporting:** with the 48 V supply off, nothing ACKed the frames. Even so, the adapter stayed ERROR-ACTIVE with berr-counter 0/0, and `tx_packets` still increased. `peak_usb` counts a frame as transmitted once it crosses USB. So this adapter's kernel error counters and TX counts don't show bus health. Count replies end to end instead.
- **CAN core:** until a CAN socket module is loaded, received frames are discarded and counted in `rx_dropped`. `can-up.sh` now loads `can_raw` first.

### 11.6 Zero check, rest pose and motion trials

The full write-up, with tables and error analysis, is in **`motion-trials-2026-12-19.md`**. In summary:

**Zeros**
- All 7 motors have zero_sta = 1 and add_offset = 0.
- At the folded rest pose, the stored zeros read within 1.5° of 0. J2, J3, J4 and J7 repeat to within about 0.1–0.2° across power cycles and lifts.
- No re-zeroing was done. Rather than re-zeroing, check the rest pose with `scripts/read-joints.py`.

**Rest pose**
- It is the URDF q = 0. The photo confirms it:
  - the upper arm points back, with the forearm folded forward over it;
  - the J5 axis is vertical;
  - the gripper is level, with its tip about (0.30, 0, 0.22) m from base_link.
- J2/J3 sit on their lower stops.
- **The wrist rests on the arm's own links:** J4 needs 0.05 N·m to hold there, against 1.9 N·m in the model.

**Motion**
- `scripts/move-joints.py` (single joints) and `scripts/trace-circle.py` (gripper-tip circles) use MIT mode with Seeed's gains and gravity feed-forward from the URDF.
- A 10 cm circle in both vertical planes completed with no aborts. The worst joint error on the circle was 1.3°, giving an estimated tip error of about 1 cm (root-sum-square).
- The largest error source is the velocity lag from sending v_des = 0. Next is J1/J4 friction: J1 has about a 0.5° stiction deadband at kp 50.
- The bus carried 1200 frames/s with no errors or missed replies.
