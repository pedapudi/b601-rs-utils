# RobStride private CAN protocol: reference for the reBot Arm B601-RS

Compiled 2026-12-19. This is a research document; nothing in it was sent on the bus to produce it.

Arm: RS06 motors on J1–J3 and RS00 motors on J4–J7 (J7 is the gripper). Motor IDs 0x01–0x07, host ID 0xFD. Link: 1 Mbit/s classic CAN with 29-bit extended IDs.

The shorter overview is section 3 of `seeed-b601-rs-getting-started.md`. Where the two disagree, this document is more recent and cites its sources.

---

## 0. How to read this document

### 0.1 Labels

- **Docs:** an official RobStride document says it. Seeed documents also count, where named. The source key and section are given.
- **Code:** behaviour read from source code (RobStride samples, motorbridge, others), not from prose docs. The file is named.
- **Inference:** my own reasoning. No source states it, so check it before relying on it.
- **Observed:** measured on this arm on 2026-12-19, using the scripts in `scripts/`. The power-on capture is in `seeed-b601-rs-getting-started.md` section 11; the motion trials are in `motion-trials-2026-12-19.md`. Observed statements cover only what those scripts checked; each one says what was checked.

Where sources disagree, both versions are given, together with what the hardware evidence supports, if anything. Every disagreement is collected in section 13.

### 0.2 Source keys

Citations use these keys plus a section number or file path. Full URLs are in section 14.

| Key | Source |
|---|---|
| RS06-EN | RobStride RS06 User Manual 260713 (English, document v1.0, 2025-11-25) |
| RS00-EN | RobStride RS00 User Manual 260713 (English, v1.0) |
| RS06-CN | RobStride RS06 使用说明书 261023 (Chinese, v1.1, 2026-04-10) |
| RS00-CN | RobStride RS00 使用说明书 261023 (Chinese, v1.1) |
| RSxx-EN | The other English manuals: RS01, RS02, RS02-IP67, RS04, RS05, EL05 (260713), RS03 (261013), RS10P (260907) |
| OTA-EN | RobStride "OTA Agreement Description - EN" (2025-11-14) |
| OTA-PY | RobStride `OTA/OTA.py` and `FDOTA.py`, read as text only |
| PYS | RobStride `Python_Sample` repo: `robstride_dynamics/{protocol,bus,table}.py`, `examples/*.py`, `README.md` |
| SPC | RobStride `RobStrideSPC` repo: `Core/Inc/robstride_control.h`, `Core/Src/robstride_control.c` |
| ROS | RobStride `robstride_ros_sample` repo: `include/motor_ros2/motor_cfg.h`, `src/motor_cfg.cpp` |
| BRIDGE | RobStride `robstride_actuator_bridge` repo: `include/motor_control/robstride.h`, `src/robstride.cpp` |
| EDU | RobStride `EDULITE_A3` repo: `el_a3_ros/el_a3_hardware/src/robstride_can_driver.cpp` |
| MB | motorbridge (main branch, v0.6.1): `motor_vendors/robstride/src/{protocol,registers,motor}.rs`, `motor_vendors/robstride_mit/src/objects.rs`, `motor_vendors/robstride_cia402/src/{objects,controller}.rs`, `motor_cli/src/robstride_cli.rs`, `motor_cli/ROBSTRIDE_API.md`, `CHANGELOG.md`, issues/PRs `#n` |
| KS | kscalelabs `robstride` crate 0.3.6 (crates.io): `src/actuator_types.rs`, `src/actuator.rs`, `src/actuators/robstride00.rs` |
| NOTES | `notes/seeed-b601-rs-getting-started.md` (this repo), section numbers |
| TRIALS | `notes/motion-trials-2026-12-19.md` (this repo): the motion trials on this arm, including `scripts/trace-circle.py` |
| GRAV | Seeed-Projects reBotArm_control_py `docs/gravity_calibration_rs_2026-07-17.md`, rev. 2 ("contact-free") |
| SCRIPTS | `scripts/read-joints.py`, `scripts/move-joints.py`, `scripts/can-loss-test.py`, `scripts/can-up.sh` (this repo) |

The two EN manuals number their sections differently from type 2 onward. RS00-EN has no numbered heading for types 2 and 7, so its later numbers are shifted. This document cites RS06-EN numbers; an RS00-EN number is added where it matters.

---

## 1. Physical and link layer

| Item | Value | Label and source |
|---|---|---|
| Physical layer | CAN 2.0 (ISO 11898 high-speed). The RS manuals call it "CAN 2.0 communication interface". | Docs: RS06-EN §4 intro, RS00-EN §4 intro |
| Bit rate | 1 Mbit/s factory default. Type 23 can change it to 500k, 250k or 125k, effective after a power cycle. | Docs: RS06-EN §2.1 spec table ("CAN 1Mbps"), §4.1.12 |
| Bit rate options | `01` = 1M, `02` = 500K, `03` = 250K, `04` = 125K | Docs: RS06-EN §4.1.12, RS00-CN 通信类型 23 |
| Firmware upgrade | Must be done at 1 Mbit/s | Docs: RS06-CN §3.3.3 |
| Frame format | Classic CAN, 29-bit extended ID, data frames | Docs: RS06-EN §4 ("extended frame format is adopted") |
| CAN FD | Not on these motors. RobStride sells separate "-CANFD" variants with their own manuals. | Docs: Product_Information tree (`Product Literature/CANFD/...`, not read) |
| DLC | 8 on every private-protocol frame. Every manual table shows an 8-byte data field. | Docs: RS06-EN §4.1.x. Code: MB 0.5.2 changed set-zero from DLC 1 to DLC 8 "matching the manual's 8-byte data area" (CHANGELOG). |
| Sample point | Not specified by RobStride or Seeed. This host uses 0.750. | Docs: absent. Observed: NOTES §11.1 |
| Termination | 120 Ohm at each end (ISO 11898). The RobStride USB-CAN module has a 120 Ohm resistor on DIP switch 2; DIP 1 = Boot. No source documents a terminator inside the motors or the arm. | Docs: RS06-EN §3.1. Docs: NOTES §0.2 |
| Measured termination on this arm | 2.76 kOhm, power off, adapter switch at `0R`: no terminator anywhere | Observed: NOTES §11.1 |
| Motor connector | AMASS XT30PB(2+2)-M.G.B on the board; mating plug XT30(2+2)-F.G.B. Pins VBAT+, GND, CAN-L, CAN-H. The drawing does not give the viewing side. | Docs: RS06-EN §2.2–2.3 (image). See NOTES §0.2. |
| Seeed harness colours | Red = CAN_H, black = CAN_L | Docs: Seeed getting started, quoted in NOTES §0.2 |
| Supply | 48 V on this arm. VBUS (0x701C) reads about 48 V. | Observed: read-joints.py |
| Over/undervoltage faults | OV above 60 V, UV below 12 V (fault bits 3 and 2) | Docs: RS06-EN §3.3.7, RS00-EN §3.3.7 |
| Motor power-up time | The first type 0 announcement comes 0–5 ms after power-on (RS00) or 20–26 ms (RS06). The "ready" announcement comes at about 0.52 s (RS06) or about 1.19 s (RS00). | Observed: NOTES §11.4 |
| Reply latency, one request at a time | Type 0 ping round trip: median 0.60 ms, 16,107 of 16,107 answered | Observed: can-loss-test.py, NOTES §11.3 |
| Reply latency, burst | All 7 motors at 200 rounds/s: median 1.66 ms, worst 2.58 ms | Observed: NOTES §11.3 |
| MIT control loop | J1–J6 at 100 Hz: 6 type 1 commands and 6 type 2 replies per tick, about 1200 frames/s, 30 s per run. No missed replies; every tick's six replies arrived within 12 ms. No bus errors or drops. | Observed: TRIALS §3.2, §4.4, §5.5 |
| Reply latency, type 17 | A motor answers a read in about 0.5 ms. On a 3×RS06 + 4×RS00 arm, the last of 7 concurrent replies arrived 2.05 ms after the first request; p50 on the wire was 0.31 ms. | Code/issue: MB #29 (another user's B601-type arm) |
| Wire time per frame | An extended 8-byte frame is 131 bits before stuffing and up to about 160 after, so about 130–160 µs at 1 Mbit/s | Inference |
| Spontaneous traffic | None while idle, because active reporting (type 24) is off by default. Exceptions: the two type 0 announcements at power-on, and type 21 fault frames. | Docs: RS06-EN §4.1.13 ("00 ... (default)"). Observed: idle bus silent; announcements, NOTES §11.4 |

**Serial "AT" framing (RobStride's CH340 USB-CAN module, not SocketCAN).** RobStride's PC tool and the CH340 adapter carry CAN frames over a serial link. Each frame is `41 54` ("AT"), then a 4-byte big-endian word, then the DLC, the data, and `0D 0A`. The word is `(can_id << 3) | 0x04`; 0x04 is the IDE (extended) flag. The manual's example `41 54 90 07 e8 0c 08 05 70 00 00 01 00 00 00 0d 0a` decodes to ID `0x1200FD01` (type 18, host 0xFD, motor 1) with data `05 70 00 00 01 00 00 00`, which writes run_mode = 1. This only matters if you read captures from that tool. (Docs: RS06-EN §3.3.5. The `<< 3 | 4` reading is Inference from the manual's worked conversion.)

---

## 2. The 29-bit identifier

### 2.1 Layout

```
bit 28..24   23..16          15..8            7..0
    type     data_area_2 hi  data_area_2 lo   destination
    (5 bit)  (8 bit)         (8 bit)          (8 bit)
can_id = (type << 24) | (data_area_2 << 8) | dest
```

(Docs: RS06-EN §4.1, every table. Code: MB `protocol.rs::build_ext_id`; PYS `bus.py`; EDU `robstride_can_driver.cpp`; OTA-PY `build_id`; the manual sample `exCanIdInfo{id:8, data:16, mode:5, res:3}` in RS06-EN §4.4 and OTA-EN.)

The type field is 5 bits, so types 0–31 are possible. The manuals define 0–4, 6, 7, 17, 18 and 21–25; the OTA document names 0–21 (section 3).

### 2.2 Host to motor

| Bits | Content |
|---|---|
| 28..24 | communication type |
| 23..16 | type-specific. Zero for most types. Type 1: high byte of the torque u16. Type 7: the new CAN ID. Type 13 (OTA): high byte of the packet counter. |
| 15..8 | host ("main"/"master") CAN ID, 0xFD on B601-RS. **Exception: type 1**, where bits 23..8 carry the 16-bit torque, so no host ID is sent. |
| 7..0 | target motor CAN ID |

(Docs: RS06-EN §4.1.1–4.1.14. Docs and Code for 0xFD: NOTES §0.3.)

### 2.3 Motor to host

| Bits | Content |
|---|---|
| 28..24 | communication type of the reply (usually not the request's type: see section 3) |
| 23..16 | type 2/24: mode and fault bits (section 5). Type 17: read status (00 ok, 01 fail). OTA types 11–14: 0x00 ok, 0x0F fail. Type 0: 0x00. |
| 15..8 | the replying motor's CAN ID |
| 7..0 | host CAN ID. **Type 0 replies and announcements use 0xFE instead.** |

(Docs: RS06-EN §4.1.1, §4.1.3, §4.1.8, §4.1.10. Docs: OTA-EN sections 2–4. Observed: type 0 replies `00000NFE`; type 17 replies matched on type 0x11 with motor ID in bits 15..8 and status 0x00, via read-joints.py and move-joints.py.)

**Inference, not verified:** which host ID a motor puts in bits 7..0 of a reply to a type 1 frame. Type 1 carries no host ID, so the motor must use a stored or most-recently-seen host ID. The trial scripts checked type and motor ID only. The current scripts assume a dedicated host and check the destination byte as well. Verify it against a capture before relying on it (section 12).

---

## 3. Communication types

### 3.1 Summary

"Defined by" lists where the type is documented. "Moves / drops / persists" is explained in section 10.

| Type | Hex | Name (manual) | Direction | Reply | Defined by | Risk |
|---|---|---|---|---|---|---|
| 0 | 0x00 | Get device ID | H→M, and M→H unsolicited at power-on | type 0, low byte 0xFE, UID | all manuals | none |
| 1 | 0x01 | Operation control (MIT) | H→M | type 2 | all manuals | **moves** |
| 2 | 0x02 | Motor feedback data | M→H | | all manuals | none |
| 3 | 0x03 | Motor enable | H→M | type 2 | all manuals | **moves** (applies current setpoint) |
| 4 | 0x04 | Motor stop (also clear fault, version read) | H→M | type 2 | all manuals | **drops** J2/J3 |
| 5 | 0x05 | High-speed encoder calibration | H→M | unknown | OTA-EN enum, SPC, KS only | **never send** |
| 6 | 0x06 | Set mechanical zero | H→M | type 2 | all manuals | changes coordinates; may jump |
| 7 | 0x07 | Set CAN ID | H→M | type 0 | all manuals | changes ID immediately |
| 8 | 0x08 | Parameter write (old/host tool) | | unknown | OTA-EN enum, KS | unknown; do not send |
| 9 | 0x09 | Parameter read (old/host tool) | | unknown | OTA-EN enum, KS | unknown |
| 10 | 0x0A | Parameter update upload | | unknown | OTA-EN enum, KS | unknown |
| 11 | 0x0B | OTA start | H→M | type 11 | OTA-EN | **enters bootloader** |
| 12 | 0x0C | OTA info | H→M | type 12 | OTA-EN | firmware |
| 13 | 0x0D | OTA data | H→M | type 13 (OTA-PY; the OTA-EN table says 11) | OTA-EN | firmware |
| 14 | 0x0E | OTA end | H→M | type 14 | OTA-EN | firmware |
| 15 | 0x0F | Encoder calibration in progress | | unknown | OTA-EN enum, KS | unknown |
| 16 | 0x10 | Encoder calibration result | | unknown | OTA-EN enum, KS | unknown |
| 17 | 0x11 | Single parameter read | H→M | type 17 | all manuals | none |
| 18 | 0x12 | Single parameter write (volatile) | H→M | type 2 | all manuals | may move (setpoints) |
| 19 | 0x13 | Parameter string info | H→M (KS) | unknown | OTA-EN enum, KS | unknown |
| 20 | 0x14 | Enter braking mode | | unknown | OTA-EN enum, KS | unknown; do not send |
| 21 | 0x15 | Fault feedback | M→H | | all manuals | none |
| 22 | 0x16 | Save parameters | H→M | type 2 (manual) / type 0 (MB test) | all manuals | **persists** |
| 23 | 0x17 | Change baud rate | H→M | type 0 | all manuals | **persists**; motor goes silent at 1M |
| 24 | 0x18 | Active report on/off | H→M; then M→H periodic | periodic type 24 | all manuals | bus load |
| 25 | 0x19 | Protocol switch | H→M | type 0 | all manuals | **persists**; motor stops speaking this protocol |
| 26–31 | | none | | | nothing found | never send |

Sources: Docs: RS06-EN §4.1.1–§4.1.14; RS00-EN, RS00-CN and RS06-CN equivalents; RSxx-EN (all nine EN manuals define exactly types 0–4, 6, 7, 17, 18, 21–25). Docs: OTA-EN "Detailed process description" gives the enum `canComMode` for 0–21. Code: KS `actuator_types.rs` `CanComMode` (the same list, ending `ModeTotal = 22`); SPC `robstride_control.h` (`MOTOR_CALI 0x05 //高速编码器标定`, "high-speed encoder calibration").

**Name conflict for types 17–22 (Docs, two RobStride documents):**
- The OTA enum names 17 `CANCOM_SDO_READ`, 18 `CANCOM_SDO_WRITE`, 19 `PARA_STR_INFO`, 20 `MOTOR_BRAKE`, 21 `FAULT_WARN` and 22 `MODE_TOTAL` (the enum terminator).
- The user manuals use 17/18 for single-parameter read/write and 21 for fault feedback, which agrees with the OTA enum. They also define 22 as "save" and add 23–25.
- So the OTA enum is the older internal list, and 22–25 were added later. (Inference.)
- The RS00-CN manual marks types 22, 23 and 24 as "0.0.3.0 后为该协议" (this protocol applies after firmware 0.0.3.0).

### 3.2 Type 0: Get device ID (获取设备 ID)

| Field | Value |
|---|---|
| Purpose | Ping. Returns the motor's 64-bit MCU unique ID. |
| Request ID | `(0x00 << 24) \| (host << 8) \| motor`, e.g. `0000FD01` |
| Request data | 8 bytes, `00`. The manual's data field says "0". |
| Reply ID | `(0x00 << 24) \| (motor << 8) \| 0xFE`, e.g. `000001FE`. The reply goes to 0xFE, not to the host ID. |
| Reply data | 8-byte MCU UID, sent as stored. The manual gives no byte order; treat it as opaque bytes. |
| Unsolicited | At power-on each motor sends two type 0 frames carrying its UID: first `00007FFE` (motor ID field 0x7F, the factory default, whatever the configured ID), then `00000NFE` with the configured ID. |
| Endianness | n/a (opaque) |
| Preconditions | Motor powered (48 V). Works enabled or disabled. |
| Persistence | n/a |
| Safety | Read-only. The safest probe. |
| Sources | Docs: RS06-EN §4.1.1; OTA-EN section 1. Code: MB `motor.rs::ping_with_host_id`; PYS `examples/change_motor_id.py` comment ("电机上电会自动返回两帧，上面有电机id": the motor sends two frames on power-up that carry its ID). Observed: 16,107/16,107 pings answered, about 0.6 ms round trip, all seven UIDs recorded (section 11.1); power-on pair, NOTES §11.4. |

The PYS `bus.py` comment says type 0 frames "will be recognized as a non-extended ID frame ... common while the motor drops off and reconnects". **Contradiction with Observed:** both power-on announcements arrived here as extended frames. The comment probably describes a python-can parsing quirk, not motor behaviour. (Inference.)

### 3.3 Type 1: Operation control / MIT (运控模式电机控制指令)

| Field | Value |
|---|---|
| Purpose | MIT impedance command: target position, velocity, Kp, Kd and feed-forward torque. The motor computes `t_ref = Kd·(v_set − v_act) + Kp·(p_set − p_act) + t_ff` (RS06-EN §4.3.1). |
| Request ID | `(0x01 << 24) \| (tau_u16 << 8) \| motor`. Bits 23..8 are the torque u16, high byte in bits 23..16. **No host ID.** Torque 0 encodes to 0x7FFF, so a zero-torque frame for J1 has ID `017FFF01`. |
| Request data | `pos_u16 BE, vel_u16 BE, kp_u16 BE, kd_u16 BE` |
| Reply | type 2 status (section 5) |
| Endianness | Big-endian u16 ("high byte in front"). The torque is big-endian across ID bits 23..16, 15..8. |
| Encoding | section 4 |
| Preconditions | run_mode 0x7005 = 0 (power-on default). The motor must be enabled (type 3) to produce torque. |
| Persistence | Volatile. The motor holds the last setpoint until the next frame, a disable, or canTimeout (Inference from MIT semantics; manual §4.3.1 describes only the sequence). |
| Safety | **Moves the joint** when enabled. A wrongly built ID is dangerous: if you put the host ID in bits 15..8 as for other types, `0100FD01` encodes torque raw 0x00FD, which is −35.7 Nm feed-forward on RS06 or −13.9 Nm on RS00 (Inference; arithmetic from section 4). |
| Sources | Docs: RS06-EN §4.1.2, §4.3.1; RS00-CN 通信类型 1. Code: MB `protocol.rs::encode_mit_command`; PYS `bus.py::write_operation_frame`; ROS `motor_cfg.cpp`. Observed: section 11.3. Observed: t_ff in ID bits 23..8 works, and its sign follows the URDF joint axes (J3 held 7.3 N·m: TRIALS §2.4, §3.2). |

### 3.4 Type 2: Motor feedback (电机反馈数据)

| Field | Value |
|---|---|
| Purpose | Status reply from the motor |
| Sent when | In reply to types 1, 3, 4, 6, 18 and 22 (manual). Also as the periodic active report on older firmware (section 8.7). |
| ID | `(0x02 << 24) \| (status << 16) \| (motor << 8) \| host`, e.g. `028001FD` = J1, run mode, no faults |
| Data | `pos_u16 BE, vel_u16 BE, torque_u16 BE, temp_u16 BE` (temp in °C × 10) |
| Decode | section 5 |
| Sources | Docs: RS06-EN §4.1.3. Observed: every MIT frame in move-joints.py and trace-circle.py got a type 2 reply with the motor ID in bits 15..8. After enable, mode bits = 2 and fault bits 16..21 were clear (the script aborts otherwise). |

### 3.5 Type 3: Enable (电机使能运行)

| Field | Value |
|---|---|
| Purpose | Enter "Motor" (run) mode and start producing torque in the current run_mode |
| Request ID / data | `0300FD01`, 8 × `00`. The manual gives no data content; every implementation sends zeros. |
| Reply | type 2, mode bits = 2 |
| Preconditions | Set run_mode first (writes while enabled are unreliable: sections 7.1 and 7.7). In MIT mode, send a safe type 1 setpoint first (section 10.3). |
| Persistence | Volatile. Motors power up in reset mode (mode 0). |
| Safety | **Energises the motor and acts on whatever setpoint is current.** In MIT mode, the stale setpoint problem in section 10.4 (reBotArm_control_py PR #13). |
| Sources | Docs: RS06-EN §4.1.4, §4.3.1. Code: MB `motor.rs::enable` (waits 240 ms for a status ack); SCRIPTS move-joints.py. Observed: on every joint enabled with move-joints.py (J1, J4, J5, J6) and trace-circle.py (J1–J6), the reply was type 2 with mode 2 and no fault bits. |

The manual's own C sample for enable (RS06-EN §4.4.1) sets `data = master_id` and then overwrites it with `data = 0`, so it sends no host ID. This is a sample bug. (Docs; Inference that it is a bug.)

### 3.6 Type 4: Stop / clear fault / version read (电机停止运行)

| Field | Value |
|---|---|
| Purpose | Disable: back to reset mode, no torque. With `Byte0 = 1` it also clears faults. With `Byte0 = 0x00, Byte1 = 0xC4` it is the **version read**. |
| Request ID | `0400FD01` |
| Request data | Stop: 8 × `00` ("When the motor is running normally, 0 must be cleared in the data field"). Clear fault: `01 00 00 00 00 00 00 00`. Version read: `00 C4 00 00 00 00 00 00`. |
| Reply | type 2. For the version read it is a type 2 frame whose data is `00 C4 56 v3 v4 v5 v6 xx`. Bytes 3..6 are the version, high to low. |
| Preconditions | none |
| Persistence | Volatile |
| Safety | **Removes torque. J2/J3 (RS06, gravity-loaded, no brakes) drop.** The version read and the fault clear are also stops. Clearing a fault therefore always disables (Inference: type 4 is the only clear-fault frame in the private protocol). |
| Sources | Docs: RS06-EN §4.1.5 (including the "Version number read frame" table). Code: MB `protocol.rs` (version request `[0x00, 0xC4, 0…]`; signature check `00 C4 56`); MB #10 (hardware capture from RS03 ID 21: reply `020015FD` with data `00 C4 56 00 03 01 29 07` = 0.3.1.41). |

Version-read pitfall (Code, MB #10): the version reply is a type 2 frame. A decoder that treats every type 2 frame as status will read it as garbage; MB saw "1050 °C". Check for `00 C4 56` first.

### 3.7 Type 5: High-speed encoder calibration (undocumented in the user manuals)

Named `CANCOM_MOTOR_CALI` in OTA-EN and `MOTOR_CALI 0x05 //高速编码器标定` in SPC `robstride_control.h`. No user manual documents it, and no sample sends it. RobStride's PC tool offers "magnetic encoder calibration" (RS06-EN §3.3.2: needed after re-assembling the motor or re-wiring the phases). This frame probably triggers that (Inference). Calibration spins the motor and needs it unloaded. **Never send type 5 on an assembled arm.**

### 3.8 Type 6: Set mechanical zero (设置电机机械零位)

| Field | Value |
|---|---|
| Purpose | Make the current position the zero of the motor's coordinate |
| Request ID / data | `0600FD01`, `01 00 00 00 00 00 00 00` |
| Reply | type 2 |
| Preconditions | Allowed in CSP and MIT (operation control) modes, **blocked in PP** (RS06-EN §4.2.6). SPC and MotorBridge Studio send type 4 (disable) first. |
| Persistence | **Not stated in the manuals.** The zero itself is probably stored in MechOffset 0x2005 (Inference from the name). Seeed's and RobStride's tool flows follow it with a type 22 save (MotorBridge Studio: type 6, zero_sta = 1, type 22). Whether a type 6 zero survives a power cycle without type 22 is **unknown**. |
| Safety | Rewrites the coordinate frame. All joint limits, kinematics and stored poses shift. On old firmware, zeroing makes the motor jump towards its old target. On new firmware the target is set to 0, so it stays still (RS06-EN §4.2.6). Even on new firmware, the next host MIT frame still carries a target in the old coordinates, so an enabled joint would then move by the old offset (Inference). Zero only while disabled. |
| Sources | Docs: RS06-EN §4.1.6, §4.2.6. Code: SPC `robstride_control.c` (type 4, then type 6); MB `motor.rs::set_zero_position` (type 6 then a zero_sta = 1 write, 320 ms ack); MB CHANGELOG 0.5.2 (DLC 1 → 8); NOTES §4.2 (Studio zero flow). |

### 3.9 Type 7: Set CAN ID (设置电机 CAN_ID)

| Field | Value |
|---|---|
| Purpose | Change the motor's CAN ID, "effective immediately" |
| Request ID | `(0x07 << 24) \| (new_id << 16) \| (host << 8) \| old_id`, e.g. `070BFD01` sets J1 to 0x0B |
| Request data | **Not specified by the manual.** The RS06-CN example uses ID `07 01FD 7F` (new ID 0x01, host 0xFD, motor 0x7F) with 8 × `00`. MB sends the 8-byte UID from a fresh type 0 ping. PYS sends 8 × `00`. SPC sends whatever is left in its transmit buffer. |
| Reply | "Answer motor broadcast frame (see communication type 0)" (RS06-EN §4.1.7). The exact reply ID (old or new ID in bits 15..8? anything in bits 23..16?) is **unknown**. PYS reads bits 23..16 of the reply as the new ID; MB documents nothing. |
| Preconditions | SPC sends type 4 first. Only one motor should answer to the old ID. |
| Persistence | **Unclear.** PYS `examples/change_motor_id.py` says "Changing CAN ID is a persistent device configuration" and does not save. MB's API offers `id-set ... --store 1` (a type 22 afterwards). The manual says nothing. The ID lives in a 0x20xx parameter (CAN_ID 0x2009 on RS06, 0x200A on RS00), and the manual says 0x20xx parameters are saved by type 22. So send type 22 afterwards to be sure. (Inference.) |
| Safety | Breaks the joint map. A duplicate ID means two motors answer the same frames. |
| Sources | Docs: RS06-EN §4.1.7; RS06-CN 通信类型 7 example. Code: MB `motor.rs::set_device_id`, `ROBSTRIDE_API.md`; PYS `bus.py::write_id`; SPC `robstride_control.c`; KS `actuator.rs` (SetIDCommand puts `new_id << 8 \| host` in data_area_2). |

### 3.10 Types 8–16, 19, 20: host-tool, OTA and calibration types

Only the OTA types (11–14) are documented, and only for firmware upgrade:

| Type | OTA-EN name | Request | Reply |
|---|---|---|---|
| 11 | Upgrade start | ID `0B00FD0N` (data_area_2 = host); data = the 8-byte MCU UID from a type 0 reply | type 11; bits 23..16 = 0x00 success, 0x0F failure; bits 15..8 = motor; bits 7..0 = host |
| 12 | Upgrade info | data = `binsize u32 LE, PackNumber u32 LE` | type 12, same status layout |
| 13 | Upgrade data ("process frame") | bits 23..8 = packet counter; data = 8 bytes of firmware | The OTA-EN table says type **11**; OTA-PY only accepts a reply of the same type (13). Status layout as above. On failure, bytes 0..1 = resume position (u16 LE). |
| 14 | Upgrade end | bits 23..8 = 0; data bytes 0..3 = PackNumber | type 14; on failure, bytes 0..3 = current position |

(Docs: OTA-EN sections 2–4 and the Qt flow. Code: OTA-PY `send_and_wait_ack`. OTA-PY treats `FEEDBACK_FAILED = 0xF0`, while OTA-EN says 0x0F. Another small contradiction.)

Types 8, 9, 10, 15, 16, 19 and 20 appear only as enum names: `PARA_WRITE`, `PARA_READ`, `PARA_UPDATE`, `CALI_ING`, `CALI_RST`, `PARA_STR_INFO`, `MOTOR_BRAKE`. KS sends type 19 with only the host ID and zero data (`actuators/robstride00.rs::get_parameter_string_info`) and does not decode the reply. Their layouts, replies and effects are **unknown**. Type 20 ("enter braking mode") and the calibration types could plausibly change motor state. **Do not send any of them.** (Docs: OTA-EN enum. Code: KS. The risk assessment is Inference.)

### 3.11 Type 17: Single parameter read (单个参数读取)

| Field | Value |
|---|---|
| Purpose | Read one parameter from the 0x70xx table (and possibly others: section 6.7) |
| Request ID | `1100FD01` |
| Request data | `idx_lo idx_hi 00 00 00 00 00 00` |
| Reply ID | `(0x11 << 24) \| (status << 16) \| (motor << 8) \| host`, e.g. `110001FD`. status: `00` = success, `01` = failure. |
| Reply data | `idx_lo idx_hi 00 00 v0 v1 v2 v3`. Value little-endian in bytes 4..7. A 1-byte value is in byte 4; a 2-byte value in bytes 4..5. |
| Endianness | Index and value little-endian; f32 is IEEE-754 single, little-endian |
| Preconditions | none (works enabled or disabled) |
| Persistence | n/a |
| Safety | Read-only |
| Sources | Docs: RS06-EN §4.1.8, §4.1.16 (example: request `1100FD7F` + `1E 70 00…`; reply `11007FFD` + `1E 70 00 00 00 00 F0 41`, loc_kp = 30.0f). Code: MB `motor.rs` (echoed-index matching, MB #26; fail fast on non-zero status, CHANGELOG 0.6.1). Observed: section 11.4. |

Observed details (read-joints.py and move-joints.py):
- The reply echoes the index, little-endian, in bytes 0..1, with the value little-endian in bytes 4..7.
- Status bits 23..16 were `00` on every read the scripts made; they abort on non-zero.
- Values read: run_mode = 0; limit_torque = 36.0 (RS06) and 14.0 (RS00); zero_sta = 1 (all 7 motors: TRIALS §1); add_offset = 0.0; VBUS about 48 V; canTimeout 0x7028 = 0 (J1–J6: TRIALS §3.2).
- mechPos 0x7019 was read before each move.

### 3.12 Type 18: Single parameter write, volatile (单个参数写入，掉电丢失)

| Field | Value |
|---|---|
| Purpose | Write one 0x70xx parameter. "Lost in power failure." |
| Request ID | `1200FD01` |
| Request data | `idx_lo idx_hi 00 00 v0 v1 v2 v3`. Value little-endian. For u8 parameters only byte 4 is meaningful; send the rest as 0. |
| Reply | type 2 (Docs). MB does not wait for it by default: since 0.3.8, set `MOTORBRIDGE_ROBSTRIDE_WRITE_ACK_TIMEOUT_MS` to wait. |
| Read-back | Do a type 17 read to confirm. reBotArm_control_py PR #12 added retries for register writes (NOTES §4.3). |
| Endianness | little-endian |
| Preconditions | Mode and limit writes need the motor disabled to be reliable (sections 7.1 and 7.7). Setpoint writes (iq_ref, spd_ref, loc_ref) need the matching run_mode and an enabled motor to have an effect. |
| Persistence | Volatile. A following type 22 saves "all storable variables" (RS00-CN) or "the parameters starting with function code 0x20" (RS06-EN §4.1.9). Which 0x70xx values survive a save is **not stated** (section 13.2). |
| Safety | Setpoint writes move the joint. canTimeout, limit_torque, limit_cur and damper change protection behaviour. |
| Sources | Docs: RS06-EN §4.1.9. Code: MB `motor.rs::write_parameter`, CHANGELOG 0.3.8; PYS `bus.py` (u8 packed at byte 4). |

### 3.13 Type 21: Fault feedback (故障反馈帧)

| Field | Value |
|---|---|
| Purpose | Motor reports its fault and warning words |
| ID | `(0x15 << 24) \| (motor << 8) \| host`. The manual describes "bit15~8 motor CAN_ID, bit7~0 host CAN_ID"; bits 23..16 are not specified. |
| Data | bytes 0..3 = fault word (u32 LE), bytes 4..7 = warning word (u32 LE). Bit tables in section 5.3. |
| When sent | **Not documented.** Probably sent spontaneously when a fault or warning is raised (Inference). There is no documented request frame. |
| Sources | Docs: RS06-EN §4.1.10; RS00-EN §4.1.8. Code: MB `protocol.rs::decode_fault_report` (LE); SCRIPTS move-joints.py (aborts on any type 21 frame; none was received during the moves). |

### 3.14 Type 22: Save parameters (电机数据保存帧)

| Field | Value |
|---|---|
| Purpose | Write current values to flash. RS00-CN: "保存当前所有可存储变量" (save all currently storable variables), this protocol applies after firmware 0.0.3.0. RS06-EN §4.1.9: "With type 22, the parameter starting with function code 0x20 ... can be saved". SPC comment: makes the current single-parameter-table values the defaults; "after re-power the parameters keep the values from when this command ran". |
| Request ID / data | `1600FD01`, `01 02 03 04 05 06 07 08` |
| Reply | **Docs:** type 2 (RS06-EN §4.1.11; RS00-CN "应答电机反馈帧(见通信类型 2)", answer is the motor feedback frame, see type 2). **Code:** MB's regression test `save_parameters_accepts_non_status_device_reply` answers with a type 0 frame `000001FE` + `35 10 32 31 30 37 35 0D`. MB CHANGELOG 0.3.4 says it now accepts "valid device replies after communication type 22", because it was seeing "false control ack timeout" errors. This suggests some firmware replies with type 0 rather than type 2. **No evidence from this arm.** |
| Preconditions | Motor disabled (RobStride's PC tool requires standby to configure parameters: RS06-EN §3.3.4). |
| Persistence | **Persistent.** Everything currently in RAM that is storable, including mistakes. |
| Safety | No motion, but it commits any bad type 18 write, any zero change and any ID change. |
| Sources | Docs: RS06-EN §4.1.9, §4.1.11; RS00-CN 通信类型 22. Code: SPC `robstride_control.c`; MB `motor.rs::save_parameters` (500 ms, any reply). |

### 3.15 Type 23: Change baud rate (电机波特率修改帧)

| Field | Value |
|---|---|
| Request ID / data | `1700FD01`, `01 02 03 04 05 06 F_CMD xx`. F_CMD: `01` = 1M, `02` = 500K, `03` = 250K, `04` = 125K. |
| Byte 7 | Not specified in the manual. RS00-CN example: `00`. SPC: `08`. MB does not expose type 23. |
| Reply | type 0 (RS06-EN §4.1.12: "see communication type 0"). Exact ID **unknown**. |
| Effect | After a power cycle. The value is stored in `motor_baud` 0x2009 (RS00) or `baud` 0x2022 (RS06), so it is persistent (Inference from "re-power-on effect" and the parameter tables). |
| Safety | After the next power cycle the motor no longer talks at 1 Mbit/s. To recover, scan the other rates. |
| Sources | Docs: RS06-EN §4.1.12; RS00-CN 通信类型 23 (applies after 0.0.3.0). Code: SPC; MB `ROBSTRIDE_API.md` ("types 23/25 deliberately not exposed"). |

### 3.16 Type 24: Active report on/off (电机主动上报帧)

| Field | Value |
|---|---|
| Request ID / data | `1800FD01`, `01 02 03 04 05 06 F_CMD xx`. F_CMD `00` = off (default), `01` = on. Byte 7: `00` in the RS00-CN example and MB, `08` in SPC. |
| Reports | Periodic frames with ID `(0x18 << 24) \| (status << 16) \| (motor << 8) \| host` and the type 2 data layout. Default period 10 ms. Set the period with EPScan_time 0x7026 (1 = 10 ms, each +1 adds 5 ms). Minimum 10 ms (RS06-EN §3.3.2). |
| Old firmware | RS00-CN: "应答帧：（0.0.3.2 及以前为类型 2）": the report frame was type 2 for firmware 0.0.3.2 and earlier. RS06-EN §4.2.1 and §3.3.2 still say "Report type: Type 2". |
| Persistence | Volatile unless saved (Inference: it is a command, not a parameter write; no source says either way). |
| Safety | No motion. Each motor adds 100 frames/s at the default period: about 10% bus load for 7 motors (Inference, NOTES §6.1). |
| Sources | Docs: RS06-EN §4.1.13, §4.2.1; RS00-CN 通信类型 24. Code: MB `motor.rs::set_active_report` (`[1,2,3,4,5,6,cmd,0]`, no ack), MB #20 (type 24 confirmed by candump on a reBot Arm B601-RS), MB `protocol.rs` test capture `180002FD` + `80 03 7f c7 7f ff 01 22` (RS06 motor 2). |

### 3.17 Type 25: Protocol switch (电机协议修改帧)

| Field | Value |
|---|---|
| Request ID / data | `1900FD01`, `01 02 03 04 05 06 F_CMD xx`. F_CMD: `00` = private (default), `01` = CANopen, `02` = MIT protocol. Byte 7: `00` in the RS00-CN example (`01 02 03 04 05 06 00 00`) and MB; `08` in SPC. |
| Reply | type 0 (RS06-EN §4.1.14; RS00-CN). Exact ID **unknown**. |
| Effect | After a power cycle. Stored in `protocol_1` (0x2025 on RS06, 0x2022 on RS00). |
| Safety | **After the next power cycle the motor no longer understands this protocol.** Recovery is in section 9. |
| Sources | Docs: RS06-EN §4.1.14, §4.2.4; RS00-CN 通信类型 25. Code: MB `protocol.rs::encode_set_protocol`. |

### 3.18 Types 26–31

Not mentioned in any source read. Unknown. Never send them.

---

## 4. MIT (type 1) encoding

### 4.1 Field placement

| Field | Where | Width | Byte order | Range (per model, 4.4) |
|---|---|---|---|---|
| Feed-forward torque `t_ff` | ID bits 23..8 | u16 | high byte in bits 23..16 | −T_max … +T_max |
| Target position `p_set` | data bytes 0..1 | u16 | big-endian | −P_max … +P_max |
| Target velocity `v_set` | data bytes 2..3 | u16 | big-endian | −V_max … +V_max |
| Kp | data bytes 4..5 | u16 | big-endian | 0 … Kp_max (Nm/rad) |
| Kd | data bytes 6..7 | u16 | big-endian | 0 … Kd_max (Nm·s/rad) |

(Docs: RS06-EN §4.1.2: "After the conversion, the high byte is in front and the low byte is in [the back]". Code: MB `protocol.rs::encode_mit_command`; PYS `bus.py::write_operation_frame`; ROS `motor_cfg.cpp`. Observed: frames in section 11.3 produced the expected motion.)

**The torque-in-ID quirk.** Type 1 is the only private-protocol frame with no host ID; its "data area 2" carries torque instead. Consequences:
- Building type 1 IDs with the generic `(type << 24) | (host << 8) | motor` helper commands nearly full negative torque (section 3.3).
- Bits 23..16 of a type 1 ID change with torque, so a SocketCAN filter on outgoing IDs, or a log grep for `0100FD`, will not match. (Inference.)

### 4.2 Float-to-integer formulas and rounding

| Source | Encode | Decode | Rounding |
|---|---|---|---|
| Manual sample `float_to_uint` (RS06-EN §4.4; same in every manual) | clamp x to [x_min, x_max]; `(int)((x − x_min) · (2^bits − 1) / span)` | Not in the sample. The prose says "[0~65535] corresponds to (−4π~4π)", i.e. linear. | Truncation (C cast) |
| SPC `robstride_control.c` | as the manual | `u / 65535 · span + x_min` | truncation |
| MB `protocol.rs` | pos/vel/torque: `(u16)((clamp(x, −max, max) / max + 1) · 0x7FFF)`; kp/kd: `(u16)(clamp(k, 0, kmax) / kmax · 0xFFFF)` | `(u / 0x7FFF − 1) · max` | truncation |
| PYS `bus.py` | `int((x / max + 1) · 0x7FFF)`; kp `int(kp / kmax · 0xFFFF)` | `(u / 0x7FFF − 1) · max` | truncation |
| SCRIPTS move-joints.py | `round(x / max · 32767) + 32767`; kp/kd `round(clamp(k) / kmax · 65535)` | `(u − 32767) / 32767 · max` | Python `round` (half to even) |
| MB `robstride_mit/objects.rs` (MIT protocol, 12-bit fields) | `round((clamp(x) − min) · (2^bits − 1) / span)` | `u · span / (2^bits − 1) + min` | round to nearest |

What this means in practice (Inference, arithmetic):
- All the formulas agree to within 1 LSB.
  - Zero position, velocity or torque encodes to **0x7FFF** in all of them.
  - Full scale: the manual gives 0xFFFF for +max; MB and PYS give 0xFFFE.
  - The manual's exact zero is at 32767.5, so 0x7FFF decodes to −0.19 mrad (RS06/RS00 position). That is negligible.
- One position LSB is 8π / 65535 = 0.38 mrad (0.022°).
- One Kp LSB is 0.076 Nm/rad on RS06 and 0.0076 Nm/rad on RS00.
- Observed difference: kp 50 on RS00 is 6553.5 LSB. move-joints.py sends `0x199A` (rounded). The manual's truncation would give `0x1999`. Both are within 0.004 Nm/rad of 50.
- **Recommendation:** use the manual's linear map (`(x − min) · 65535 / span`). Either truncate (as the manual does) or round; the difference cannot be observed. Clamp before converting. Note that kp/kd have no negative half.

### 4.3 Status decode uses the same maps

Type 2/24 position, velocity and torque use the same per-model ranges as type 1 (RS06-EN §4.1.3: "[0~65535] corresponding to (−4π~4π)", "(−50rad/s~50rad/s)", "(−36Nm~36Nm)"). Temperature is not scaled this way: it is `u16 / 10` in °C.

### 4.4 Per-model scaling table (every RobStride CAN 2.0 model)

From each manual's type 1 table and its `#define` block in §4.4 (RobStride's sample code):

| Model | P range (rad) | V range (rad/s) | T range (Nm) | Kp range | Kd range | Notes |
|---|---|---|---|---|---|---|
| **RS00 (J4–J7)** | ±12.57 (±4π) | ±33 | ±14 | 0–500 | 0–5 | `#define P_MIN -12.57f //0.0.2.6 is 12.5 before and 12.57 after`. RS00-CN: "0.0.2.6 及之前为 12.5，之后为 12.57", i.e. 12.5 up to and **including** 0.0.2.6. RS00-EN `V_MIN 33.0f` is missing its minus sign (typo; RS00-CN has −33). |
| RS01 | ±12.57 | ±44 | ±17 | 0–500 | 0–5 | |
| RS02 | ±12.57 | ±44 | ±17 | 0–500 | 0–5 | Code: MB PR #37: firmware ≤ 0.2.2.11 maps position over **±12.5** ("rs-02-p12.5"; verified on a MakerMods arm). BRIDGE uses ±12.5 / ±44 / ±17. |
| RS02-IP67 | ±12.57 | ±44 | ±17 | 0–500 | 0–5 | same defines as RS02 |
| RS03 | ±12.57 | ±20 | ±60 | 0–5000 | 0–100 | |
| RS04 | ±12.57 | ±15 | ±120 | 0–5000 | 0–100 | The MIT-protocol torque text reads "(120 ~ 120)" (missing minus) |
| RS05 | ±12.57 | ±50 | ±5.5 | 0–500 | 0–5 | |
| **RS06 (J1–J3)** | ±12.57 (±4π) | ±50 | ±36 | 0–5000 | 0–100 | |
| EL05 | ±12.57 | ±50 | ±5.5 in `#define`; **±6** in the type 1/2 tables and limit_torque "0 to 6Nm" | 0–500 | 0–5 | internal contradiction |
| RS10P | ±12.57 | ±13 | ±42 | 0–500 | 0–5 | `V_MIN 13.0f` missing minus. Carries the same "0.0.2.6 ... 12.5" comment as RS00, probably copied. |

(Docs: RS00-EN, RS01-EN, RS02-EN, RS02IP67-EN, RS03-EN, RS04-EN, RS05-EN, RS06-EN, EL05-EN, RS10P-EN §4.1.2 and §4.4; RS00-CN, RS06-CN.)

**P range: 12.57 versus 4π.** The manual tables say "−4π~4π" (EN) or "−12.57f~12.57f" (CN). The `#define`s use 12.57f, which is 4π rounded (4π = 12.56637). The difference is 0.03%, about 0.0034 rad at full scale and nothing near zero. MB, PYS, KS and SCRIPTS use 4π. (Docs; Inference for the size of the effect.)

**Firmware differences:**

| Firmware | Difference | Source |
|---|---|---|
| RS00 (and RS10P per its comment) ≤ 0.0.2.6 | P range ±12.5 instead of ±12.57 | Docs: RS00-EN/CN, RS10P-EN `#define` comment |
| RS02 ≤ 0.2.2.11 | P range ±12.5; five-byte fault word; missing run-mode replies | Code: MB PR #37 |
| Older firmware (all models) | Position feedback was not multi-turn; "Type 2 update" changed it to "periodic looping within −4π–4π (enables cycle counting)" and requires P_MIN/P_MAX = ±12.57 | Docs: RS06-EN §4.2.3 |
| RS00 ≤ 0.0.3.2 | Active reports are type 2, not type 24 | Docs: RS00-CN 通信类型 24 |
| RS00 < 0.0.3.0 | Types 22, 23 and 24 differ ("0.0.3.0 后为该协议") | Docs: RS00-CN |
| Old vs new firmware | Zeroing in MIT/CSP either jumps (old) or stays still (new) | Docs: RS06-EN §4.2.6 |

The firmware versions on this arm are **unknown**. The only documented way to read them is the type 4 version frame, which disables the motor (section 8.9). MB #10 reports that the AppCodeVersion strings 0x1003–0x1006 do not answer type 17 reads.

**Contradicting code tables (Code; do not use them for this arm):**

| Source | RS00 V / T | RS06 V / T | Other differences from the manuals |
|---|---|---|---|
| PYS `table.py` | 50 / 17 | 20 / 60 | rs-03 V 50; rs-05 V 33 / T 17 |
| ROS `motor_cfg.h` | 50 / 17 | 20 / 36 | rs-03 V 50; rs-05 V 33 / T 17 |
| MB `motor.rs` (v0.6.1) | 33 / 14 | 50 / 36 | rs-05 50 / 5.5, rs-05el 50 / 6: matches the manuals. Fixed in 0.4.9/0.5.0 (rs-00 V 50→33; rs-06 V 20→50; tmax corrections). |
| KS `robstride00.rs` | 33 / 14 | (no RS06) | matches the manual |

**Hardware evidence on this arm (Observed, section 11.3):**
- J1 (RS06) was commanded with kp raw `028F` and kd raw `07AE`. These are kp 50 / kd 3 under the manual's 0–5000 / 0–100 ranges.
- J4 (RS00) was commanded with `199A` / `FFFF`: kp 50 / kd 5 under 0–500 / 0–5.
- The joints held with torques consistent with kp = 50 Nm/rad. For example, J5 gave 0.77 Nm at 0.94° error, where kp 50 predicts 0.82 Nm.
  - Had the RS00 Kp range been 5000, the same raw value would have been 500 Nm/rad and the torque about 10 times larger.
  - This supports the manual Kp ranges. It does not pin them to better than roughly ±10–20%.
- Type 2 position decoded with ±4π agreed with mechPos (0x7019) within 1° on every enable. That is consistent with P = 4π. A ±12.5 map would differ by only 0.5% of the reading, so this check cannot tell 12.5 and 12.57 apart.
- limit_torque 0x700B read 36.0 on RS06 and 14.0 on RS00, matching the manuals' T ranges.
- **Feed-forward torque scale (RS06):** in the circle trials, J3 carried 7.3 N·m of URDF gravity torque. It was sent as t_ff in ID bits 23..8 with the ±36 Nm map, and held with 0.07–0.13° error at kp 150, a residual of 0.18–0.34 N·m (TRIALS §2.4).
  - The sign of t_ff matched the URDF axes.
  - Had the true range been ±60 Nm (PYS `table.py`), the same raw value would have meant about 12.2 N·m, and the excess would have shown as about 1.9° of error.
  - This supports T = ±36 for RS06 to within a few percent. It is not independent of the kp scale and the URDF masses: GRAV's model scale 0.95 was applied, and it was itself fitted assuming kp is exact.
- The velocity range was not exercised in a way that tests it, because every command used v_set = 0 (TRIALS §5.2).

---

## 5. Status decode

### 5.1 Type 2 and type 24 identifier bits

| ID bits | Meaning | Notes |
|---|---|---|
| 28..24 | 0x02 (feedback) or 0x18 (active report) | |
| 23..22 | Mode: 0 = Reset (disabled), 1 = Cali (calibration), 2 = Motor (running/enabled) | |
| 21 | Uncalibrated | RS06-EN lists "bit21: uncalibrated" and also "bit20: Uncalibrated" (a duplicate line); bit 20 is stall |
| 20 | Stall / overload ("Gridlock overload fault"; CN 堵转过载故障) | |
| 19 | Magnetic encoder fault | |
| 18 | Over-temperature | |
| 17 | EN: "Three-phase overcurrent fault" / "Three-phase current fault"; CN: 驱动故障 ("driver fault") | translations differ |
| 16 | Under-voltage | |
| 15..8 | Motor CAN ID | |
| 7..0 | Host CAN ID | |

Data, all u16 big-endian: bytes 0..1 position, 2..3 velocity, 4..5 torque, 6..7 temperature × 10 (°C).

Sources: Docs: RS06-EN §4.1.3, §4.1.13; RS00-CN 通信类型 2/24. Code: MB `protocol.rs::decode_status_frame` (mode = `extra >> 14`; test vector `[0x80,0x00,0x7F,0xFF,0x80,0x12,0x01,0x2C]`); ROS and EDU (`(can_id >> 22) & 0x03` mode, `(can_id >> 16) & 0x3F` faults). Observed: mode 2 and clear fault bits after enable (move-joints.py checks both).

KS `actuator.rs` labels bits 16..21 differently: 5 uncalibrated, 4 "hall encoding", 3 "magnetic encoding", 2 over-temperature, 1 over-current, 0 under-voltage. That is 21 uncalibrated, 20 hall, 19 magnetic, 18 OT, 17 OC, 16 UV. Its bit 20 name ("hall encoding") disagrees with the manual's "stall/overload". (Code; the manual is authoritative.)

### 5.2 Mode values

| Mode | Name (manual) | Meaning |
|---|---|---|
| 0 | Reset | Disabled, no torque. State at power-on, after type 4, and after canTimeout. |
| 1 | Cali | Calibrating (encoder calibration from the PC tool) |
| 2 | Motor | Enabled, in the current run_mode |
| 3 | (undefined) | |

(Docs: RS06-EN §4.1.3, §3.3.6. The "after canTimeout" entry is from §3.3.6: "enters the reset mode".)

### 5.3 Type 21 fault word (bytes 0..3, u32 LE) and warning word (bytes 4..7, u32 LE)

| Bit | Fault | Notes |
|---|---|---|
| 0 | Motor over-temperature (thermistor) | default threshold: RS00-EN and RS00-CN 145 °C; RS06-EN 135 °C in §4.1.10 but 145 °C in §3.3.7 and §6.8; RS06-CN 145 °C; RS01-EN 103 °C |
| 1 | Driver chip fault | |
| 2 | Under-voltage (below 12 V) | |
| 3 | Over-voltage (above 60 V) | |
| 4 | Phase B current-sampling over-current | |
| 5 | Phase C current-sampling over-current | |
| 6 | (not listed) | |
| 7 | Encoder not calibrated | |
| 8 | Hardware identification fault | |
| 9 | Position initialisation fault | |
| 10–13 | (not listed) | |
| 14 | Stall / overload algorithm protection (I²t) | |
| 15 | (not listed) | |
| 16 | Phase A current-sampling over-current | |
| 17–31 | (not listed) | |

| Warning bit | Meaning |
|---|---|
| 0 | Motor over-temperature warning. Default threshold 135 °C (RS00-EN, RS06-EN), 145 °C (RS06-CN). |

Sources: Docs: RS06-EN §4.1.10, §3.3.7; RS00-EN §4.1.8, §3.3.7; RS00-CN, RS06-CN 通信类型 21. Code: MB `protocol.rs::decode_fault_report`.

Code disagreements (do not copy them):
- KS `actuator.rs` maps phase A, C and B over-current to bits 13, 12 and 11.
- PYS `bus.py` reads "stall" from **warning** bit 14 instead of fault bit 14.
- MB PR #37: legacy RS02 firmware sends a five-byte fault word.

### 5.4 Other places the same fault information appears

| Where | Layout | Access |
|---|---|---|
| 0x3022 `faultSta` (u32) | Same bit meanings as the type 21 fault word (§3.3.7 lists bits 16, 14, 9, 8, 7, 5, 4, 3, 2, 1, 0) | PC tool. Over CAN, disputed (6.7). |
| 0x3023 `warnSta` (u32) | warning word | as above |
| 0x3024 `drv_fault`, 0x3025 `drv_temp` | Driver chip fault codes 1 and 2. The manual tabulates them only as images (not extracted). | as above |
| MIT protocol (11-bit) fault reply | Byte 0 = motor ID; bytes 1..4 = fault value. The RS06-EN §6.8 list shows only bits 14, 7, 3, 2, 1, 0; RS00-EN §6.8 shows the full list. | section 9.1 |

### 5.5 Version-read reply is not a status frame

A type 2 frame whose data starts `00 C4 56` is the reply to the type 4 version read (section 3.6), not a status frame. Bytes 3..6 hold the version, high to low; MB decodes `00 03 01 29` as 0.3.1.41. Byte 7 is undocumented (`07` in the MB capture). (Docs: RS06-EN §4.1.5. Code: MB #10.)

---

## 6. Parameters

### 6.1 Index spaces

| Range | What | Over CAN (private protocol) |
|---|---|---|
| 0x0000–0x0001 | Name, BarCode (strings) | No documented way. Strings do not fit type 17's 4-byte value; type 19 "PARA_STR_INFO" may be the path (unknown). |
| 0x1000–0x1007 | Boot and app version strings, build dates, code name | MB #10: 0x1003–0x1006 "did not answer type 17 reads" (validated on RS00/02/03/05). |
| 0x20xx | Stored configuration, edited in the PC tool. Model-specific layout (6.4, 6.5). | Not in the manuals' CAN-accessible list. Saved by type 22 ("the parameter starting with function code 0x20 ... can be saved", RS06-EN §4.1.9). Whether type 17/18 reach 0x20xx directly is **unknown**. |
| 0x30xx | Read-only observation values (6.6) | **Disputed** (6.7) |
| 0x70xx | The "read and write a single parameter list" (6.2) | Yes: types 17 and 18 (Docs, Observed) |

(Docs: RS06-EN §3.3.4 tables, §4.1.15.)

The PC-tool tables in §3.3.4 come with this warning (RS06-EN §3.3.4): "The parameter table must be configured while the motor is in standby mode. If the motor is running, the parameter table refresh cannot be performed". It also says: "Please do not change the torque limit, protection temperature and overtemperature time of the motor."

### 6.2 0x70xx: the CAN parameter list (types 17/18)

The values are RS06; RS00 values are in [brackets] where they differ. "Saved?" means "survives power-off": type 18 writes are volatile (§4.1.9). After a type 22, the value persists if it belongs to the storable set. The manual does not say which 0x70xx entries are storable. Entries with an obvious 0x20xx twin (marked "twin") are probably stored there (Inference). Pure setpoints and read-only values are not.

| Index | Name | Type | Unit | Range | Default | R/W | Saved? | What it does |
|---|---|---|---|---|---|---|---|---|
| 0x7005 | run_mode | uint8 (MB: i8) | | 0 MIT/operation control, 1 PP, 2 velocity, 3 current, 5 CSP | 0 at power-on (Observed: 0) | W/R | Not stated. Power-on value observed 0. | Selects the control loop (section 7). The manual says to switch only when stopped. |
| 0x7006 | iq_ref | float | A | ±57 [±16] | | W/R | no (setpoint) | Current-mode q-axis current command |
| 0x700A | spd_ref | float | rad/s | ±50 [±33] | | W/R | no (setpoint) | Velocity-mode command |
| 0x700B | limit_torque | float | Nm | 0–36 [0–14] | Observed 36.0 [14.0] | W/R | twin 0x2007 (RS00 limit_torque; RS06 0x2007 "status1", "torque limitation" in EN) | Torque limit applied in all modes (Inference from name; the manual says only "torque limit") |
| 0x7010 | cur_kp | float | | | 0.17 | W/R | twin 0x2012 (default 0.025: conflicting defaults) | Current-loop Kp |
| 0x7011 | cur_ki | float | | | 0.012 | W/R | twin 0x2013 (0.0258) | Current-loop Ki |
| 0x7014 | cur_filt_gain | float | | 0–1.0 | 0.1 | W/R | twin 0x2011 (0.9) | Current filter coefficient |
| 0x7016 | loc_ref | float | rad | | | W/R | no (setpoint) | Position command in PP and CSP |
| 0x7017 | limit_spd | float | rad/s | 0–50 [0–33] | | W/R | twin 0x2018 | **CSP** speed limit (not used by PP: MB CHANGELOG 0.5.1) |
| 0x7018 | limit_cur | float | A | 0–57 [0–16] | | W/R | twin 0x2019 | Current limit in velocity and position modes |
| 0x7019 | mechPos | float | rad | | | R | n/a | Load-side multi-turn mechanical angle (Observed: read before each move) |
| 0x701A | iqf | float | A | ±57 [±16] | | R | n/a | Filtered Iq. Not velocity (reBotArm_control_py PR #33, NOTES §4.3). |
| 0x701B | mechVel | float | rad/s | ±50 [±33] | | R | n/a | Load-side speed. GRAV says "mechVel (0x701A) is not rad/s on this firmware (measured 2.6–4.8× vs dq/dt with inconsistent sign)", but 0x701A is iqf in every manual. Inference: that finding fits reading iqf by mistake (compare PR #33), so it says nothing about 0x701B. TRIALS §6 calls 0x701B unreliable on the strength of GRAV. Not tested on this arm. |
| 0x701C | VBUS | float | V | | | R | n/a | Bus voltage (Observed: about 48 V) |
| 0x701E | loc_kp | float | | | 40 (table); the §4.1.16 example returns 30.0 | W/R | twin 0x2016 (30) | Position-loop Kp (PP/CSP) |
| 0x701F | spd_kp | float | | | 6 | W/R | twin 0x2014 (2) | Speed-loop Kp |
| 0x7020 | spd_ki | float | | | 0.02 | W/R | twin 0x2015 (0.021) | Speed-loop Ki |
| 0x7021 | spd_filt_gain | float | | | 0.1 | **W** (RS06-EN) / W/R (RS00-EN, CN) | twin 0x2017 | Speed filter |
| 0x7022 | acc_rad | float | rad/s² | | 20 | W (RS06-EN) / W/R | RS00 twin 0x201e spd_step_value? (Inference) | Velocity-mode acceleration |
| 0x7024 | vel_max | float | rad/s | | 10 | W (RS06-EN) / W/R | RS00 twin 0x201f | PP profile speed. Writing 0 during a move is the documented PP emergency stop. |
| 0x7025 | acc_set | float | rad/s² | | 10 | W (RS06-EN) / W/R | RS00 twin 0x2020 | PP acceleration (and deceleration unless acc_stutus = 1) |
| 0x7026 | EPScan_time | uint16 | 1 = 10 ms, +1 = +5 ms | | 1 | W/R | unknown | Active-report period |
| 0x7028 | canTimeout | uint32 | 20000 = 1 s | RS06 0x200b max 100000 (5 s) | 0 (off); Observed 0 on J1–J6 (TRIALS §3.2) | W/R | twin CAN_TIMEOUT (0x200b RS06, 0x200c RS00) | CAN watchdog: no CAN command for this long and the motor enters reset mode (8.10) |
| 0x7029 | zero_sta | uint8 | | 0 or 1 | 0 (Observed on this arm: 1) | W/R | **yes, with type 22** (§4.2.2: "requires saving via Type 22") | Power-on position range: 0 → 0…2π, 1 → −π…π (8.3) |
| 0x702A | damper | uint8 | | 0/1 (0x2026 lists max 20) | 0 | W/R | twin 0x2026 (RS06) / 0x2023 (RS00) | 0 = post-power-off anti-backdrive damping on; 1 = off (§4.2.5) |
| 0x702B | add_offset | float | rad | ±7 (0x2027 RS06 / 0x2024 RS00) | 0 (Observed: 0.0) | W/R | twin; takes effect after a power cycle (RS00-EN §4.2.7 example) | Zero offset added to the zero point (8.3) |
| 0x702C | alveolous_open | uint8 | | 0/1 | 0 | W/R | unknown | Cogging compensation on (MIT mode only), after a cogging calibration |
| 0x702D | iq_test | uint8 | | 0/1 | 0 | W/R | unknown | Longer, more accurate initialisation calibration at power-on |
| 0x702E | dcc_set | float | rad/s² | | 10 | W/R | unknown | PP deceleration when acc_stutus = 1 ("normally disabled") |

Sources: Docs: RS06-EN §4.1.15; RS00-EN §4.1.13; RS00-CN and RS06-CN 可读写单个参数列表 (single-parameter read/write list). Code: MB `registers.rs` (types; 0x7005 Int8, CHANGELOG 0.6.0; 0x7026 u16; 0x702A/0x702C/0x702D u8, CHANGELOG 0.6.1). Observed: section 11.4.

Notes:
- **Indices 0x7023 and 0x7027 are not listed.** acc_stutus and max_alve are mentioned in prose (§4.2.9–4.2.10) but appear in no table, so their indices are unknown.
- **run_mode type:** the manual says uint8; MB declares Int8 and rejects u8 writes (CHANGELOG 0.6.0, MB #21). The wire encoding is identical for 0–5 (byte 4).
- **Writing u8 parameters:** put the value in byte 4 and zero bytes 5..7 (PYS `struct.pack("<BBH", value, 0, 0)`). Reads return the value in byte 4; ignore bytes 5..7 (Docs: §4.1.8 "1 byte of data ... Byte4"). EPScan_time (u16): bytes 4..5 LE. canTimeout (u32): bytes 4..7 LE.

### 6.3 0x0000 and 0x1000: identity strings (PC tool)

| Index | Name | Type | Access | Example value (manual) |
|---|---|---|---|---|
| 0x0000 | Name | String | R/W | |
| 0x0001 | BarCode | String | R/W | |
| 0x1000 | BootCodeVersion | String | R | 0.1.5 |
| 0x1001 | BootBuildDate | String | R | Mar 16 2022 |
| 0x1002 | BootBuildTime | String | R | 20:22:09 |
| 0x1003 | AppCodeVersion | String | R | 0.0.0.1 ("motor program version number") |
| 0x1004 | AppGitVersion | String | R | 7b844b0fM |
| 0x1005 | AppBuildDate | String | R | Apr 14 2022 |
| 0x1006 | AppBuildTime | String | R | 20:30:22 |
| 0x1007 | AppCodeName | String | R | Lingzu_motor |

(Docs: RS06-EN §3.3.4. Code: MB #10 for the CAN read failure.)

### 6.4 0x20xx stored configuration, RS06 (J1–J3)

Edited in the PC tool. Type 22 saves them. "Attr" is the manual's attribute column: 设定 "Settings" (set by the tool), 配置 "disposition" (configuration), 读/写 R/W. Remarks in the RS06-EN table are shifted by one row around 0x2009–0x200c; this table follows RS06-CN, which is aligned.

| Index | Name | Type | Attr | Min | Max | Example / default | Meaning |
|---|---|---|---|---|---|---|---|
| 0x2000–0x2003 | echoPara1–4 | uint16 | config | 5 | 74 | 5 | (not described) |
| 0x2004 | echoFreHz | uint32 | R/W | 1 | 10000 | 500 | (not described) |
| 0x2005 | MechOffset | float | set | −7 | 7 | 4.619583 | Magnetic encoder angle offset (where a zero lives: Inference) |
| 0x2006 | chasu_offset | float | R/W | −50 | 50 | 4.52 | reserved |
| 0x2007 | status1 | float | R/W | 0 / −10 | 17 / 10 | 17 (EN) / 0 (CN) | EN: "Torque limitation"; CN: reserved |
| 0x2008 | I_FW_MAX | float | R/W | 0 | 33 | 0 | Field-weakening current |
| 0x2009 | **CAN_ID** | uint8 | set | 0 | 127 | 1 | This node's ID |
| 0x200a | **CAN_MASTER** | uint8 | set | 0 | 127 | 0 | Host ID |
| 0x200b | **CAN_TIMEOUT** | uint32 | R/W | 0 | 100000 | 0 | CAN timeout threshold (20000 = 1 s) |
| 0x200c | status2 | int16 | R/W | 0 | 1500 | 0 | reserved |
| 0x200d | status3 | uint32 | R/W | 1000 | 1000000 | 0 | reserved |
| 0x200e | status4 | float | R/W | 1 | 64 | 0 | reserved |
| 0x200f | status5 | float | R/W | 1 | 64 | 0 | reserved |
| 0x2010 | status6 | uint8 | R/W | 0 | 1 | 0 | reserved |
| 0x2011 | cur_filt_gain | float | R/W | 0 | 1 | 0.9 | current filter |
| 0x2012 | cur_kp | float | R/W | 0 | 200 | 0.025 | current Kp |
| 0x2013 | cur_ki | float | R/W | 0 | 200 | 0.0258 | current Ki |
| 0x2014 | spd_kp | float | R/W | 0 | 200 | 2 | speed Kp |
| 0x2015 | spd_ki | float | R/W | 0 | 200 | 0.021 | speed Ki |
| 0x2016 | loc_kp | float | R/W | 0 | 200 | 30 | position Kp |
| 0x2017 | spd_filt_gain | float | R/W | 0 | 1 | 0.1 | speed filter |
| 0x2018 | limit_spd | float | R/W | 0 | 200 | 2 | position-mode speed limit |
| 0x2019 | limit_cur | float | R/W | 0 | 23 | 23 | position/velocity current limit. 23 A looks copied from RS01; the RS06 0x7018 range is 0–57 A. |
| 0x201a | limit_a | float | R/W | 0 | 100 | 0 | velocity-mode acceleration coefficient |
| 0x201b–0x2021 | fault1–fault7 | uint32 | R/W | 0 | 30000 | 0 | reserved |
| 0x2022 | **baud** | uint8 | R/W | 0 | 10 | 0 | baud-rate flag (type 23 target) |
| 0x2023 | **zero_sta** | uint8 | R/W | | | 0 | zero flag (EN remark says "Baud rate flag bit", a copy error) |
| 0x2024 | position_offset | float | R/W | | | 0 | position offset coefficient |
| 0x2025 | **protocol_1** | uint8 | R/W | | | 0 | protocol flag (type 25 target) |
| 0x2026 | damper | uint8 | R/W | 20 (sic) | 0 | 0 | damping switch |
| 0x2027 | add_offset (CN: add_offset1) | float | R/W | −7 | 7 | 0 | position offset |

(Docs: RS06-EN §3.3.4; RS06-CN §3.3.4.)

### 6.5 0x20xx stored configuration, RS00 (J4–J7): a different layout

| Index | Name | Type | Min | Max | Default | Meaning |
|---|---|---|---|---|---|---|
| 0x2000–0x2004 | as RS06 | | | | | |
| 0x2005 | MechOffset | float | −7 | 7 | 4.619583 | encoder angle offset |
| 0x2006 | MechPos_init | float | −50 | 50 | 4.52 | reserved |
| 0x2007 | **limit_torque** | float | 0 | 17 | 17 | torque limit. 17 exceeds RS00's 14 Nm MIT range; probably copied from RS01 (Inference). This arm reads 0x700B = 14.0. |
| 0x2008 | I_FW_MAX | float | 0 | 33 | 0 | field weakening |
| 0x2009 | **motor_baud** | uint8 | 0 | 20 | 1 | baud flag |
| 0x200a | **CAN_ID** | uint8 | 0 | 127 | 1 | node ID |
| 0x200b | **CAN_MASTER** | uint8 | 0 | 127 | 0 | host ID |
| 0x200c | **CAN_TIMEOUT** | uint32 | 0 | 100000 | 0 | CAN timeout |
| 0x200d | status2 | int16 | 0 | 1500 | 800 | reserved |
| 0x200e | status3 | uint32 | 1000 | 1000000 | 20000 | reserved |
| 0x200f | status1 | float | 1 | 64 | 7.75 | reserved |
| 0x2010 | Status6 | uint8 | 0 | 1 | 1 | reserved |
| 0x2011–0x2019 | cur_filt_gain … limit_cur | | | | as RS06 (0.9, 0.025, 0.0258, 2, 0.021, 30, 0.1, 2, 23) | as RS06 |
| 0x201a | (unnamed; EN: loc_ref_filt_gain) | float | 0 | 100 | 0 | reserved |
| 0x201b | limit_loc | float | 0 | 100 | 0 | reserved |
| 0x201c | position_offset | float | 0 | 27 | 0 | high-speed-side offset |
| 0x201d | (unnamed; EN: chasu_angle_offset) | float | 0 | 27 | 0 | low-speed-side offset |
| 0x201e | spd_step_value | float | 0 | 150 | | velocity-mode acceleration |
| 0x201f | vel_max | float | 0 | 20 | | PP speed |
| 0x2020 | acc_set | float | 0 | 1000 | | PP acceleration |
| 0x2021 | **zero_sta** | float (CN) | 0 | 100 | 0 | zero flag. The type differs from 0x7029 uint8. |
| 0x2022 | **protocol_1** | uint8 | | | 0 | protocol flag |
| 0x2023 | damper | uint8 | 0 | 20 | 0 | damping switch |
| 0x2024 | add_offset | float | −7 | 7 | 0 | position offset |

(Docs: RS00-EN §3.3.4; RS00-CN §3.3.4.)

Across the other models (Docs, RSxx-EN §3.3.4):
- RS01, RS02, RS05, EL05 and RS10P follow the RS00 layout (`0x2009 motor_baud`, `0x200a CAN_ID`). On RS01 protocol_1 is at 0x2020; on RS02 zero_sta is at 0x201e and protocol_1 at 0x201f.
- RS03 follows the RS06 layout (`0x2009 CAN_ID`, `0x2022 baud`, `0x2023 zero_sta`, `0x2026 damper`).
- **So the 0x20xx layout is model-specific (and probably firmware-specific). Never hard-code one table for both RS00 and RS06.**
- MB `registers.rs` uses the RS00 layout for every model (e.g. `ProtocolFlag = 0x2022`). On RS06 0x2022 is `baud`. (Code vs Docs.)

### 6.6 0x30xx observation values

All read-only. RS06 layout (RS06-EN, RS06-CN §3.3.4):

| Index | Name | Type | Meaning |
|---|---|---|---|
| 0x3000–0x3003 | timeUse0–3 | uint16 | timing |
| 0x3004 | encoderRaw | int16 | magnetic encoder raw |
| 0x3005 | mcuTemp | int16 | MCU temperature × 10 |
| 0x3006 | motorTemp | int16 | motor NTC × 10 |
| 0x3007 | encoder2raw | int16 | second encoder raw (RS00: vBus(mv) uint16) |
| 0x3008–0x3009 | adc1Offset, adc2Offset | int32 | |
| 0x300a–0x300b | adc1Raw, adc2Raw | uint16 | |
| 0x300c | VBUS | float | bus voltage, V |
| 0x300d / 0x300e | cmdId / cmdIq | float | current commands, A |
| 0x300f / 0x3010 | cmdlocref / cmdspdref | float | position / speed loop commands |
| 0x3011 | cmdTorque | float | Nm |
| 0x3012 / 0x3013 | cmdPos / cmdVel | float | MIT-protocol commands |
| 0x3014 | rotation | int16 | turn count |
| 0x3015 | modPos | float | |
| 0x3016 | mechPos | float | rad |
| 0x3017 | mechVel | float | rad/s |
| 0x3018 | elecPos | float | electrical angle |
| 0x3019–0x301b | ia, ib, ic | float | phase currents, A |
| 0x301c | timeout | uint32 | timeout counter |
| 0x301d | phaseOrder | uint8 | calibration direction |
| 0x301e | iqf | float | filtered Iq |
| 0x301f | boardTemp | int16 | board temperature × 10 |
| 0x3020 / 0x3021 | iq / id | float | raw Iq / Id |
| 0x3022 | faultSta | uint32 | fault word (5.3) |
| 0x3023 | warnSta | uint32 | warning word |
| 0x3024 / 0x3025 | drv_fault / drv_temp | uint16 / int16 | driver chip fault codes |
| 0x3026 / 0x3027 | Uq / Ud | float | dq voltages |
| 0x3028 / 0x3029 | as_angle / cs_angle | float | |
| 0x302a | chasu_angle | float | |
| 0x302b | v_bus | float | |
| 0x302c | ElecOffset | float | |
| 0x302d | torque_fdb | float | torque feedback, Nm |
| 0x302e | rated_i | float | |
| 0x302f | MechPos_init | float | |
| 0x3030 | instep | float | |
| 0x3031 | status | uint8 | |
| 0x3032 / 0x3033 | cmdlocref / vel_max | float | |
| 0x3034–0x303b | fault1–fault8 | float/uint32 | fault log |
| 0x303c | mcOverTemp | int16 | over-temperature threshold |
| 0x303d | Kt_Nm/Amp | float | torque constant |
| 0x303e | Tqcali_Type | uint8 | motor type |
| 0x303f | theta_mech_1 | float | |
| 0x3040–0x3041 | adcOffset_1/2 | int32 | |
| 0x3042 | position | float | |
| 0x3043–0x3047 | chasu_angle_init, chasu_angle_out, motormechinit, mech_angle_init2, mech_angle_rotat | | |
| 0x3048 | pos_cnt1 | uint16 | |

RS00 differences (RS00-EN, RS00-CN §3.3.4):
- 0x3007 is `vBus(mv)` (uint16).
- 0x3028–0x302a are `dtc_u/v/w` (duty cycles), 0x302b `v_bus`, **0x302c `torque_fdb`**, 0x302d `rated_i`, 0x302e `limit_i`, 0x302f/0x3030 `spd_ref`/`spd_reff`, 0x3031–0x3036 position-judgement values, 0x3037 `position`.
- The fault log moves to 0x303d–0x3044, ElecOffset to 0x3045, mcOverTemp to 0x3046, Kt to 0x3047, Tqcali_Type to 0x3048, and the list runs to 0x304f.
- So `torque_fdb` is 0x302C on RS00 and 0x302D on RS06.

### 6.7 Which parameters can be accessed over CAN

| Range | Evidence | Verdict |
|---|---|---|
| 0x70xx | Docs: the only list the manual gives for types 17/18. Observed: reads of 0x7005, 0x700B, 0x7019, 0x701C, 0x7029 and 0x702B succeeded. | accessible |
| 0x30xx | Code, MB CHANGELOG 0.6.0: "Real firmware rejects type-17/18 frames to that block (host-tool serial protocol only)". Code, PYS `protocol.py`: defines `0x3016 mechPos`, `0x3017 mechVel`, `0x302C torque_fdb` and `0x2005 mechOffset` as readable with type 17. | **Contested.** MB claims hardware evidence; PYS (RobStride's own sample) implies it works, at least on the firmware it targeted. Possibly firmware-dependent (Inference). Not tested on this arm. |
| 0x20xx | Docs: saved by type 22; edited by the PC tool. PYS reads 0x2005. No hardware report either way. | unknown |
| 0x1000–0x1007 | Code, MB #10: did not answer type 17 | treat as not accessible |
| 0x0000–0x0001 | strings | not accessible by type 17 (Inference) |

The PC tool talks to the motor over the same CAN bus, through the CH340 adapter. So "host-tool only" probably means the tool uses a different communication type (8/9/10/19 in the OTA enum) rather than a different wire (Inference).

---

## 7. Run modes and command sequences

### 7.1 Rules common to all modes

- **Power-on state:** reset mode (mode bits 0) and run_mode 0 (MIT). (Docs: RS06-EN §4.3.1: "The motor is in operation control mode by default after power-on". Observed: 0x7005 = 0.)
- **Switching modes:** "Do not switch the control mode when the joint is running. If you need to switch, send the command to stop the operation before switching." (Docs: RS06-EN front-matter precautions, item 2.) So write run_mode only while disabled.
- **Writes while enabled:**
  - MB `motor.rs::ensure_control_mode` comments: "Some RobStride firmware variants ignore run_mode writes while torque is enabled". It disables, waits 60 ms, then retries the write up to 3 times with a 30 ms read-back (Code).
  - Whether *other* 0x70xx writes are ignored while enabled is not documented. The PP note (7.6) says vel_max and acc_set changes are not honoured mid-move, except vel_max = 0.
  - The PC tool cannot refresh the parameter table while running (RS06-EN §3.3.4).
- **Stop:** type 4 in every mode (RS06-EN §4.3.6). It drops gravity-loaded joints (section 10). MB `controlled_stop` brings a joint to rest *without* disabling, per mode (CHANGELOG 0.5.1):
  - velocity: spd_ref = 0;
  - PP: vel_max = 0;
  - CSP: loc_ref = current mechPos;
  - MIT: hold at mechPos with the last kp/kd, or 10% of max if those are under 2%.

### 7.2 MIT / operation control (run_mode 0)

| Step | Frame | Source |
|---|---|---|
| 1 | (Optional) type 17 read 0x7005; expect 0. If not 0: type 4, then type 18 `0x7005 = 0`, then read back. | Docs: RS06-EN §4.3.1 (default). Code: MB `ensure_control_mode`. |
| 2 | Type 3 enable | Docs: RS06-EN §4.3.1 |
| 3 | Type 1 commands; each is answered by type 2 | Docs: RS06-EN §4.3.1 |
| 4 | Type 4 to stop | Docs: RS06-EN §4.3.6 |

Manual examples (RS06-EN §4.3.1), all with t_ff = 0:

| Behaviour | v_set | Kd | p_set | Kp |
|---|---|---|---|---|
| Constant 1 rad/s | 1 | 1 | 0 | 0 |
| Damping | 0 | 1 | 0 | 0 |
| Go to position 5 rad | 0 | 1 | 5 | 1 |

The manual warns that in damping mode "the motor generates electricity ... and requires power supply to prevent overvoltage".

**Sequence used on this arm (Observed, move-joints.py on J1, J4, J5 and J6; J2 and J3 are refused by the script). `trace-circle.py` uses the same steps on J1–J6, but raises the gains over 1 s only after all six are enabled (TRIALS §3.2):**

| # | Frame (J1 shown) | Purpose | Checked |
|---|---|---|---|
| 1 | `1100FD01` + `05 70 00…` | run_mode | must be 0 |
| 2 | `1100FD01` + `0B 70 00…` | limit_torque | logged (36.0 / 14.0) |
| 3 | `1100FD01` + `19 70 00…` | mechPos → p0 | |
| 4 | `017FFF01` + `P0 P0 7F FF 00 00 00 00` | zero-gain MIT at p0, before enable | reply not required |
| 5 | `0300FD01` + zeros | enable | type 2 reply; no fault bits |
| 6 | `017FFF01` + `P0 P0 7F FF 00 00 00 00` | zero-gain MIT, now enabled | type 2: mode = 2; position within 1° of p0 |
| 7 | 50 frames over 0.5 s at 100 Hz, kp/kd ramped from 0 to target at p0 | stiffen in place | tracking error under 2° |
| 8 | cosine-eased position ramp at 100 Hz | move | tracking error under 2° |
| 9 | 0.5 s settle, then hold | | |

`P0 P0` is the big-endian u16 of p0. The frames reported are `017FFF0N` + `7FFF 7FFF 0000 0000`, i.e. p0 ≈ 0 at the time. Final raw gains (Observed): RS06 kp `028F` / kd `07AE` (J1, 50 / 3); RS00 kp `199A` / kd `FFFF` (J4, 50 / 5). The script's kd 4 for J5–J7 encodes to `CCCC` (computed, not separately reported). J2 and J3 were deliberately not enabled.

### 7.3 Current mode (run_mode 3)

| Step | Frame | Data (J1) |
|---|---|---|
| 1 | type 4 (if enabled) | `0400FD01` + zeros |
| 2 | type 18 run_mode = 3 | `1200FD01` + `05 70 00 00 03 00 00 00` |
| 3 | type 3 enable | `0300FD01` + zeros |
| 4 | type 18 iq_ref (A, f32) | `1200FD01` + `06 70 00 00 <f32 LE>` |

(Docs: RS06-EN §4.3.2. Code: SPC, MB `pos_vel` paths use the same pattern.) Each type 18 is answered by type 2 (Docs).

### 7.4 Velocity mode (run_mode 2)

| Step | Frame | Data |
|---|---|---|
| 1 | type 4 (if enabled) | |
| 2 | type 18 run_mode = 2 | `05 70 00 00 02 00 00 00` |
| 3 | type 3 enable | |
| 4 | type 18 limit_cur (A) | `18 70 00 00 <f32>` |
| 5 | type 18 acc_rad (rad/s²) | `22 70 00 00 <f32>` |
| 6 | type 18 spd_ref (rad/s) | `0A 70 00 00 <f32>` |

(Docs: RS06-EN §4.3.3.) **Hazard:** a non-zero spd_ref spins the joint continuously until a new spd_ref or a stop. MB's blind scan probe uses exactly this sequence (section 10.5).

### 7.5 CSP position mode (run_mode 5)

| Step | Frame | Data |
|---|---|---|
| 1 | type 4 (if enabled) | |
| 2 | type 18 run_mode = 5 | `05 70 00 00 05 00 00 00` |
| 3 | type 3 enable | |
| 4 | type 18 limit_spd (rad/s) | `17 70 00 00 <f32>` |
| 5 | type 18 loc_ref (rad), streamed | `16 70 00 00 <f32>` |

(Docs: RS06-EN §4.3.4.) **Hazard (Inference):** on enable the motor targets whatever loc_ref holds. Write loc_ref = current mechPos *before* enabling. Whether a loc_ref write is accepted while disabled is not documented.

### 7.6 PP position mode (run_mode 1)

| Step | Frame | Data |
|---|---|---|
| 1 | type 4 (if enabled) | |
| 2 | type 18 run_mode = 1 | `05 70 00 00 01 00 00 00` |
| 3 | type 3 enable | |
| 4 | type 18 vel_max (rad/s) | `24 70 00 00 <f32>` |
| 5 | type 18 acc_set (rad/s²) | `25 70 00 00 <f32>` |
| 6 | type 18 loc_ref (rad) | `16 70 00 00 <f32>` |

(Docs: RS06-EN §4.3.5: "This mode does not support changing the speed and acceleration during operation. If you want to make an emergency stop, you can change vel_max to 0 during the process, and it will stop at the current speed and acceleration plan".) Further notes:
- Zeroing (type 6) is blocked in PP (§4.2.6).
- Setting acc_stutus = 1 separates deceleration, which then comes from dcc_set 0x702E (§4.2.10).
- **Code pitfall:** MB's legacy `pos-vel` wrote the PP speed cap to 0x7017 limit_spd (CSP only) instead of 0x7024 vel_max, so the cap was silently ignored (fixed in MB CHANGELOG 0.5.1).
- `ROBSTRIDE_API.md` still describes `pos-vel` as run_mode 1 with 0x7017.

### 7.7 Which writes are ignored while enabled (summary)

| Write | While enabled | Source |
|---|---|---|
| run_mode 0x7005 | Do not: "stop before switching". Some firmware ignores it. | Docs: RS06-EN precautions. Code: MB `ensure_control_mode`. |
| vel_max, acc_set (PP) during a move | Ignored, except vel_max = 0 | Docs: RS06-EN §4.3.5 |
| loc_ref / spd_ref / iq_ref | Act immediately in their own mode; no documented effect in other modes | Docs: §4.3.2–4.3.5 (Inference for the "other modes" part) |
| Parameter table via the PC tool | Refused while running | Docs: RS06-EN §3.3.4 |
| zero (type 6) | Accepted in MIT/CSP, blocked in PP | Docs: RS06-EN §4.2.6 |
| Others (limits, gains, canTimeout) | Not documented | unknown |

---

## 8. Procedures

### 8.1 Enable and disable

- **Enable:** type 3 (3.5). Expect a type 2 reply with mode = 2 and fault bits 16..21 clear. MB waits up to 240 ms. On this arm the reply took well under 50 ms; move-joints.py's timeout was 50 ms (Observed).
- **Disable:** type 4 with zero data (3.6). Expect a type 2 reply with mode = 0.
- Before enabling in MIT, send a safe type 1 setpoint (10.3).

### 8.2 Clearing faults

- Type 4 with `Byte0 = 1`: `0400FD01` + `01 00 00 00 00 00 00 00` (Docs: RS06-EN §4.1.5). This is also a disable.
- MIT protocol equivalent: command 5 with F_CMD 0xFF (9.1).
- CANopen equivalent: controlword (Docs: RS06-EN §5.3).
- RobStride's manual does not say which faults are latched or whether over-temperature can be cleared before the motor cools (unknown).
- Seeed (NOTES §5): the J2 stall trip at the workspace edge is cleared by a power cycle; "Do not mask hardware faults by repeatedly restarting the controller" (Digital Twin).

### 8.3 Set zero, and how zero_sta and add_offset interact

1. **Type 6** makes the current position zero (3.8). It works in MIT/CSP and is blocked in PP. Disable first (Inference, matching SPC and Studio).
2. **zero_sta 0x7029** chooses how the absolute single-turn encoder angle is unwrapped at power-on (Docs: RS06-EN §4.2.2):
   - `0` (default): position after power-on is in 0…2π. A joint slightly below zero then powers up reading about 6.28 rad.
   - `1`: position after power-on is in −π…π. The EN text says "π–π", a typo; CN says "-π-π". This is what a joint near zero needs.
   - Changing it through type 18 needs a type 22 save to stick, and it takes effect at the next power-on (Docs: §4.2.2; the "next power-on" part is Inference from "power-on position range").
   - **Observed on this arm: zero_sta = 1** (presumably saved by Seeed or Studio's zero flow, which writes zero_sta = 1 and saves: NOTES §4.2).
3. **Multi-turn:** after power-on, position counts turns and wraps periodically within −4π…4π (Docs: §4.2.3).
4. **add_offset 0x702B** shifts the zero: "If an offset of 1 is set, the new zero point will be the original zero point plus 1". The worked example applies it "after a power cycle" (Docs: RS00-EN §4.2.7, RS00-CN §4.2.7). It exists for joints that cannot be placed physically at their zero. Observed: 0.0.
   - Sign convention, from the RS00-CN wording: zero at a pose, set add_offset = 1, power-cycle. The pose that used to read 1 rad still reads 1 rad, and the zero is 1 rad counter-clockwise from that pose. This is hard to parse; test before relying on it (Inference).
   - RS06-EN has no add_offset section, but RS06 has 0x702B and 0x2027.
5. **Persistence:** zero_sta and add_offset need type 22. Whether the type 6 zero (MechOffset) needs type 22 is not documented (3.8). Studio's flow is disable → type 6 → zero_sta = 1 → type 22 → read back (Code: NOTES §4.2).
6. **Seeed context:** Seeed's zero is the URDF zero pose with the gripper closed.
   - Seeed's gravity calibration document (GRAV, rev. 2) finds that "Motor zeros coincide with the URDF zeros", with an identity mapping `q_urdf = q_motor` for that repo's URDF (and `q_urdf = −q_motor` for the Seeed Isaac Sim URDF).
   - **Retracted claim:** earlier summaries of reBotArm_control_py PR #20, including an earlier version of NOTES §4.3, said the factory zeros differ from the URDF by +0.28, +0.40 and +0.30 rad on j2, j3 and j4, plus a cable-harness spring on j2.
     - GRAV rev. 2's revision note retracts "per-joint zero offsets" and the j2 harness spring as contact artifacts: the gripper was touching the table and links were touching each other. It does not repeat the numbers.
     - Do not use those numbers.
   - Two loose ends in GRAV rev. 2 itself:
     - its contact-free fit table still lists a fitted "zero offset" of +0.26 on joint4 (j2 −0.06 and j3 +0.02 are marked "≈ 0"), while its text says "no zero offsets";
     - it calls the rest pose the "extended arm", while TRIALS §2.2 finds q = 0 is the folded pose.
     - Neither affects the identity mapping, which this arm confirms.
   - Observed on this arm (TRIALS §1, §2, §4):
     - the folded rest pose, with J2/J3 on their lower stops, read within about 1.5° of 0 on every joint (worst J5 −1.53° as found after power-on);
     - forward and inverse kinematics with the identity mapping drove 10 cm gripper-tip circles;
       - worst joint error in the circle phase was 1.34° (J4); in the other phases it was up to 2.2° (the J4 lift-off transient, TRIALS §5.2);
       - no aborts at the 3° threshold.
     - No re-zeroing was needed. zero_sta = 1 on all 7 motors.
   - MB's docs call RobStride zero calibration "unresolved" (`ROBSTRIDE_API.md`).

### 8.4 Save parameters

- Type 22 (3.14). Do it only while disabled, only after verifying every value with type 17, and never on a control path.
- The reply type is disputed (type 2 vs type 0), so accept either: match on bits 15..8 = motor within about 500 ms, as MB does.

### 8.5 Change CAN ID

1. Make sure only the target motor is powered, or that no other motor uses the old or new ID (PYS `change_motor_id.py`).
2. Type 4 (SPC does this).
3. Type 0 ping the old ID; note the UID.
4. Type 7: `07 NN FD OO` (NN = new, OO = old) with the UID (MB) or zeros (RS06-CN example, PYS) as data.
5. Ping the new ID; check the UID matches.
6. Type 22 to be sure it persists (persistence without a save is disputed: 3.9).
7. Power-cycle and ping again. The motor announces `00007FFE` then `0000NNFE` (Observed behaviour for configured IDs).

Seeed's flow is the same in spirit: one motor at a time, scan 126–127, then `id-set` (NOTES §5).

### 8.6 Change baud rate

Type 23 (3.15), then a power cycle. The host must then use the new rate. To go back, send type 23 with F_CMD `01` at the new rate and power-cycle. Not recommended on this arm: every Seeed tool assumes 1 Mbit/s.

### 8.7 Active reporting

- **On:** `1800FD0N` + `01 02 03 04 05 06 01 00`. **Off:** `... 00 00`. Default period 10 ms; EPScan_time 0x7026 changes it (1 = 10 ms, +5 ms per step).
- The reports are type 24 on current firmware (MB #20, confirmed on a reBot B601-RS by candump) and type 2 on RS00 ≤ 0.0.3.2 (RS00-CN). Accept both.
- GRAV (rev. 2) also says that on RS firmware "type-0x18 stream frames" were present but not decoded by reBotArm_control_py's `get_state()`, so positions read as frozen. Its fix was to poll mechPos 0x7019.
- They carry the type 2 layout including mode bits, and they are sent whether or not the motor is enabled. MB's capture shows mode 0 (reset) reports (Code: `180002FD`, bits 23..16 = 0x00).
- The Seeed template writes EPScan_time 3 or 0 (NOTES §4.2), but active reporting stays off unless type 24 is sent.

### 8.8 Protocol switch

- **To CANopen or MIT:** type 25 with F_CMD 1 or 2 (3.17), or protocol_1 via the PC tool, then power-cycle (Docs: RS06-EN §4.2.4).
- **Back:** section 9.

### 8.9 Version read

- Type 4 with `00 C4` (3.6). The reply is type 2 with `00 C4 56 v3 v4 v5 v6 xx`.
- **This disables the motor**, so read versions only on a supported or powered-down-safe arm, never on a holding J2/J3.
- No CAN-readable alternative is known: 0x1003 AppCodeVersion did not answer type 17 per MB #10.

### 8.10 canTimeout (CAN watchdog)

- Parameter 0x7028 (u32; twin CAN_TIMEOUT 0x200b on RS06, 0x200c on RS00). Units: 20000 = 1 s, so 1 count = 50 µs. 0 = disabled (default).
- Behaviour: "When the CAN_TIMEOUT value is non-0, when the motor does not receive the can command within a certain period of time, the motor enters the reset mode" (Docs: RS06-EN §3.3.6).
- Reset mode means no torque, so **on this arm a firing watchdog drops J2/J3** (Inference).
- Not documented:
  - whether "can command" means any frame addressed to this motor or any frame on the bus;
  - whether a reply is sent when it fires;
  - whether a type 21 fault is raised;
  - whether re-enable needs a fault clear.
- Seeed's template uses 0 on all joints (NOTES §4.2). **Observed: 0x7028 reads 0 on J1–J6** (TRIALS §3.2).
- With 0, a motor holds its last MIT setpoint indefinitely if the host dies (Inference from MIT semantics). That is the opposite risk: the arm stays energised until someone disables it or cuts the 48 V.
- CANopen equivalent: 0x6099 sub 1, same units, disables the motor (RS06-EN §5.3).

---

## 9. Other protocol modes: recognising them and switching back

Each motor runs one of three protocols, selected by protocol_1 or type 25 and applied at power-on: 0 private (default), 1 CANopen, 2 "MIT protocol". (Docs: RS06-EN §4.1.14, §4.2.4.)

### 9.1 RobStride "MIT protocol" (11-bit standard IDs)

**Recognising it:**
- Standard (11-bit) frames. ID bits 10..8 = command type, bits 7..0 = motor ID.
- Feedback frames are sent with **11-bit ID = host ID**; data byte 0 = motor ID.
- Power-cycle announcements and UID replies use ID = motor ID with the 8-byte UID (Response 2).
- Commands to the motor mostly use ID = motor ID (type bits 0). Commands 10, 11, 14 and 15 put 1, 2, 3 and 4 in bits 10..8.

(Docs: RS06-EN §6, RS00-EN §6.)

Response 1 (feedback), ID = host:

| Byte | Content |
|---|---|
| 0 | motor CAN ID |
| 1–2 | position u16 BE over ±12.57 rad |
| 3, 4[7:4] | velocity, 12 bits, over ±V_max |
| 4[3:0], 5 | torque, 12 bits, over ±T_max |
| 6–7 | EN: temperature × 10. CN: byte 6 bits 7..6 = mode, bit 5 = fault, bit 4 = warning, then a 12-bit temperature × 10 in byte 6 bits 3..0 and byte 7. |

(Docs: RS06-EN §6.1; RS06-CN 6.1 for the extra flags. Code: MB `robstride_mit/objects.rs::decode_feedback` follows the CN layout.)

Commands (ID = motor ID unless noted; Docs: RS06-EN §6.3–6.18):

| Cmd | Data | Function | Reply |
|---|---|---|---|
| 1 | `FF FF FF FF FF FF FF FC` | enable | Response 1 |
| 2 | `FF FF FF FF FF FF FF FD` | stop | Response 1 |
| 3 | pos u16 (bytes 0..1); then 12-bit vel, kp, kd, torque packed: `vel[11:4]`, `vel[3:0]\|kp[11:8]`, `kp[7:0]`, `kd[11:4]`, `kd[3:0]\|t[11:8]`, `t[7:0]` | MIT dynamic parameters | Response 1 |
| 4 | `FF FF FF FF FF FF FF FE` | set zero ("non-position mode") | Response 1 |
| 5 | `FF FF FF FF FF FF F_CMD FB` | F_CMD 0xFF clears faults; any other value returns the fault word (bytes 1..4) | Response 1 / fault reply |
| 6 | `FF FF FF FF FF FF F_CMD FC` | set mode: 0 MIT, 1 position, 2 velocity | Response 1 |
| 7 | `FF FF FF FF FF FF NEW FA` | change CAN ID | Response 2 |
| 8 | `FF FF FF FF FF FF F_CMD FD` | **change protocol**: 0 private, 1 CANopen, 2 MIT. Takes effect after a power cycle. | Response 2 |
| 9 | `FF FF FF FF FF FF HOST 01` | change host ID | Response 2 |
| 10 | ID `(1<<8)\|id`; f32 LE position, f32 LE speed | position mode (CSP) control | Response 1 |
| 11 | ID `(2<<8)\|id`; f32 LE speed, f32 LE current limit | velocity mode control | Response 1 |
| 12 | `FF FF FF FF FF FF FF F8` | save | Response 2 |
| 13 | `FF FF FF FF FF FF F_CMD F9` | active report 0/1 | Response 1 |
| 14 | ID `(3<<8)\|id`; index LE, `00 00`, `00 00 00 00` | read parameter; reply on the same ID, value LE in bytes 4..7 | same ID |
| 15 | ID `(4<<8)\|id`; index LE, `00 00`, value LE | write parameter | same ID |

Commands 12–15 need firmware: RS00 0.0.3.27, RS01 0.1.3.14, RS02 0.2.3.32, RS03 0.3.1.41, RS04 0.4.1.29, RS05 0.5.0.13, RS06 0.6.0.11, EL05 1.0.5.0.4, RS10P 0.0.3.27 (Docs: each manual §6.15–6.18).

Mode sequences: MIT is cmd 1 → cmd 3 → cmd 2. Velocity is cmd 6 (2) → cmd 1 → cmd 11 → cmd 2. Position is cmd 6 (1) → cmd 1 → cmd 10 → cmd 2. (Docs: §6.19–6.21.)

**Ambiguity built into the protocol:** stop (cmd 2) is `…FF FD` and protocol switch (cmd 8) is `…F_CMD FD`. Enable (cmd 1) is `…FF FC` and set-mode (cmd 6) is `…F_CMD FC`. The only difference is whether byte 6 is 0xFF. (Docs; the consequence is Inference.) RobStrideSPC's `RobStride_Motor_MIT_ClearOrCheckError` sends byte 7 = **0xFD** instead of the manual's 0xFB (Code: SPC `robstride_control.c` line 452):
- with F_CMD 0xFF it is a stop;
- with F_CMD 0, 1 or 2 it is a protocol switch.

**Switching back to the private protocol from MIT protocol:** send standard ID = motor ID with `FF FF FF FF FF FF 00 FD`, expect Response 2 (UID on ID = motor ID), then power-cycle. (Docs: RS06-EN §4.2.4, §6.11.)

### 9.2 CANopen / CiA402

**Recognising it:**
- Standard frames with CANopen COB-IDs: SDO request 0x600+id, SDO response 0x580+id, heartbeat 0x700+id, NMT 0x000, plus PDOs and EMCY.
- Power-on state SWITCH_ON_DISABLED.
- The CANopen node ID equals the private-protocol CAN ID (RS06-EN §4.2.7).

(Docs: RS06-EN §5. Code: MB `robstride_cia402/objects.rs`.)

| Item | Value (Docs: RS06-EN §5.3–5.9) |
|---|---|
| Enable | Controlword 0x6040 = 6, 7, 15 (or 15 directly) |
| Stop | 0x6040 = 1 (back to SWITCH_ON_DISABLED) |
| Quick stop | 0x6040 = 11 ("use with caution, risk of voltage surge") |
| Fault reset | via controlword (MB uses 0x80) |
| Modes 0x6060 | 1 PP, 3 velocity, 4 torque, 5 CSP, 6 homing (sets the current position as zero). Change only while disabled. |
| Watchdog | 0x6099 sub 1, 20000 = 1 s, disables on timeout |
| Units | position 16384 pulses/rev; velocity 0.1 rpm; torque 0.1% of rated: **1000 = 11 N·m on RS06, 5 N·m on RS00** (RS06-CN, RS00-CN 6071/6077); current mA; voltage mV |
| Objects | 603F, 6041, 6061, 6062, 6064, 6067, 6068, 606B, 606C, 6071, 6077, 6078, 6079, 607A, 6081, 6083, 6098, 6099, 60FF |

MB's CiA402 code hard-codes 1000 = 5 N·m (`torque_nm_to_robstride_raw`), which is wrong for RS06 by a factor of 2.2 (Code vs Docs).

**Switching back to the private protocol from CANopen:** send an **extended** frame with 29-bit ID `0x00000FFF` and data `01 02 03 04 05 06 00` (the manual gives bytes 0..6; MB sends 8 bytes with byte 7 = 00). The reply is an 11-bit frame, ID = motor ID, carrying the 8-byte UID. Then power-cycle. (Docs: RS06-EN §5.10. Code: MB `robstride_cia402/controller.rs::switch_protocol`.)
- **The frame carries no node ID**, so every CANopen-mode motor on the bus will switch (Inference).
- Seen by a private-protocol motor, ID 0xFFF parses as type 0, data_area_2 0x000F, destination 0xFF. No motor here has ID 0xFF, so it should be ignored, but that is untested (Inference).

### 9.3 Telling the three apart from a candump

| Seen on the bus | Protocol |
|---|---|
| Extended IDs, type 0 announcements `00007FFE` / `00000NFE` at power-on | private (this arm, Observed) |
| Standard ID = motor ID carrying an 8-byte UID at power-on; standard ID = host carrying 8-byte feedback | MIT protocol (Inference from §6.1–6.2) |
| Standard 0x700+id heartbeats, 0x580+id SDO replies, possibly a boot-up `0x700+id [1] 00` | CANopen (Inference from CiA301 conventions; the manual does not describe boot-up) |

---

## 10. Safety

### 10.1 What each frame can do to this arm

| Effect | Frames | Notes |
|---|---|---|
| **Moves a joint** | type 1 (MIT, if enabled); type 3 (enable applies the current setpoint); type 18 to iq_ref, spd_ref or loc_ref (in the matching mode); type 18 to run_mode followed by an enable; type 6 (on old firmware: jump to the old target; on new firmware the next MIT frame moves by the old offset); MIT-protocol cmds 1, 3, 10, 11; CANopen 6040 = 15 with targets | 3.3–3.8, 3.12, 7 |
| **Drops a joint** (torque off; J2/J3 fall under gravity; no brakes) | type 4 in any form: stop, **clear fault, version read**; canTimeout firing; any fault trip (J2 stall at the workspace edge: NOTES §5); MIT-protocol cmd 2 (and cmd 5 when built with byte 7 = FD); CANopen 6040 = 1 or 11; a power or 48 V dip (each motor re-announces itself, NOTES §11.4) | 3.6, 8.10 |
| **Persists a change** (survives power-off) | type 22 save (commits all storable RAM values); type 23 baud; type 25 protocol; type 7 ID (disputed whether it needs a save); type 6 zero (unknown whether it needs a save); type 18 + type 22 combinations; MIT-protocol cmds 7, 8, 9, 12; OTA types 11–14 (firmware) | 3.9, 3.14–3.17 |
| **Unknown effect; never send** | types 5, 8, 9, 10, 15, 16, 19, 20, 26–31 | 3.7, 3.10 |
| **Harmless** | type 0; type 17; type 24 on/off (bus load only) | |

### 10.2 Frames that look harmless but are not

- **The version read is a stop** (type 4 + `00 C4`). So is the fault clear (type 4 + `01`).
- **A type 1 frame with the host ID in bits 15..8** commands about −T_max feed-forward torque (`0100FD01`: −35.7 Nm on RS06). (Inference; arithmetic in 3.3.)
- **A type 1 frame with all-zero data** commands position −4π. It is harmless only if kp is also 0, which it is when the data is all zero. With torque raw 0 in the ID it still commands −T_max feed-forward. (Inference.)
- **Mixing up the RS00 and RS06 kp scales** multiplies gains by 10 in one direction or divides them by 10 in the other. A Studio comment warns about this (NOTES §0.4).
- **MB `scan` with no hits falls back to "blind pulse probing" on every ID**: enable → velocity mode → spd_ref 0.2 rad/s for 200 ms → spd_ref 0 ×3 → disable. That spins every motor it reaches and then disables it, dropping J2/J3. (Code: MB `motor_cli/src/robstride_cli.rs`, scan implementation, around lines 290–407.) Never run motorbridge's scan against a holding arm.
- **canTimeout ≠ 0** turns any host pause longer than the timeout into a drop.

### 10.3 Safe bring-up sequence (Inference, built from the sources and the Observed procedure)

1. Bring the link up with `restart-ms` and a txqueuelen of at least 100 (`scripts/can-up.sh`: 1M, sample point 0.750, restart-ms 100, txqueuelen 1000). One process owns the bus.
2. **Listen first** for about 0.5 s:
   - an idle bus is expected;
   - type 24/2 traffic means active reporting is on;
   - other traffic means another host is active (stop);
   - standard-ID traffic means a motor in another protocol (section 9).
3. **Ping (type 0)** IDs 1..7. Check each UID against the table in 11.1, so that an ID swap or replaced motor is caught before any control frame is sent.
4. **Read (type 17)** for each joint:
   - run_mode (expect 0);
   - limit_torque (expect 36 / 14);
   - canTimeout 0x7028 (know what it is);
   - zero_sta (1);
   - add_offset (0);
   - VBUS (about 48 V);
   - mechPos.
5. Abort on any non-zero read status, type 21 frame or fault bit.
6. Per joint, in MIT mode:
   1. Type 1 at p0 = mechPos with kp = kd = 0 and torque 0, *before* enabling. This clears any stale setpoint left in the motor.
   2. Type 3.
   3. Type 1 again at p0 with zero gains. Check mode = 2 and |pos − p0| < 1°.
   4. Ramp kp and kd from 0 over at least 0.5 s while still commanding p0.
   5. Only then move, with rate-limited setpoints and a tracking-error abort.
   This is the sequence Observed to work in 7.2.
7. Stream type 1 to every enabled joint at a steady rate (100–200 Hz). Every reply is a heartbeat; a missing reply is a fault.
8. **Never disable J2/J3 while they hold the arm up.** To shut down, move to a supported rest pose, then ramp kp down, then type 4. move-joints.py refuses J2/J3 for this reason.
9. Treat any of these as stop-sending-motion events and let a human decide:
   - a type 0 announcement mid-run (a motor reset);
   - a type 21 frame;
   - a fault bit;
   - a mode bit that is not 2 on an enabled joint;
   - ENOBUFS or bus-off.
10. Keep types 6, 7, 22, 23 and 25 out of every normal code path, behind explicit, confirmed calibration commands.

### 10.4 The PR #13 stale-setpoint incident (reBotArm_control_py)

- reBotArm_control_py PR #13: "fresh() must follow mode_mit, otherwise unsafe motion (cable ripped)". Already recorded in NOTES §0.4, §4.3 and §6.3.
- The motor keeps its last MIT target across a disable/enable, and probably also after a mode switch back to MIT. If the host enables, or re-enters MIT, without first sending a fresh setpoint at the current position, the motor drives to the stale target with the stale gains. On the arm, that ripped a cable.
- This is why steps 6.1 and 6.3 in 10.3 send a zero-gain frame at p0 before and after enable. (The incident is Docs, from the PR title as quoted in NOTES. The mechanism is Inference.)

### 10.5 Hazards in third-party code

| Code | Hazard | Source |
|---|---|---|
| MB `scan` blind pulse probing | Spins every reachable motor, then disables it (drops J2/J3) | Code: MB `robstride_cli.rs` |
| MB `controlled_stop` MIT fallback | If the cached gains are under 2% of max, it holds with 10% of max: kp 500 on RS06, 50 on RS00 | Code: MB CHANGELOG 0.5.1 |
| MB legacy `pos-vel` | Speed cap written to the wrong register; the PP move runs at the default vel_max (10 rad/s) | Code: MB CHANGELOG 0.5.1 |
| PYS and ROS range tables | Wrong V/T ranges for rs-00 and rs-06 (4.4) | Code |
| SPC `ClearOrCheckError` | Byte 7 = 0xFD: a stop or a protocol switch (9.1) | Code |
| MB CiA402 torque unit | 1000 = 5 N·m on every model (wrong for RS06) | Code vs Docs |
| Manual sample `enable` | Zeroes the host ID | Docs: RS06-EN §4.4.1 |

---

## 11. Worked hex examples (host 0xFD, J1 = 0x01)

Notation: `ID#DATA`, both hex. IDs are 29-bit extended unless marked "std". "Status" says what each line rests on:
- **Observed:** seen or verified on this arm, to the extent stated.
- **Docs / Code:** from a manual or a code capture.
- **Computed:** derived from the formulas here, never sent.

### 11.1 Unique IDs on this arm (Observed, type 0 reply data)

| Joint | Model | ID | UID (8 bytes as received) |
|---|---|---|---|
| J1 | RS06 | 0x01 | `30 28 30 20 A0 13 33 12` |
| J2 | RS06 | 0x02 | `4A 75 30 20 A0 13 33 12` |
| J3 | RS06 | 0x03 | `87 77 30 20 A0 13 33 11` |
| J4 | RS00 | 0x04 | `1E 3B 30 02 0C 34 37 01` |
| J5 | RS00 | 0x05 | `37 80 30 02 0C 32 38 19` |
| J6 | RS00 | 0x06 | `26 5F 30 02 0C 32 38 18` |
| J7 | RS00 | 0x07 | `A7 68 30 02 0C 32 38 17` |

(Observed: can-loss-test.py, NOTES §11.2.)

### 11.2 Type 0

| Dir | Frame | Meaning | Status |
|---|---|---|---|
| H→M | `0000FD01#0000000000000000` | ping J1 | Observed |
| M→H | `000001FE#30283020A0133312` | J1 reply: UID | Observed (16,107/16,107 across 7 motors; about 0.6 ms round trip) |
| M→H | `00007FFE#30283020A0133312` | J1 power-on announcement 1 (ID field 0x7F), 20–26 ms after power-on (RS06; RS00 0–5 ms) | Observed |
| M→H | `000001FE#30283020A0133312` | J1 power-on announcement 2 ("ready"), about 0.52 s (RS06; RS00 about 1.19 s) | Observed |

### 11.3 MIT session on J1 (types 1, 2, 3)

| # | Dir | Frame | Meaning | Status |
|---|---|---|---|---|
| 1 | H→M | `1100FD01#0570000000000000` | read run_mode | Observed |
| 2 | M→H | `110001FD#0570000000xxxxxx` | run_mode = 0 (byte 4). Bytes 5..7 not checked. | Observed |
| 3 | H→M | `017FFF01#7FFF7FFF00000000` | MIT: p = 0, v = 0, kp = 0, kd = 0, t_ff = 0 (before enable) | Observed (frame as reported) |
| 4 | H→M | `0300FD01#0000000000000000` | enable | Observed |
| 5 | M→H | `028001FD#ppppvvvvttttTTTT` | status: mode 2, no faults, J1 → host | Observed: type 2, motor ID in bits 15..8, mode 2, no fault bits. Low byte 0xFD from Docs. |
| 6 | H→M | `017FFF01#7FFF7FFF00000000` | zero-gain MIT, now enabled | Observed |
| 7 | H→M | `017FFF01#7FFF7FFF028F07AE` | hold at 0 with kp 50, kd 3 (RS06 scale) | Observed (final kp/kd raw `028F`/`07AE`) |
| 8 | H→M | `017FFF04#7FFF7FFF199AFFFF` | J4 (RS00) hold at 0 with kp 50, kd 5 | Observed (raw `199A`/`FFFF`) |
| 9 | H→M | `01838D01#85177FFF028F07AE` | J1: p = +0.5 rad, t_ff = +1.0 Nm (RS06 torque raw 0x838D), kp 50, kd 3 | Computed |
| 10 | H→M | `0100FD01#...` | **Wrong:** the host ID in the torque field means t_ff = −35.7 Nm | Computed (do not send) |

Status decode example (Code: MB `protocol.rs` test vector, RS06 scale): data `80 00 7F FF 80 12 01 2C` →
- pos 0x8000 → +0.0002 rad;
- vel 0x7FFF → 0.000 rad/s;
- torque 0x8012 → +0.020 Nm;
- temp 0x012C = 300 → 30.0 °C.

### 11.4 Type 17 (reads)

| Dir | Frame | Meaning | Status |
|---|---|---|---|
| H→M | `1100FD01#1970000000000000` | read mechPos | Observed |
| M→H | `110001FD#19700000v0v1v2v3` | mechPos f32 LE, status 00 | Observed |
| H→M / M→H | `1100FD01#0B70000000000000` / `110001FD#0B70000000001042` | limit_torque = 36.0 (J1–J3) | Observed value; bytes computed from 36.0 |
| M→H | `110004FD#0B70000000006041` | limit_torque = 14.0 (J4–J7) | Observed value; bytes computed |
| H→M / M→H | `1100FD01#2970000000000000` / `110001FD#2970000001xxxxxx` | zero_sta = 1 | Observed |
| H→M / M→H | `1100FD01#2B70000000000000` / `110001FD#2B70000000000000` | add_offset = 0.0 | Observed value (+0.0 = four zero bytes) |
| H→M / M→H | `1100FD01#1C70000000000000` / `110001FD#1C700000v0v1v2v3` | VBUS about 48 V (48.0 = `00 00 40 42`) | Observed (about 48 V) |
| H→M / M→H | `1100FD7F#1E70000000000000` / `11007FFD#1E7000000000F041` | manual example: loc_kp = 30.0 on motor 0x7F | Docs: RS06-EN §4.1.16 |
| M→H | `110101FD#...` | read failed (status 01). Data content undocumented. | Docs (status byte) |

### 11.5 Type 18 (writes; all volatile)

| Frame | Meaning | Status |
|---|---|---|
| `1200FD01#0570000000000000` | run_mode = 0 (MIT) | Docs / Computed |
| `1200FD01#0570000005000000` | run_mode = 5 (CSP) | Computed |
| `1200FD01#2870000000000000` | canTimeout = 0 (off) | Computed |
| `1200FD01#28700000204E0000` | canTimeout = 20000 (1 s) | Computed |
| `1200FD01#2670000001000000` | EPScan_time = 1 (10 ms) | Computed |
| `1200FD01#1770000000000040` | limit_spd = 2.0 rad/s | Computed |
| reply `02xx01FD#...` | type 2 status | Docs |
| `1200FD01#0570000001000000` | the manual's AT example (`41 54 90 07 e8 0c 08 05 70 00 00 01 00 00 00 0d 0a`): run_mode = 1 | Docs: RS06-EN §3.3.5 |

### 11.6 Types 4, 6 and 7

| Frame | Meaning | Status |
|---|---|---|
| `0400FD01#0000000000000000` → `020001FD#...` | stop/disable; reply mode 0 | Docs (not sent on this arm) |
| `0400FD01#0100000000000000` | clear faults (also disables) | Docs |
| `0400FD01#00C4000000000000` → `020001FD#00C456v3v4v5v6xx` | version read (**disables**) | Docs |
| `020015FD#00C4560003012907` | MB capture: RS03 ID 0x15, version 0.3.1.41 | Code: MB #10 |
| `0600FD01#0100000000000000` → `02xx01FD#...` | set mechanical zero | Docs |
| `070BFD01#30283020A0133312` | J1 → ID 0x0B, MB style (UID as data) | Code: MB `ROBSTRIDE_API.md` pattern; Computed for J1 |
| `0701FD7F#0000000000000000` | RS06-CN example: motor 0x7F → ID 0x01 | Docs |
| reply | type 0 "broadcast"; exact ID unknown (probably `00000BFE#UID`) | Docs / Inference |

### 11.7 Types 21–25

| Frame | Meaning | Status |
|---|---|---|
| `150001FD#0400000000000000` | J1 fault report: under-voltage (fault bit 2), no warnings. Bits 23..16 assumed 00. | Computed from Docs layout |
| `150001FD#0000000001000000` | J1 over-temperature warning only | Computed |
| `1600FD01#0102030405060708` | save | Docs |
| reply `02xx01FD#...` or `000001FE#<8 bytes>` | type 2 (Docs) or type 0 (MB test: `000001FE#351032313037350D`) | Docs / Code |
| `1700FD01#0102030405060100` | baud = 1M, after a power cycle | Docs (RS00-CN example) |
| `1800FD01#0102030405060100` / `...060000` | active report on / off | Docs |
| `180002FD#80037FC77FFF0122` | MB capture: RS06 motor 2 active report. Mode 0, no faults; pos +0.0013 rad, vel −0.086 rad/s, torque ≈ 0, 29.0 °C. | Code: MB `protocol.rs` |
| `1900FD01#0102030405060000` | protocol = private (the RS00-CN example; a no-op on this arm) | Docs |
| `1900FD01#0102030405060200` | protocol = MIT after a power cycle. **Do not send.** | Docs |

### 11.8 Undocumented and OTA types (recognition only; never send)

| Frame | Meaning | Status |
|---|---|---|
| `0B00FD01#30283020A0133312` | OTA start for J1 (enters the upgrade flow) | Docs: OTA-EN |
| `0B0001FD#0000000000000000` | OTA start acknowledged (bits 23..16 = 00) | Docs: OTA-EN |
| `0B0F01FD#...` | OTA failure (0x0F; OTA-PY expects 0xF0) | Docs / Code |
| `1300FD01#0000000000000000` | type 19 "parameter string info" as KS sends it; reply unknown | Code: KS |

### 11.9 Other protocols (recognition and recovery)

| Frame | Meaning | Status |
|---|---|---|
| std `001#FFFFFFFFFFFFFFFC` | MIT protocol: enable motor 1 | Docs: §6.3 |
| std `0FD#01PPPPVVVTTTxxxx` | MIT protocol feedback to host 0xFD, from motor 1 | Docs: §6.1 |
| std `001#FFFFFFFFFFFF00FD` → std `001#<UID>` | MIT protocol → private, after a power cycle | Docs: §6.11 |
| ext `00000FFF#01020304050600` (MB appends a byte `00`) → std `001#<UID>` | CANopen → private, after a power cycle; **reaches every CANopen-mode motor** | Docs: §5.10; Code: MB |
| std `601#2B 40 60 00 0F 00 00 00` | CANopen SDO write: controlword = 15 (enable) on node 1 | Inference (standard CiA301 SDO expedited 2-byte write) |

---

## 12. Notes for a Rust SocketCAN driver

These are recommendations (Inference) unless labelled. They draw on motorbridge's history, the RobStride samples, and what was Observed here.

### 12.1 Socket and link

- One process owns can0. Two processes interleave requests and replies on the same IDs (NOTES §4.2: "The Gateway exclusively occupies the CAN bus"). Detect a second host by watching for host→motor frames you did not send (12.3).
- Link: 1 Mbit/s, `restart-ms 100`, txqueuelen 1000 (`scripts/can-up.sh`; NOTES §11.1). Load `can_raw` first: on this host, frames received before a CAN socket exists are dropped (NOTES §11.5).
- Classic frames only (`CAN_EFF_FLAG` on every private-protocol TX frame). Always DLC 8.
- Enable error frames (`CAN_RAW_ERR_FILTER` with bus-off, controller and protocol classes). **But this adapter's error counters and TX counts do not reflect bus health:** with the 48 V supply off it stayed ERROR-ACTIVE with 0/0 counters while nothing ACKed (Observed, NOTES §11.5). Treat "no reply" as the real health signal.
- ENOBUFS on write: back off for at least one frame time and retry a bounded number of times. Persistent ENOBUFS means nothing is ACKing or the bus is saturated (NOTES §6.1). Do not spin.

### 12.2 Kernel filters

- Simplest and safest: accept all extended frames (`can_id = CAN_EFF_FLAG`, `can_mask = CAN_EFF_FLAG`) and classify in user space. Also accept standard frames, so that a motor switched to MIT or CANopen protocol is noticed instead of silently ignored.
- If you filter per motor on bits 15..8, as ROS `motor_cfg.cpp` does (`id = (motor << 8) | EFF`, `mask = (0xFF << 8) | EFF`), you **lose the power-on announcement `00007FFE`**, whose bits 15..8 are 0x7F whatever the configured ID. You also catch other hosts' type 1 frames whose torque low byte happens to equal the motor ID.
- EDU filters on type 2 only (`(2 << 24) | EFF`, mask `(0x1F << 24) | EFF`), which drops type 0, 17, 21 and 24 frames. Do not copy it.

### 12.3 Classifying received frames

| Received | Classification |
|---|---|
| type 0, low byte 0xFE | motor → host: ping reply or **power-on announcement** (bits 15..8 = configured ID, or 0x7F for the first one). An unsolicited one mid-run means that motor reset. |
| type 0, low byte = a motor ID | another host's ping (someone else is on the bus) |
| type 1 | always host → motor: **another host is commanding motors** |
| type 2 or 24 | motor status. Bits 15..8 = motor. Check for the version signature `00 C4 56` before decoding (MB #10). |
| type 3, 4, 6, 7, 18, 22, 23, 25 with bits 15..8 = a host ID | another host's command |
| type 17, bits 15..8 = motor, low byte = host | read reply (bits 23..16 = status) |
| type 17, bits 15..8 = 0xFD | another host's read request |
| type 21 | fault report: surface immediately |
| standard frame | a motor in another protocol, or other devices (section 9.3) |

### 12.4 Reply matching

- The current controllers require a classic extended data frame with eight payload bytes, the expected type, motor ID and destination. For type 2 they assume the documented host 0xFD. The previous trials did not measure this byte after a type 1 request. A different byte will cause a missing-reply fault.
- The controllers discard queued replies before each batch and check for fault and reset reports while doing so. A single deadline covers sending and collecting the motion batch. This bounds host waiting time. An identically tagged late reply arriving inside a later transaction can still look current. Run one CAN client at a time.
- Type 17: also require the echoed index in bytes 0..1 to equal the requested one (MB #26, CHANGELOG 0.6.0). On status ≠ 0, fail at once and do not retry other host IDs (CHANGELOG 0.6.1).
- A type 2 frame does not say which request it answers. Keep at most one status-producing request (types 1, 3, 4, 6, 18, 22) outstanding per motor. Or treat type 2 purely as a timestamped state update and confirm intent from the mode bits (Code: MB #24 added a feedback sequence number and freshness metadata for this reason).
- Type 22's reply may be type 0 or type 2 (3.14), so accept either.
- Type 7, 23 and 25 replies are type 0 with an undocumented exact ID. Match on type 0 with low byte 0xFE, and confirm by re-pinging.
- MB tries host IDs `[feedback_id, 0xFD, 0xFF, 0xFE]` when there is no answer (Code: `motor.rs`). PYS uses host 0xFF, with the comment that the "host ID needs to be greater than actuator ID to achieve optimal performance". For the same type, a frame whose bits 15..8 are a low motor ID wins arbitration over a host frame carrying 0xFD there, so motor replies take priority over host requests (Inference). On this arm 0xFD works (Observed). Keep 0xFD.

### 12.5 Timeouts and retries

| Request | Observed latency | Suggested timeout per try | Retry? |
|---|---|---|---|
| type 0 ping | 0.6 ms median; 2.6 ms worst under a 7-motor burst | 10–20 ms | yes, up to 3 (idempotent) |
| type 17 read | about 0.5 ms (MB #29) | 10–20 ms | yes, up to 3, unless status = 01 |
| type 1 MIT | one reply per frame; all six replies of a 100 Hz tick within 12 ms (Observed, TRIALS §4.4) | the next control period | **no**: the next cycle supersedes it. The current controllers stop on the first incomplete motion batch. |
| type 3 enable | under 50 ms (Observed via move-joints.py timeout) | 50 ms | Do not blindly resend. Confirm with a zero-gain type 1 at p0 and check the mode bits. |
| type 4 disable | | 50 ms | Idempotent, but it drops the joint. Resend only if a drop is the intent. |
| type 18 write | reply type 2 (Docs) | 20–50 ms | yes if the value is absolute; **verify with type 17** (reBotArm_control_py PR #12) |
| types 6, 7, 22, 23, 25 | | 300–500 ms (MB uses 320 ms and 500 ms) | **never** auto-retry; verify by reading back or re-pinging |

MB's own timeouts are much more conservative (at least 120 ms per try, at least 150 ms for parameters). On a 1 ms-latency bus that turns a missing motor into seconds of stall. Pick timeouts from the measured latency with margin, and keep them configurable.

### 12.6 Sequencing and bus budget

- Different motors can have requests in flight at the same time (MB #29: 7 concurrent reads, all answered within 2.05 ms). Per motor, one at a time.
- Bus load (NOTES §6.1, Inference): 7 motors × (command + reply) at 200 Hz = 2800 frames/s, about 40%. Observed lossless at that rate with pings (NOTES §11.3). MIT control of 6 joints at 100 Hz (about 1200 frames/s) ran with no missed replies (Observed, TRIALS §5.5). 500 Hz would be about 98%: too much. Active reports add about 10%.
- Interleave type 17 reads with the control loop sparingly: each adds two frames and competes for the same slot.

### 12.7 Encoding

- MIT fields: big-endian u16. Parameters, fault words and OTA sizes: little-endian. UID: opaque bytes.
- Torque goes in the ID; host ID is absent from type 1 (4.1). Write a dedicated builder for type 1 and make the generic `(type, host, motor)` builder refuse type 1.
- Per-joint model table: RS06 for J1–J3 (P 4π, V 50, T 36, Kp 5000, Kd 100), RS00 for J4–J7 (P 4π, V 33, T 14, Kp 500, Kd 5). Verify each joint's model at startup: read limit_torque (36 vs 14), or match the UID family (11.1).
- Clamp every field before converting. The encoders above saturate silently, and a NaN in Rust `as u16` becomes 0, which is −max for position, velocity and torque (Inference: Rust saturating float-to-int casts map NaN to 0). Reject non-finite inputs explicitly.

### 12.8 Pitfalls from motorbridge's code and issues (Code)

| Issue / version | Pitfall |
|---|---|
| #20, 0.6.0 | Active-report (type 24) frames were dropped by `accepts_frame`, so state never updated |
| #26, 0.6.0 | Parameter replies were matched without the echoed index, so interleaved replies satisfied the wrong read |
| 0.6.1 | Read failures (status ≠ 0) were treated as timeouts and misclassified as "motor offline" |
| #21, 0.6.0 | run_mode typed as u8 vs i8 |
| #24 | Cached status could be stale; added a feedback sequence and age |
| #29 | A blocking receive raced the background RX thread; replaced by a condition variable |
| #10, 0.5.0 | The version reply (type 2) was decoded as status ("1050 °C"). AppCodeVersion strings are not readable by type 17. |
| #34 (open) | rs00 state stale in `pos_vel`. Without type 1 traffic there are no type 2 replies unless write acks or active reports are used (Inference). |
| 0.3.9 | `request_feedback` became a no-op: the private protocol has no side-effect-free status query. State comes from replies to commands, from active reports, or from reading 0x7019/0x701B. |
| 0.3.8 | Removed a 260 ms blocking wait after every type 18 write |
| 0.3.3 / 0.3.4 | Save (type 22) reply handling (see 3.14) |
| 0.5.1 | PP speed cap written to the wrong register; added `controlled_stop` |
| 0.5.2 | Set-zero sent with DLC 1 |
| #19, 0.5.3 / 0.5.4 | A hard-coded motor-7 ±5° enable gate was added, then removed |
| #37 | Legacy RS02 firmware: ±12.5 position map, five-byte fault word, missing run-mode replies |
| `robstride_cli.rs` scan | Blind pulse probing spins motors when nothing answers (10.2) |

---

## 13. Contradictions and unknowns

### 13.1 Contradictions between sources

"Hardware" means what this arm's Observed evidence supports, if anything.

| # | Topic | Version A | Version B | Hardware |
|---|---|---|---|---|
| 1 | MIT V/T ranges | Manuals: RS00 V 33 / T 14; RS06 V 50 / T 36 (4.4) | PYS `table.py`: RS00 50 / 17, RS06 20 / 60. ROS: RS00 50 / 17, RS06 20 / 36. Old MB values before 0.4.9/0.5.0. | limit_torque reads 14.0 / 36.0. J3 (RS06) held 7.3 N·m of t_ff with ≤ 0.13° error using ±36 (±60 would have given about 1.9° of error). V not tested. Supports the manuals. |
| 2 | MIT Kp/Kd ranges | Manuals: RS00 500/5, RS06 5000/100 | (no source disagrees, but a model mix-up gives 10×) | Holding torques consistent with kp 50 Nm/rad on both models. Supports the manuals. |
| 3 | P range | ±12.57 (`#define`, CN tables); ±4π (EN tables, MB, PYS) | ±12.5 for RS00/RS10P fw ≤ 0.0.2.6 (manual comment) and RS02 ≤ 0.2.2.11 (MB PR #37) | Type 2 position agreed with mechPos within 1° using 4π. Cannot tell 12.5 and 12.57 apart at those angles. |
| 4 | "0.0.2.6" boundary | RS00-EN: "0.0.2.6 is 12.5 before and 12.57 after" (ambiguous) | RS00-CN: "0.0.2.6 及之前为 12.5" (12.5 up to and including 0.0.2.6) | n/a |
| 5 | MIT encode rounding | Manual sample, MB, PYS: truncate | SCRIPTS: round half to even (RS00 kp 50 → `199A` vs `1999`) | The rounded value worked. The difference (one LSB) is unobservable. |
| 6 | Active-report frame type | RS06-EN §4.1.13 and RS00-CN: type 24 (0x18) | RS06-EN §4.2.1 and §3.3.2: "Type 2". RS00-CN: type 2 for fw ≤ 0.0.3.2. | Not tested here. MB #20 saw type 24 on a reBot B601-RS. GRAV (rev. 2) says RS firmware streams "type-0x18" frames. |
| 7 | Type 22 reply | Manuals: type 2 | MB test and CHANGELOG 0.3.4: type 0 device reply | not tested |
| 8 | Type 7 data | Manual: unspecified; RS06-CN example: zeros; PYS: zeros | MB: the 8-byte UID; SPC: uncleared buffer | not tested |
| 9 | Type 7 persistence | PYS: "persistent device configuration" (no save) | MB: `--store 1` (type 22) offered; 0x20xx saved by type 22 | not tested |
| 10 | Byte 7 of types 23/24/25 | RS00-CN examples and MB: `00` | SPC: `08` | not tested |
| 11 | 0x20xx layout | RS06 (and RS03): 0x2009 CAN_ID, 0x200a CAN_MASTER, 0x200b CAN_TIMEOUT, 0x2022 baud, 0x2023 zero_sta, 0x2025 protocol_1, 0x2026 damper, 0x2027 add_offset | RS00 (and RS01/02/05/EL05/RS10P, with further shifts on RS01/RS02): 0x2009 motor_baud, 0x200a CAN_ID, 0x200b CAN_MASTER, 0x200c CAN_TIMEOUT, 0x2021 zero_sta, 0x2022 protocol_1, 0x2023 damper, 0x2024 add_offset. MB uses the RS00 layout for all models. | not tested |
| 12 | 0x30xx over CAN | MB CHANGELOG 0.6.0: "Real firmware rejects type-17/18 frames to that block" | PYS defines 0x3016/0x3017/0x302C (and 0x2005) as type 17 readable | not tested |
| 13 | torque_fdb index | RS00: 0x302C (PYS uses this) | RS06: 0x302D (0x302C is ElecOffset) | n/a |
| 14 | Status bit 17 | EN: "Three-phase overcurrent" | CN: 驱动故障 ("driver fault") | n/a |
| 15 | Status bit 20 name | Manual: stall/overload | KS: "hall encoding" | n/a |
| 16 | Type 21 phase over-current bits | Manuals: A = 16, B = 4, C = 5 | KS: A = 13, C = 12, B = 11 | n/a |
| 17 | "stall" location in type 21 | Manuals: fault word bit 14 | PYS: warning word bit 14 | n/a |
| 18 | Over-temperature thresholds | RS00-EN/CN: fault 145 °C, warning 135 °C | RS06-EN §4.1.10: fault 135 °C (but 145 °C in §3.3.7 and §6.8). RS06-CN: fault 145 °C, warning 145 °C. RS01-EN: 103 °C. Seeed: 80 °C wiki alarm vs 110 °C YAML (NOTES §5). | n/a |
| 19 | 0x7021–0x7025 access | RS00-EN, CN: W/R | RS06-EN: W only | not tested |
| 20 | loc_kp default | 0x701E table: 40 | §4.1.16 example: 30.0; 0x2016: 30; MB comment: 60 | not read |
| 21 | Current-loop defaults | 0x7010/0x7011: 0.17 / 0.012 | 0x2012/0x2013: 0.025 / 0.0258; Seeed template 0.08–0.17 / 0.012–0.0158 (NOTES §4.2) | not read |
| 22 | run_mode type | Manual: uint8 | MB: Int8 (rejects u8) | Same wire bytes; the read returned 0 in byte 4 |
| 23 | canTimeout location | 0x7028 canTimeout (CAN list) | CAN_TIMEOUT 0x200b (RS06) / 0x200c (RS00) (PC-tool list) | Probably the same value in two places (Inference) |
| 24 | zero_sta type | 0x7029 uint8 | RS00 0x2021 float (CN) | n/a |
| 25 | zero_sta range text | EN: "π–π" | CN: "-π-π" | Observed zero_sta = 1 |
| 26 | damper range | 0/1 switch | 0x2026 table lists max 20 | n/a |
| 27 | Type 0 frame format on reconnect | PYS comment: type 0 seen as non-extended on reconnect | Every announcement here was extended | **Observed: extended** |
| 28 | Type 0 announcement source ID | (no source documents the 0x7F first announcement) | | Observed: `00007FFE` then `00000NFE` |
| 29 | OTA failure code | OTA-EN: 0x0F | OTA-PY: 0xF0 | n/a |
| 30 | OTA data-frame reply type | OTA-EN table: 11 | OTA-PY: same type as the request (13) | n/a |
| 31 | MIT-protocol fault clear/query byte 7 | Manual: `FB` | SPC: `FD` (= stop / protocol switch) | n/a |
| 32 | MIT-protocol parameter read/write IDs | Manual: `(3<<8)\|id`, `(4<<8)\|id` | SPC: plain `id` | n/a |
| 33 | MIT-protocol feedback bytes 6–7 | RS06-EN: temperature × 10 | CN: mode, fault and warning flags plus 12-bit temperature | n/a |
| 34 | CANopen torque unit | Manual: 1000 = 11 N·m (RS06), 5 N·m (RS00) | MB CiA402: 5 N·m for all | n/a |
| 35 | EL05 torque | `#define` ±5.5 | tables ±6 | n/a |
| 36 | `V_MIN` sign | RS00-CN, others: −33 / −13 | RS00-EN, RS10P-EN: `33.0f` / `13.0f` (typo) | n/a |
| 37 | Enable sample | Manual text: host ID in bits 15..8 | Manual C sample (§4.4.1) overwrites it with 0 | Observed: enable with host 0xFD works |
| 38 | PP speed register | Manual: vel_max 0x7024 | MB legacy `pos-vel` (≤ 0.5.0) and `ROBSTRIDE_API.md`: 0x7017 | n/a |
| 39 | RS00 limit_torque | 0x700B range 0–14 | 0x2007 limit_torque max/default 17 | Observed 0x700B = 14.0 |
| 40 | 0x2019 limit_cur on RS06 | 0x7018 range 0–57 A | 0x2019 max/default 23 (looks copied) | not read |
| 41 | Type 2 status reply to type 1: host byte | Manual: host CAN ID | Type 1 carries no host ID | unverified in the trials (current controllers expect 0xFD) |
| 42 | Index of mechVel | Manuals: mechVel 0x701B; 0x701A is iqf (filtered current) | GRAV rev. 2: "mechVel (0x701A) is not rad/s" | not tested. Inference: GRAV read iqf. |
| 43 | Zero offset vs URDF | GRAV rev. 2 and Observed: motor zero = URDF q = 0, identity mapping | Retracted first pass of GRAV / PR #20 summaries: +0.28/+0.40/+0.30 rad on j2–j4. GRAV rev. 2's own fit table still shows +0.26 on joint4. | **Observed: identity; rest pose reads within about 1.5° of 0; circles tracked (8.3 item 6).** |

### 13.2 Unknowns (could not be determined from the sources or the Observed data)

1. **Types 5, 8, 9, 10, 15, 16, 19, 20:** layouts, replies and effects. Only names exist (OTA-EN enum, SPC, KS). Types 26–31: nothing.
2. **Exact reply IDs** for types 7, 22, 23 and 25 (type 0 vs type 2; which ID appears in bits 15..8 after an ID change).
3. **Whether type 6's zero persists without type 22**, and exactly where it is stored (MechOffset 0x2005 is a guess).
4. **Which 0x70xx values type 22 saves.** RS00-CN says "all storable variables"; RS06-EN says the 0x20xx parameters. Whether a type 18 to limit_torque or canTimeout followed by type 22 survives a power cycle is not stated.
5. **Whether type 17/18 can reach 0x20xx and 0x30xx** on this arm's firmware.
6. **Which writes are ignored while enabled**, beyond run_mode (some firmware) and PP vel_max/acc_set.
7. **The firmware versions on this arm.** The only documented reader is the type 4 version frame, which disables the motor.
8. **canTimeout details:** what counts as "a CAN command", whether a fault or report is raised, and how to recover.
9. **When type 21 is sent** (on fault onset? repeatedly?) and whether it is also sent for warnings only.
10. **Which host ID a motor uses when replying to type 1**, and whether CAN_MASTER (0x200a/0x200b) is updated from incoming frames.
11. **Whether a disabled motor replies to type 1.** The user reports every type 1 frame got a type 2 reply, but move-joints.py did not require one for the pre-enable frame.
12. **acc_stutus and max_alve indices** (mentioned in prose only).
13. **The bit layout of drv_fault 0x3024 / drv_temp 0x3025** (given only as images in the manual; not extracted).
14. **MIT-protocol details:** the fault-reply ID; whether CN's byte 6 flags apply to all firmware.
15. **The sample point** RobStride uses or recommends.
16. **The UID byte order** (treated as opaque here).
17. **Whether the first power-on announcement (ID field 0x7F) is a bootloader frame.** It comes 0–26 ms after power-on, long before the application "ready" frame, so it is probably the bootloader (Inference).
18. **Over-temperature thresholds on this arm's firmware** (135 vs 145 °C). 0x303C mcOverTemp would tell, if 0x30xx is readable.

---

## 14. Sources

RobStride manuals (Product_Information repo, main branch; read with `pdftotext`):
- RS06-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS06/RS06User%20Manual260713.pdf
- RS00-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS00/RS00User%20Manual260713.pdf
- RS06-CN: https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS06/RS06%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf
- RS00-CN: https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/CAN2.0/RS00/RS00%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6261023.pdf
- RS01-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS01/RS01User%20Manual260713.pdf
- RS02-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS02/RS02User%20Manual260713.pdf
- RS02-IP67-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS02/RS02-IP67User%20Manual260713.pdf
- RS03-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS03/RS03User%20Manual261013.pdf
- RS04-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS04/RS04User%20Manual260713.pdf
- RS05-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/RS05/RS05User%20Manual260713.pdf
- EL05-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/EL05/EL05User%20Manual260713.pdf
- RS10P-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/CAN2.0/10P/RS10PUser%20Manual260907.pdf
- OTA-EN: https://raw.githubusercontent.com/RobStride/Product_Information/main/OTA/OTA%20Agreement%20Description%20-%20EN_20251114102200.pdf
- OTA-PY: https://raw.githubusercontent.com/RobStride/Product_Information/main/OTA/OTA.py and https://raw.githubusercontent.com/RobStride/Product_Information/main/OTA/FDOTA.py (read as text, not executed)
- Not read:
  - CANopen DS402 PDF: https://raw.githubusercontent.com/RobStride/Product_Information/main/%E4%BA%A7%E5%93%81%E8%B5%84%E6%96%99/canopen/CanOpen_DS402%E5%8D%8F%E8%AE%AE-%E7%94%B5%E6%9C%BA%E9%A9%B1%E5%8A%A8%E5%99%A8.pdf
  - EDS: https://raw.githubusercontent.com/RobStride/Product_Information/main/Product%20Literature/canopen/driver_v1.1.eds
  - CANFD manuals and the Chinese OTA PDF
- Repo tree: https://github.com/RobStride/Product_Information

RobStride sample code:
- PYS: https://github.com/RobStride/Python_Sample (`robstride_dynamics/protocol.py`, `bus.py`, `table.py`, `examples/*.py`, `README.md`)
- SPC: https://github.com/RobStride/RobStrideSPC (`Core/Inc/robstride_control.h`, `Core/Src/robstride_control.c`, `Core/Src/can.c`; comments are GBK)
- ROS: https://github.com/RobStride/robstride_ros_sample (`include/motor_ros2/motor_cfg.h`, `src/motor_cfg.cpp`)
- BRIDGE: https://github.com/RobStride/robstride_actuator_bridge (`include/motor_control/robstride.h`, `src/robstride.cpp`)
- EDU: https://github.com/RobStride/EDULITE_A3 (`el_a3_ros/el_a3_hardware/src/robstride_can_driver.cpp`, `.hpp`)

Third-party code:
- MB: https://github.com/motorbridge/motorbridge (MIT licence; main at v0.6.1):
  - `motor_vendors/robstride/src/protocol.rs`, `registers.rs`, `motor.rs`;
  - `motor_vendors/robstride_mit/src/objects.rs`;
  - `motor_vendors/robstride_cia402/src/objects.rs`, `controller.rs`;
  - `motor_core/src/socketcan.rs`;
  - `motor_cli/src/robstride_cli.rs`, `motor_cli/ROBSTRIDE_API.md`;
  - `CHANGELOG.md`;
  - issues and PRs https://github.com/motorbridge/motorbridge/issues/10, /9, /11, /19, /20, /21, /24, /26, /29, /34, /37.
- KS: https://crates.io/crates/robstride (0.3.6; repository https://github.com/kscalelabs/actuator): `src/actuator_types.rs`, `src/actuator.rs`, `src/actuators/robstride00.rs`
- reBotArm_control_py PR #12, #13, #20, #33: https://github.com/Seeed-Projects/reBotArm_control_py (as summarised in NOTES §4.3, §6.3)
- GRAV: https://github.com/Seeed-Projects/reBotArm_control_py/blob/main/docs/gravity_calibration_rs_2026-07-17.md (rev. 2, fetched 2026-12-19). Its revision note retracts the earlier zero offsets and j2 spring as contact artifacts.

This repo:
- NOTES: `notes/seeed-b601-rs-getting-started.md` (sections 0.2, 0.4, 4.2, 4.3, 5, 6.1, 11)
- TRIALS: `notes/motion-trials-2026-12-19.md` (sections 2, 3.2, 4, 5)
- SCRIPTS: `scripts/read-joints.py`, `scripts/move-joints.py`, `scripts/can-loss-test.py`, `scripts/can-up.sh`

Seeed pages for the arm are listed in NOTES §10.
