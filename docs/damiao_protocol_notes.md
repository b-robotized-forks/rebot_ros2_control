# Damiao motor protocol and joint mapping (reBot Arm B601-DM)

## 1. Joint-to-motor mapping

| Joint | Motor model | CAN ID | Feedback ID (MasterID) | Joint limits (rad / m) | Default MIT `kp` / `kd` | Notes |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `joint1` | DM-J4340P | `0x01` | `0x11` | `[-2.80, 2.80]` | `120.0 / 5.0` | Base rotation |
| `joint2` | DM-J4340P | `0x02` | `0x12` | `[-3.14, 0.00]` | `120.0 / 5.0` | `axis: 0 0 -1` |
| `joint3` | DM-J4340P | `0x03` | `0x13` | `[-3.14, 0.00]` | `120.0 / 5.0` | Elbow |
| `joint4` | DM-J4310 | `0x04` | `0x14` | `[-1.87, 1.57]` | `18.0 / 5.0` | Wrist 1 |
| `joint5` | DM-J4310 | `0x05` | `0x15` | `[-1.57, 1.57]` | `18.0 / 3.0` | Wrist 2 |
| `joint6` | DM-J4310 | `0x06` | `0x16` | `[-3.14, 3.14]` | `18.0 / 3.0` | Wrist rotation |
| `gripper_joint1` | DM-J4310 | `0x07` | `0x17` | `[0.00, 0.0715]` | `8.0 / 1.0` | Transmission ratio `-69.93 rad/m` (`gripper_joint2` mimics it) |

> By convention, the MasterID is `CAN_ID + 0x10` (never set it to `0x00`).

---

## 2. Fixed-point ranges for the motor MIT encoding (do not mix them)

| Model | `P_MAX` (rad) | `V_MAX` (rad/s) | `T_MAX` (N·m) | Gear ratio | Rated / peak torque |
| :--- | :---: | :---: | :---: | :---: | :---: |
| DM-J4310 | `12.5` | `30.0` | `10.0` | 10:1 | 3 / 7 N·m |
| DM-J4340P | `12.5` | `10.0` | `28.0` | 40:1 | 9 / 27 N·m |

For both models, the `kp` range is `[0, 500]` (12 bit) and the `kd` range is `[0, 5]` (12 bit). Control law on the motor:
$$\tau = k_p (p_{\text{des}} - \theta) + k_d (v_{\text{des}} - \dot{\theta}) + t_{\text{ff}}$$

---

## 3. CAN frame format (1 Mbps, standard 11-bit frames, DLC = 8)

- **MIT control frame (ID = `CAN_ID`)**: `p_des(16b) | v_des(12b) | kp(12b) | kd(12b) | t_ff(12b)`
- **Management frames (ID = `CAN_ID`)**:
  - Enable: `FF FF FF FF FF FF FF FC`
  - Disable: `FF FF FF FF FF FF FF FD`
  - Save zero position: `FF FF FF FF FF FF FF FE`
- **Register write frame (ID = `0x7FF`)**: `[CAN_ID, 0x00, 0x55, reg_id, value_32LE]`
  - Written automatically at activation: `RID_CTRL_MODE (10) = 1` (MIT mode) and `RID_TIMEOUT (9) = 10000` (the motor disables itself after 500 ms without CAN communication).
- **Feedback frame (ID = `MasterID`, one reply per request)**:
  `D[0] = (ERR << 4) | (CAN_ID & 0x0F)`, `D[1..5] = POS(16b) | VEL(12b) | T(12b)`, `D[6] = T_MOS (°C)`, `D[7] = T_Rotor (°C)`.
  - Fault codes `ERR >= 0x8`: `8` overvoltage / `9` undervoltage / `A` overcurrent / `B` MOS overtemperature / `C` coil overtemperature / `D` communication lost / `E` overload.

---

## 4. Transport backends (`CanTransport`)

- **SocketCAN (`SocketCanTransport`)**: reads and writes raw 8-byte CAN frames through Linux `PF_CAN / CAN_RAW` (for PCAN-USB, CANable, etc., 1 Mbps).
- **Damiao USB-CAN serial bridge (`SerialCanBridge`)**: `/dev/ttyACM* @ 921600`; host to bridge: fixed 30-byte frames (`0x55 0xAA ...`); bridge to host: fixed 16-byte frames (`0xAA 0x11 ... 0x55`).
