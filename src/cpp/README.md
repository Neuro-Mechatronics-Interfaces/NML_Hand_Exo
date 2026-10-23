# Firmware Sketches # 
Firmware (Arduino) sketches go here for the OpenRB-150, nested as `*.ino` with parent-folders of the same name. The primary code for the exo should go in [`nml_hand_exo`](./nml_hand_exo/nml_hand_exo.ino); other sketches are meant for testing and debugging, primarily.  

## Dynamixel2Arduino Information ## 
To prevent constant web-fetch/lookup for relevant parts of the Dynamixel2Arduino library, some of the metadata is duplicated here just for reference.  

### Readable `ControlTableItem` Parameters ### 
This enumeration is used to specify what is read using e.g. `syncRead` or `bulkRead` as well as which register is written using `syncWrite` or `bulkWrite`:  
```cpp
enum ControlTableItem{
  MODEL_NUMBER = 0,
  MODEL_INFORMATION,
  FIRMWARE_VERSION,
  PROTOCOL_VERSION,
  ID,
  SECONDARY_ID,
  BAUD_RATE,
  DRIVE_MODE,
  CONTROL_MODE,
  OPERATING_MODE,
  CW_ANGLE_LIMIT,
  CCW_ANGLE_LIMIT,
  TEMPERATURE_LIMIT,
  MIN_VOLTAGE_LIMIT,
  MAX_VOLTAGE_LIMIT,
  PWM_LIMIT,
  CURRENT_LIMIT,
  VELOCITY_LIMIT,
  MAX_POSITION_LIMIT,
  MIN_POSITION_LIMIT,
  ACCELERATION_LIMIT,
  MAX_TORQUE,
  HOMING_OFFSET,
  MOVING_THRESHOLD,
  MULTI_TURN_OFFSET,
  RESOLUTION_DIVIDER,
  EXTERNAL_PORT_MODE_1,
  EXTERNAL_PORT_MODE_2,
  EXTERNAL_PORT_MODE_3,
  EXTERNAL_PORT_MODE_4,
  STATUS_RETURN_LEVEL,
  RETURN_DELAY_TIME,
  ALARM_LED,
  SHUTDOWN,

  TORQUE_ENABLE,
  LED,
  LED_RED,
  LED_GREEN,
  LED_BLUE,
  REGISTERED_INSTRUCTION,
  HARDWARE_ERROR_STATUS,
  VELOCITY_P_GAIN,
  VELOCITY_I_GAIN,
  POSITION_P_GAIN,
  POSITION_I_GAIN,
  POSITION_D_GAIN,
  FEEDFORWARD_1ST_GAIN,
  FEEDFORWARD_2ND_GAIN,
  P_GAIN,
  I_GAIN,
  D_GAIN,
  CW_COMPLIANCE_MARGIN,
  CCW_COMPLIANCE_MARGIN,
  CW_COMPLIANCE_SLOPE,
  CCW_COMPLIANCE_SLOPE,
  GOAL_PWM,
  GOAL_TORQUE,
  GOAL_CURRENT,
  GOAL_POSITION,
  GOAL_VELOCITY,
  GOAL_ACCELERATION,
  MOVING_SPEED,
  PRESENT_PWM,
  PRESENT_LOAD,
  PRESENT_SPEED,
  PRESENT_CURRENT,
  PRESENT_POSITION,
  PRESENT_VELOCITY,
  PRESENT_VOLTAGE,
  PRESENT_TEMPERATURE,
  TORQUE_LIMIT,
  REGISTERED,
  MOVING,
  LOCK,
  PUNCH,
  CURRENT,
  SENSED_CURRENT,
  REALTIME_TICK,
  TORQUE_CTRL_MODE_ENABLE,
  BUS_WATCHDOG,
  PROFILE_ACCELERATION,
  PROFILE_VELOCITY,
  MOVING_STATUS,
  VELOCITY_TRAJECTORY,
  POSITION_TRAJECTORY,
  PRESENT_INPUT_VOLTAGE,
  EXTERNAL_PORT_DATA_1,
  EXTERNAL_PORT_DATA_2,
  EXTERNAL_PORT_DATA_3,
  EXTERNAL_PORT_DATA_4,

  LAST_DUMMY_ITEM = 0xFF
};
```

### `syncRead` ### 
This function writes data to a specific memory address of DYNAMIXEL with a specific ID.

#### Syntax ####
```cpp
syncRead(syncReadParam, received_data)
```

#### Parameters ####
* `syncReadParam` : Structure that contains Sync Read information in below members. Data type : ParamForSyncReadInst_t
  + `addr` : Address of the specific memory of DYNAMIXEL. Data type : unsigned int16
  + `length` : Length of data to read. Data type : unsigned int16
  + `id_count` : Number of ID to apply Sync Read instruction. Data type : unsigned int8
  + `xel[DXL_MAX_NODE]` : Structure that contains DYNAMIXEL ID to read from : Data type : InfoForSyncReadParam_t
    - `id` : ID of a specific DYNAMIXEL. Data type : unsigned int8
* `received_data` : Structure that contains data read from each DYNAMIXEL. Data type : RecvInfoFromStatusInst_t
  + `id_count` : Number of ID to apply Sync Read instruction. Data type : unsigned int8
  + `xel[DXL_MAX_NODE]` : Structure that contains DYNAMIXEL ID, data, data length, and error status : Data type: XelInfoForStatusInst_t
    - `id` : ID of a specific DYNAMIXEL. Data type : unsigned int8
    - `length` : Length of read data. Data type : unsigned int16
    - `error` : Error status. Data type : unsigned int8
    - `data[DXL_MAX_NODE_BUFFER_SIZE]` : Read data from each DYNAMIXEL. Data type : unsigned int8

#### Note ####
I have no idea what this means, but it is from their API:   
```
DXL_MAX_NODE : 16
DXL_MAX_NODE_BUFFER_SIZE : 12
```

#### Returns ####
True(1) on success.
False(0) on failure.

---

### Parameter structs for `fastReadSync` ### 
`InfoSyncReadInst_t` is actually a `struct`, not an enum. It belongs to the DYNAMIXEL namespace in the ROBOTIS library:  

```cpp
struct InfoSyncReadInst_t {
    uint16_t addr;
    uint16_t addr_length;
    XELInfoSyncRead_t* p_xels;
    uint8_t xel_count;
    bool is_info_changed;
    InfoSyncBulkBuffer_t packet;
} __attribute__((packed));
```

With associated per-motor structure:  
```cpp
struct XELInfoSyncRead_t {
    uint8_t* p_recv_buf;
    uint8_t id;
    uint8_t error;
} __attribute__((packed));
```

Refer to detailed protocol [here](https://docs.robotis.com/docs/dxl/protocol/protocol2/#fast-sync-read-0x8a):  

Fast Sync Read (0x8A)
Description
Enhanced Instruction for faster communication compared to Sync Read
One Status Packet is built and returned for all DYNAMIXELs if using Fast Sync Read Instruction regardless of number of DYNAMIXELs chained, as if one DYNAMIXEL has returned a single Status Packet.
Instruction Packet is formatted in the same way as Sync Read
Supported DYNAMIXELs:
X430/540 Series (Fw v45 or above, 2XL/2XC Not Supported)
X330 (Fw v46 or above)
P Series (Fw v12 or above)
RH-P12-RN(A) (Fw v13 or above)
note
Note: DYNAMIXEL Tips | Use Fast Sync and Fast Bulk Read Instruction for Speedy Communication

Parameter
Instruction Packet	Description
Parameter 1	Low-order byte from the starting address
Parameter 2	High-order byte from the starting address
Parameter 3	Low-order byte from the data length(X)
Parameter 4	High-order byte from the data length(X)
Parameter 4+1	1st Device ID
Parameter 4+2	2nd Device ID
⋯	⋯
Parameter 4+n	Nnd Device ID
Status Packet	Description
Parameter 1	1st Device ID
Parameter 2	1st Device First Byte
Parameter 3	1st Device Second Byte
⋯	⋯
Parameter X	1st Device X-th Byte
Parameter X+1	1st Device Low-order byte from CRC
Parameter X+2	1st Device High-order byte from CRC
Parameter X+3	2nd Device Error
Parameter X+4	2nd Device ID
Parameter X+4+1	2nd Device First Byte
Parameter X+4+2	2nd Device Second Byte
⋯	⋯
Parameter 2X+4	2nd Device X-th Byte
Parameter 2X+4+1	2nd Device Low-order byte from CRC
Parameter 2X+4+2	2nd Device High-order byte from CRC
⋯	⋯
Parameter nX+4	Nnd Device X-th Byte
note
Note: CRC values are used for internal calculation in DYNAMIXEL to confirm packet integrity between DYNAMIXELs. You can let the main controller check CRC only at the end of Status Packet.

note
Note: Each device respectively returns a particular part of Status Packet in response to Fast Sync Read Instruction. For more details, see Example below.

note
Note: Fast Sync Read Status Packet does not perform Byte Stuffing(0xFD) process.

Example
Example Description
ID3(XC330-T288) : Present Position(132, 0x0084, 4[byte]) = 166(0x000000A6)
ID7(XC330-T288) : Present Position(132, 0x0084, 4[byte]) = 2,079(0x0000081F)
ID4(XC330-T288) : Present Position(132, 0x0084, 4[byte]) = 1,023(0x000003FF)
Fast Sync Read Instruction Packet
H1	H2	H3	RSRV	Packet ID	LEN1	LEN2	INST	P1	P2	P3	P4	P5	P6	P7	CRC1	CRC2
0xFF	0xFF	0xFD	0x00	0xFE	0x0A	0x00	0x8A	0x84	0x00	0x04	0x00	0x03	0x07	0x04	0x20	0xF2
ID 3 Status Packet

| H1 | H2 | H3 | RSRV | Packet ID | LEN1 | LEN2 | INST | ERR | ID1 | D1 | D2 | D3 | D4 | CRC1 | CRC2 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0xFF | 0xFF | 0xFD | 0x00 | 0xFE | 0x19 | 0x00 | 0x55 | 0x00 | 0x03 | 0xA6 | 0x00 | 0x00 | 0x00 | 0x84 | 0x08 |

ID 7 Status Packet

| ERR | ID2 | D1 | D2 | D3 | D4 | CRC1 | CRC2 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0x00 | 0x07 | 0x1F | 0x08 | 0x00 | 0x00 | 0x16 | 0xCA |

ID 4 Status Packet

| ERR | ID3 | D1 | D2 | D3 | D4 | CRC1 | CRC2 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0x00 | 0x04 | 0xFF | 0x03 | 0x00 | 0x00 | 0xD1 | 0x9E |
