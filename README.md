# PLC Modbus TCP Simulator

A Modbus TCP simulator written in C++ (Boost.Asio). It serves as both:

1. a generic Modbus register simulator, and
2. a **CBCT rotary-axis PLC simulator** for the `cbct_client` project
   (`/home/szg/code/cbct_client`).

When `[simulation] enabled = true` (default), the simulator emulates the axis
contract used by the client: it consumes the command/parameter registers,
integrates gantry angle, generates trigger angles into an 8-entry ring, and
publishes a status block.

## Building

```bash
cmake -B build -S .
cmake --build build -j"$(nproc)"
```

Requires C++17, CMake 3.20+, Boost (system).

## Running

```bash
# from the project root (config/plc_server.conf is found automatically)
./build/plc_server

# custom config / port
./build/plc_server -c config/plc_server.conf -p 1503

# debug logging
./build/plc_server -d
```

Default listen address is `0.0.0.0:1502` (not 502: 502 requires root).
If another process occupies 1502, start on 1503 and point the client at it:

```bash
# terminal 1
./build/plc_server -p 1503

# terminal 2
CBCT_PLC_PORT=1503 /path/to/cbct_client-build/cbct_client
```

Configuration files are searched as `config/plc_server.conf`, then
`../config/plc_server.conf`, then built-in defaults. The loader reads the INI
format; `config/default.json` is kept only as a reference document.

## CBCT register contract

Matches `cbct_client/core/device/plc/plc_blocks.h`. 16-bit registers, 32-bit
values are high word first.

### Holding registers (client → PLC)

| Address | Field |
|---|---|
| 0 | `hostState` (0 Idle, 1 Preparing, 2 Ready, 3 Acquiring, 4 Stopping, 5 Error) |
| 1 | `commandBits` |
| 2..3 | `heartbeatOut` u32 |
| 4..5 | `targetAngleMilliDeg` i32 |
| 6..7 | `speedMilliDegS` i32 |
| 8 | `kv` |
| 9 | `ma` |
| 10 | `exposureMs` |
| 11..12 | `startAngleMilliDeg` i32 |
| 13 | `expectedFrames` |
| 14 | `crc16` (CRC-16/MODBUS over registers 4..13) |

Command bits: `Start=1<<0, Stop=1<<1, Reset=1<<2, Home=1<<3,
ExposureEnable=1<<4, QuickStop=1<<5, Abort=1<<6`.

### Input registers (PLC → client)

| Address | Field |
|---|---|
| 0 | `state` bits: `Running=1<<0, InPosition=1<<1, HomingDone=1<<2,`
`ServoEnabled=1<<3, InterlockOk=1<<4, Estop=1<<5, Fault=1<<6` |
| 1 | `faultCode` |
| 2 | `heartbeatIn` (increments every tick) |
| 3..4 | `angleMilliDeg` i32 |
| 5..6 | `velocityMilliDegS` i32 |
| 7..8 | `triggerCount` u32 |
| 9 | `traceHead` (next write slot) |
| 10 | `traceTotal` (cumulative writes, u16 wrap) |
| 11 + 3i | `trace[i].idx` u16 |
| 12 + 3i | `trace[i].angleMilliDeg` high word |
| 13 + 3i | `trace[i].angleMilliDeg` low word |

`i = 0..7`, ending at register 34.

The simulator generates exactly `expectedFrames` trigger angles per scan,
spaced `span / expectedFrames` apart (`span = end - start`, full turn when 0).
It clamps the final angle to `end - 1 milli-degree` so a full 360° scan is not
normalized back to 0° by the client.

## Function codes

| Code | Name |
|---|---|
| 0x03 | Read Holding Registers |
| 0x04 | Read Input Registers |
| 0x05 | Write Single Coil |
| 0x06 | Write Single Register |
| 0x0F | Write Multiple Coils |
| 0x10 | Write Multiple Registers |

TCP stream framing follows the MBAP length field; multiple requests in one
segment and partial frames across reads are both handled. Responses are
serialized through a single write queue.

## Simulation configuration

```ini
[simulation]
enabled = true
tick_ms = 5
start_angle_deg = 0
frames_per_rotation = 720     ; fallback when expectedFrames = 0
trigger_step_deg = 0          ; >0 overrides frames_per_rotation
default_speed_deg_s = 18      ; fallback when speed = 0
homing_ms = 300               ; reserved (homing is currently instantaneous)
```

## Testing

`test_server.sh` exercises basic register read/write with a raw Python socket.
The CBCT-specific behaviour (coalesced frames, split frames, trigger count,
heartbeat, end-of-rotation, second scan) can be checked with a small raw
socket script against the running simulator.
