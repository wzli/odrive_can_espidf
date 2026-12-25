# odrive_can_espidf

Lightweight [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/build-system.html?highlight=component) C component implementing the [ODrive CANSimple protocol](https://docs.odriverobotics.com/can-protocol) over the ESP32 TWAI (CAN) driver (`driver/twai.h`).

Tested on **ESP-IDF v4.3** with **ODrive fw-v0.5.2**.

**Example application:** see [`example.c`](example.c).

## Features & Protocol Overview

- **CANSimple 11-bit ID helpers** encoding `(axis_id << 5) | cmd_id` (6-bit `axis_id`: `0x00`–`0x3F`; 5-bit `cmd_id`: `0x00`–`0x1F`).
- **Command & RTR request transmission** via non-blocking `twai_transmit(&msg, 0)` calls (`odrive_send_command` and `odrive_send_get_command`).
- **Non-blocking receive parsing** via `odrive_receive_updates`, draining the TWAI RX queue (`twai_receive(&msg, 0)`) and populating an array of `ODriveAxis` structs.
- **State-transition callbacks**: optional per-axis callback invoked when a heartbeat changes `heartbeat.axis_current_state`.
- **Update tracking**: 1-bit `ODriveUpdates` flags are set to `true` whenever a corresponding CAN frame is parsed; clear them in application code after handling.
- **Complete header definitions**: command ID macros (`0x00`–`0x19` plus CANopen heartbeat `0x700`), axis state/error/mode enums, and payload structs matching ODrive CANSimple messages.

### Supported Incoming Frames

`odrive_receive_updates` parses the following 9 standard 8-byte data frames (frames with `msg.flags` set, `axis_id >= len`, `data_length_code != 8`, or any other `cmd_id` are dropped and logged at warning level under tag `"ODriveCan"`):

| Command ID | Field Updated on `ODriveAxis` | Update Flag on `ODriveUpdates` |
| --- | --- | --- |
| `ODRIVE_CMD_HEARTBEAT` (`0x01`) | `heartbeat` (`ODriveHeartbeat`) | `heartbeat` |
| `ODRIVE_CMD_GET_MOTOR_ERROR` (`0x03`) | `motor_error` (`uint64_t`) | `motor_error` |
| `ODRIVE_CMD_GET_ENCODER_ERROR` (`0x04`) | `encoder_error` (`uint32_t`) | `encoder_error` |
| `ODRIVE_CMD_GET_SENSORLESS_ERROR` (`0x05`) | `sensorless_error` (`uint32_t`) | `sensorless_error` |
| `ODRIVE_CMD_GET_ENCODER_ESTIMATES` (`0x09`) | `encoder_estimates` (`ODriveEncoderEstimates`) | `encoder_estimates` |
| `ODRIVE_CMD_GET_ENCODER_COUNT` (`0x0A`) | `encoder_count` (`ODriveEncoderCount`) | `encoder_count` |
| `ODRIVE_CMD_GET_IQ` (`0x14`) | `iq` (`ODriveIq`) | `iq` |
| `ODRIVE_CMD_GET_SENSORLESS_ESTIMATES` (`0x15`) | `sensorless_estimates` (`ODriveSensorlessEstimates`) | `sensorless_estimates` |
| `ODRIVE_CMD_GET_VBUS_VOLTAGE` (`0x17`) | `vbus_voltage` (`float`) | `vbus_voltage` |

## Requirements

- **ESP-IDF** with the TWAI driver (`driver/twai.h`). Tested on **ESP-IDF v4.3**.
- **ODrive firmware** supporting the CANSimple protocol. Tested on **ODrive fw-v0.5.2**.
- **External CAN transceiver & bus termination**: the ESP32 TWAI peripheral outputs logic-level TX/RX signals and requires an external CAN transceiver wired to the GPIOs configured in `TWAI_GENERAL_CONFIG_DEFAULT`, plus 120 Ω termination at each end of the bus.
- **Consecutive axis node IDs** starting at `0` (used directly to index the `ODriveAxis` array passed to `odrive_receive_updates`, where `len < 32` is currently asserted).

## ODrive Configuration

There is a built-in DIP switch that toggles the 120Ω CAN termination resistor (`CAN-R` is off `CAN+R` is on).

The following fields must be configured for each axis in [odrivetool](https://docs.odriverobotics.com/odrivetool.html):

```python
# currently the component only support consecutive IDs starting from 0
odrv0.axis0.config.can.node_id = 0 # 0 - 0x3F

# set can baudrate
odrv0.can.config.baud_rate = 250000 # max 1000000 (1Mbps)

# set encoder rate
odrv0.axis0.config.can.encoder_rate_ms = 10

# set heartbeat rate
odrv0.axis0.config.can.heartbeat_rate_ms = 100

# enable can output
odrv0.config.enable_can_a = True

# save and reboot
odrv0.save_configuration()
```

Make sure the baud rate configured in `TWAI_TIMING_CONFIG_*` on the ESP32 matches `odrv0.can.config.baud_rate`.

## Installation & Build

Add this repository into your ESP-IDF project's `components/` directory:

```bash
# As a git submodule
git submodule add https://github.com/wzli/odrive_can_espidf.git components/odrive_can_espidf

# Or clone directly
git clone https://github.com/wzli/odrive_can_espidf.git components/odrive_can_espidf
```

Then include the header in your source file:

```c
#include "odrive_can.h"
```

### Build System Notes

- **CMake (`CMakeLists.txt`)**: registers `odrive_can.c` with `INCLUDE_DIRS "."` via `idf_component_register`. It does not currently declare `REQUIRES`/`PRIV_REQUIRES driver`, relying on `driver/twai.h` being available in the build environment.
- **Legacy GNU Make (`component.mk`)**: sets `COMPONENT_ADD_INCLUDEDIRS=.`. Because `odrive_can.c` resides in the component root rather than `src/`, legacy GNU Make builds also need `COMPONENT_SRCDIRS=.` (not yet present on `main`).

## Usage

The snippet below is adapted from [`example.c`](example.c) (with the two missing closing parentheses on the `odrive_send_get_command` `ESP_ERROR_CHECK` calls fixed). Replace the TWAI TX/RX GPIO macros with the pins wired to your CAN transceiver.

```c
#include "odrive_can.h"
#include "driver/twai.h"
#include "freertos/task.h"

#define PIN_CAN_TX 12
#define PIN_CAN_RX 13
#define CAN_BAUD_RATE TWAI_TIMING_CONFIG_250KBITS
#define N_MOTORS 2

static void can_init() {
    twai_general_config_t g_config =
            TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, TWAI_MODE_NORMAL);
    g_config.intr_flags |= ESP_INTR_FLAG_IRAM;
    g_config.rx_queue_len = 32;
    g_config.tx_queue_len = 32;
    // make sure baudrate matches what is configured on the odrive
    twai_timing_config_t t_config = CAN_BAUD_RATE();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_ERROR_CHECK(twai_start());
}

static void odrive_state_transition_callback(
        uint8_t axis_id, ODriveAxisState new_state, ODriveAxisState old_state, void* context) {
    printf("axis_id %u, new_state %u, old_state %u\n", axis_id, new_state, old_state);
}

void app_main() {
    can_init();
    vTaskDelay(1);
    // objects to store received updates, callbacks are optional
    ODriveAxis axes[N_MOTORS] = {
            {.state_transition_callback = odrive_state_transition_callback,
                    .state_transition_context = NULL},
            {.state_transition_callback = odrive_state_transition_callback,
                    .state_transition_context = NULL},
    };
    // initialize odrive axes
    for (int i = 0; i < N_MOTORS; ++i) {
        ODriveControllerModes mode = {
                ODRIVE_CONTROL_MODE_POSITION,
                ODRIVE_INPUT_MODE_PASSTHROUGH,
        };
        ESP_ERROR_CHECK(
                odrive_send_command(i, ODRIVE_CMD_SET_CONTROLLER_MODES, &mode, sizeof(mode)));
        vTaskDelay(1);
    }
    // main loop
    for (TickType_t tick = xTaskGetTickCount();; vTaskDelayUntil(&tick, 10)) {
        for (int i = 0; i < N_MOTORS; ++i) {
            ESP_ERROR_CHECK(odrive_send_get_command(i, ODRIVE_CMD_GET_MOTOR_ERROR));
            vTaskDelay(1);
            ESP_ERROR_CHECK(odrive_send_get_command(i, ODRIVE_CMD_GET_ENCODER_ERROR));
            vTaskDelay(1);
            uint32_t state = ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL;
            if (axes[i].heartbeat.axis_current_state != state) {
                ESP_ERROR_CHECK(odrive_send_command(
                        i, ODRIVE_CMD_SET_REQUESTED_STATE, &state, sizeof(state)));
            } else {
                ODriveInputPosition input_pos = {tick / 100, 0, 0};
                ESP_ERROR_CHECK(odrive_send_command(
                        i, ODRIVE_CMD_SET_INPUT_POS, &input_pos, sizeof(input_pos)));
            }
            vTaskDelay(1);
            ESP_ERROR_CHECK(odrive_receive_updates(axes, N_MOTORS));
            printf("tick %u, axis_id %u, state %u, axis_err %u, motor_err %llu, enc_err %u, pos "
                   "%f, vel %f\n",
                    tick, i, axes[i].heartbeat.axis_current_state, axes[i].heartbeat.axis_error,
                    axes[i].motor_error, axes[i].encoder_error, axes[i].encoder_estimates.position,
                    axes[i].encoder_estimates.velocity);
        }
    }
}
```

> **Note:** On `main`, the caller is responsible for initializing the TWAI driver (`twai_driver_install` / `twai_start`) before calling any `odrive_*` function, and for including `<stdio.h>` if your toolchain requires it for `printf`.

## API Reference

All definitions below are taken verbatim from [`odrive_can.h`](odrive_can.h) (referencing [`odrive-interface.yaml`](https://github.com/odriverobotics/ODrive/blob/master/Firmware/odrive-interface.yaml) and the [ODrive CAN protocol docs](https://docs.odriverobotics.com/can-protocol)).

Units used by protocol messages:
- **position**: turns
- **velocity**: turns per second
- **torque**: Nm

### ID Helper Macros

| Macro | Definition | Description |
| --- | --- | --- |
| `ODRIVE_MSG_ID(AXIS_ID, CMD_ID)` | `((AXIS_ID << 5) \| CMD_ID)` | Combines axis ID and command ID into an 11-bit CAN ID. |
| `ODRIVE_AXIS_ID(MSG_ID)` | `(MSG_ID >> 5)` | Extracts the axis ID from a CAN ID. |
| `ODRIVE_CMD_ID(MSG_ID)` | `(MSG_ID & 0x1F)` | Extracts the 5-bit command ID from a CAN ID. |

> **Note:** Macro arguments are not individually parenthesized on `main`; pass simple variables/literals or wrap complex expressions in parentheses.

### Command IDs

| Macro | Value | Parsed by `odrive_receive_updates` |
| --- | --- | --- |
| `ODRIVE_CMD_CANOPEN_NMT` | `0x00` | No |
| `ODRIVE_CMD_HEARTBEAT` | `0x01` | Yes |
| `ODRIVE_CMD_ESTOP` | `0x02` | No |
| `ODRIVE_CMD_GET_MOTOR_ERROR` | `0x03` | Yes |
| `ODRIVE_CMD_GET_ENCODER_ERROR` | `0x04` | Yes |
| `ODRIVE_CMD_GET_SENSORLESS_ERROR` | `0x05` | Yes |
| `ODRIVE_CMD_SET_AXIS_NODE_ID` | `0x06` | No |
| `ODRIVE_CMD_SET_REQUESTED_STATE` | `0x07` | No |
| `ODRIVE_CMD_SET_STARTUP_CONFIG` | `0x08` | No |
| `ODRIVE_CMD_GET_ENCODER_ESTIMATES` | `0x09` | Yes |
| `ODRIVE_CMD_GET_ENCODER_COUNT` | `0x0A` | Yes |
| `ODRIVE_CMD_SET_CONTROLLER_MODES` | `0x0B` | No |
| `ODRIVE_CMD_SET_INPUT_POS` | `0x0C` | No |
| `ODRIVE_CMD_SET_INPUT_VEL` | `0x0D` | No |
| `ODRIVE_CMD_SET_INPUT_TORQUE` | `0x0E` | No |
| `ODRIVE_CMD_SET_LIMITS` | `0x0F` | No |
| `ODRIVE_CMD_START_ANTICOGGING` | `0x10` | No |
| `ODRIVE_CMD_SET_TRAJ_VEL_LIMIT` | `0x11` | No |
| `ODRIVE_CMD_SET_TRAJ_ACCEL_LIMITs` | `0x12` | No |
| `ODRIVE_CMD_SET_TRAJ_INERTIA` | `0x13` | No |
| `ODRIVE_CMD_GET_IQ` | `0x14` | Yes |
| `ODRIVE_CMD_GET_SENSORLESS_ESTIMATES` | `0x15` | Yes |
| `ODRIVE_CMD_REBOOT` | `0x16` | No |
| `ODRIVE_CMD_GET_VBUS_VOLTAGE` | `0x17` | Yes |
| `ODRIVE_CMD_CLEAR_ERRORS` | `0x18` | No |
| `ODRIVE_CMD_SET_LINEAR_COUNT` | `0x19` | No |
| `ODRIVE_CMD_CANOPEN_HEARTBEAT` | `0x700` | No |

Notes:
- `ODRIVE_CMD_SET_TRAJ_ACCEL_LIMITs` has a trailing lowercase `s` in `odrive_can.h`.
- `ODRIVE_CMD_CANOPEN_HEARTBEAT` (`0x700`) is the full 11-bit CANopen heartbeat base identifier (`0x700 + node_id`), not a 5-bit CANSimple command ID; do not pass it to `ODRIVE_MSG_ID`.

### Enums

#### `ODriveAxisState`

| Constant | Value |
| --- | --- |
| `ODRIVE_AXIS_STATE_UNDEFINED` | `0` |
| `ODRIVE_AXIS_STATE_IDLE` | `1` |
| `ODRIVE_AXIS_STATE_STARTUP_SEQUENCE` | `2` |
| `ODRIVE_AXIS_STATE_FULL_CALIBRATION_SEQUENCE` | `3` |
| `ODRIVE_AXIS_STATE_MOTOR_CALIBRATION` | `4` |
| `ODRIVE_AXIS_STATE_ENCODER_INDEX_SEARCH` | `6` |
| `ODRIVE_AXIS_STATE_ENCODER_OFFSET_CALIBRATION` | `7` |
| `ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL` | `8` |
| `ODRIVE_AXIS_STATE_LOCKIN_SPIN` | `9` |
| `ODRIVE_AXIS_STATE_ENCODER_DIR_FIND` | `10` |
| `ODRIVE_AXIS_STATE_HOMING` | `11` |
| `ODRIVE_AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION` | `12` |
| `ODRIVE_AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION` | `13` |

*(Value `5` is commented as `// missing 5` in `odrive_can.h`.)*

#### `ODriveAxisError`

| Constant | Value |
| --- | --- |
| `ODRIVE_AXIS_ERROR_INVALID_STATE` | `0x1` |
| `ODRIVE_AXIS_ERROR_WATCHDOG_TIMER_EXPIRED` | `0x800` |
| `ODRIVE_AXIS_ERROR_MIN_ENDSTOP_PRESSED` | `0x1000` |
| `ODRIVE_AXIS_ERROR_MAX_ENDSTOP_PRESSED` | `0x2000` |
| `ODRIVE_AXIS_ERROR_ESTOP_REQUESTED` | `0x4000` |
| `ODRIVE_AXIS_ERROR_HOMING_WITHOUT_ENDSTOP` | `0x20000` |
| `ODRIVE_AXIS_ERROR_OVER_TEMP` | `0x40000` |
| `ODRIVE_AXIS_ERROR_UNKNOWN_POSITION` | `0x80000` |

#### `ODriveControlMode`

| Constant | Value |
| --- | --- |
| `ODRIVE_CONTROL_MODE_VOLTAGE` | `0` |
| `ODRIVE_CONTROL_MODE_TORQUE` | `1` |
| `ODRIVE_CONTROL_MODE_VELOCITY` | `2` |
| `ODRIVE_CONTROL_MODE_POSITION` | `3` |

#### `ODriveInputMode`

| Constant | Value |
| --- | --- |
| `ODRIVE_INPUT_MODE_INACTIVE` | `0` |
| `ODRIVE_INPUT_MODE_PASSTHROUGH` | `1` |
| `ODRIVE_INPUT_MODE_VEL_RAMP` | `2` |
| `ODRIVE_INPUT_MODE_POS_FILTER` | `3` |
| `ODRIVE_INPUT_MODE_MIX_CHANNELS` | `4` |
| `ODRIVE_INPUT_MODE_TRAP_TRAJ` | `5` |
| `ODRIVE_INPUT_MODE_TORQUE_RAMP` | `6` |
| `ODRIVE_INPUT_MODE_MIRROR` | `7` |
| `ODRIVE_INPUT_MODE_TUNING` | `8` |

### Payload Structs

| Struct / Typedef | Fields |
| --- | --- |
| `ODriveHeartbeat` | `uint32_t axis_error;`<br>`uint32_t axis_current_state;` *(see note below)* |
| `ODriveEncoderEstimates` | `float position;`<br>`float velocity;` |
| `ODriveEncoderCount` | `int32_t shadow_count;`<br>`int32_t count_cpr;` |
| `ODriveControllerModes` | `int32_t control_mode;`<br>`int32_t input_mode;` |
| `ODriveInputPosition` | `float position;`<br>`int16_t velocity_x1000;`<br>`int16_t torque_x1000;` |
| `ODriveInputVelocity` | `float velocity;`<br>`float torque;` |
| `ODriveInputLimits` | `float velocity_limit;`<br>`float current_limit;` |
| `ODriveTrajAccelLimit` | `float accel_limit;`<br>`float decel_limit;` |
| `ODriveIq` | `float setpoint;`<br>`float measured;` |
| `ODriveSensorlessEstimates` | `typedef ODriveEncoderEstimates ODriveSensorlessEstimates;` |

> **Note on `ODriveHeartbeat.axis_current_state`:** On `main`, this field is `uint32_t` (matching the struct in `odrive_can.h`). Later ODrive firmware versions (e.g. fw-v0.5.5) encode `axis_current_state` as a `uint8_t` followed by controller status flags, which affects decoding when upper bytes are non-zero.

#### `ODriveUpdates`

Bitfield struct of 1-bit `bool` flags set to `true` by `odrive_receive_updates` when each message type is received:

- `bool motor_error : 1;`
- `bool encoder_error : 1;`
- `bool sensorless_error : 1;`
- `bool heartbeat : 1;`
- `bool encoder_count : 1;`
- `bool encoder_estimates : 1;`
- `bool sensorless_estimates : 1;`
- `bool iq : 1;`
- `bool vbus_voltage : 1;`

#### `ODriveAxis`

Per-axis state container passed as an array to `odrive_receive_updates`:

```c
typedef struct {
    uint64_t motor_error;
    uint32_t encoder_error;
    uint32_t sensorless_error;
    ODriveHeartbeat heartbeat;
    ODriveEncoderCount encoder_count;
    ODriveEncoderEstimates encoder_estimates;
    ODriveSensorlessEstimates sensorless_estimates;
    ODriveIq iq;
    float vbus_voltage;
    ODriveUpdates updates;

    void (*state_transition_callback)(
            uint8_t axis_id, ODriveAxisState new_state, ODriveAxisState old_state, void* context);
    void* state_transition_context;
} ODriveAxis;
```

### Functions

```c
esp_err_t odrive_send_command(uint8_t axis_id, uint8_t cmd_id, const void* buf, uint8_t len);
esp_err_t odrive_send_get_command(uint8_t axis_id, uint8_t cmd_id);
esp_err_t odrive_receive_updates(ODriveAxis* axes, uint8_t len);
```

- **`odrive_send_command(axis_id, cmd_id, buf, len)`**: builds a standard TWAI frame with identifier `ODRIVE_MSG_ID(axis_id, cmd_id)`, copies `len` bytes from `buf` into `msg.data` via `memcpy`, and calls `twai_transmit(&msg, 0)`. Returns the result of `twai_transmit`. On `main`, callers must ensure `len <= 8` and `buf != NULL`.
- **`odrive_send_get_command(axis_id, cmd_id)`**: builds an RTR frame (`msg.rtr = 1`) with identifier `ODRIVE_MSG_ID(axis_id, cmd_id)` and calls `twai_transmit(&msg, 0)`. Returns the result of `twai_transmit`.
- **`odrive_receive_updates(axes, len)`**: asserts `axes != NULL` and `len < 32`, then loops calling `twai_receive(&msg, 0)` until the RX queue is empty (`ESP_ERR_TIMEOUT` is converted to `ESP_OK`; other TWAI errors are returned). Valid 8-byte standard data frames update the corresponding `axes[axis_id]` field and set its `updates.*` flag. On `ODRIVE_CMD_HEARTBEAT`, if `state_transition_callback` is non-NULL and `axis_current_state` changed, the callback is invoked with `(axis_id, new_state, old_state, state_transition_context)`.

## Project Structure

| File | Description |
| --- | --- |
| [`odrive_can.h`](odrive_can.h) | Public API header: CAN ID macros, command IDs, enums, payload structs, `ODriveAxis`, and function declarations. |
| [`odrive_can.c`](odrive_can.c) | Component implementation wrapping `driver/twai.h`. |
| [`example.c`](example.c) | Example ESP-IDF `app_main` controlling two axes in position mode. |
| [`CMakeLists.txt`](CMakeLists.txt) | ESP-IDF CMake component registration. |
| [`component.mk`](component.mk) | Legacy ESP-IDF GNU Make component file. |
| [`README.md`](README.md) | Documentation and configuration guide. |
| [`LICENSE`](LICENSE) | MIT License text. |

## Related Repositories

- [`wzli/SlabRobot`](https://github.com/wzli/SlabRobot)
- [`wzli/ODrive`](https://github.com/wzli/ODrive) — High performance motor control

## License

Licensed under the [MIT License](LICENSE) (Copyright (c) 2021 wzli).
