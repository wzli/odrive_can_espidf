#include <string.h>
#include <esp_log.h>
#include "driver/twai.h"
#include "odrive_can.h"

static void log_msg(const twai_message_t* msg, const char* str) {
    ESP_LOGW("ODriveCan", "%s (id %x flags %x len %d)", str, msg->identifier, msg->flags,
            msg->data_length_code);
}

esp_err_t odrive_send_get_command(uint8_t axis_id, uint8_t cmd_id) {
    if (axis_id > 0x3F || cmd_id > 0x1F) {
        return ESP_ERR_INVALID_ARG;
    }
    twai_message_t msg = {0};
    msg.identifier = ODRIVE_MSG_ID(axis_id, cmd_id);
    msg.rtr = 1;
    return twai_transmit(&msg, 0);
}

esp_err_t odrive_send_command(uint8_t axis_id, uint8_t cmd_id, const void* buf, uint8_t len) {
    twai_message_t msg = {0};
    if (axis_id > 0x3F || cmd_id > 0x1F || len > sizeof(msg.data) || (len > 0 && buf == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    msg.identifier = ODRIVE_MSG_ID(axis_id, cmd_id);
    msg.data_length_code = len;
    if (len > 0) {
        memcpy(msg.data, buf, len);
    }
    return twai_transmit(&msg, 0);
}

esp_err_t odrive_receive_updates(ODriveAxis* axes, uint8_t len) {
    if (!axes || len > 64) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t error;
    twai_message_t msg;
    while ((error = twai_receive(&msg, 0)) == ESP_OK) {
        if (msg.flags) {
            log_msg(&msg, "received message with invalid flag");
            continue;
        }
        // check axis id
        uint32_t axis_id = ODRIVE_AXIS_ID(msg.identifier);
        if (axis_id >= len) {
            log_msg(&msg, "received message with invalid identifier");
            continue;
        }
        // check message length
        uint8_t cmd_id = ODRIVE_CMD_ID(msg.identifier);
        if (msg.data_length_code != 8) {
            log_msg(&msg, "received message with invalid length");
            continue;
        }
        // parse message
        switch (cmd_id) {
            case ODRIVE_CMD_HEARTBEAT: {
                ODriveAxisState old_state = axes[axis_id].heartbeat.axis_current_state;
                memcpy(&axes[axis_id].heartbeat.axis_error, msg.data,
                        sizeof(axes[axis_id].heartbeat.axis_error));
                memcpy(&axes[axis_id].heartbeat.axis_current_state,
                        msg.data + sizeof(axes[axis_id].heartbeat.axis_error),
                        sizeof(axes[axis_id].heartbeat.axis_current_state));
                if (axes[axis_id].state_transition_callback &&
                        old_state != axes[axis_id].heartbeat.axis_current_state) {
                    axes[axis_id].state_transition_callback((uint8_t) axis_id,
                            axes[axis_id].heartbeat.axis_current_state, old_state,
                            axes[axis_id].state_transition_context);
                }
                axes[axis_id].updates.heartbeat = true;
                break;
            }
            case ODRIVE_CMD_GET_ENCODER_COUNT:
                memcpy(&axes[axis_id].encoder_count, msg.data,
                        sizeof(axes[axis_id].encoder_count));
                axes[axis_id].updates.encoder_count = true;
                break;
            case ODRIVE_CMD_GET_ENCODER_ESTIMATES:
                memcpy(&axes[axis_id].encoder_estimates, msg.data,
                        sizeof(axes[axis_id].encoder_estimates));
                axes[axis_id].updates.encoder_estimates = true;
                break;
            case ODRIVE_CMD_GET_SENSORLESS_ESTIMATES:
                memcpy(&axes[axis_id].sensorless_estimates, msg.data,
                        sizeof(axes[axis_id].sensorless_estimates));
                axes[axis_id].updates.sensorless_estimates = true;
                break;
            case ODRIVE_CMD_GET_IQ:
                memcpy(&axes[axis_id].iq, msg.data, sizeof(axes[axis_id].iq));
                axes[axis_id].updates.iq = true;
                break;
            case ODRIVE_CMD_GET_VBUS_VOLTAGE:
                memcpy(&axes[axis_id].vbus_voltage, msg.data,
                        sizeof(axes[axis_id].vbus_voltage));
                axes[axis_id].updates.vbus_voltage = true;
                break;
            case ODRIVE_CMD_GET_MOTOR_ERROR:
                memcpy(&axes[axis_id].motor_error, msg.data, sizeof(axes[axis_id].motor_error));
                axes[axis_id].updates.motor_error = true;
                break;
            case ODRIVE_CMD_GET_ENCODER_ERROR:
                memcpy(&axes[axis_id].encoder_error, msg.data,
                        sizeof(axes[axis_id].encoder_error));
                axes[axis_id].updates.encoder_error = true;
                break;
            case ODRIVE_CMD_GET_SENSORLESS_ERROR:
                memcpy(&axes[axis_id].sensorless_error, msg.data,
                        sizeof(axes[axis_id].sensorless_error));
                axes[axis_id].updates.sensorless_error = true;
                break;
            default:
                log_msg(&msg, "received message with invalid command");
                break;
        }
    }
    return error == ESP_ERR_TIMEOUT ? ESP_OK : error;
}
