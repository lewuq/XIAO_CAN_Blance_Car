/** CAN command, configuration and feedback protocol. */
#include "can_protocol.h"
#include "can.h"
#include "app_config.h"
#include "motor_app.h"
#include <math.h>

static uint8_t node_id = CAN_NODE_ID_DEFAULT;
static uint8_t last_seq;
static uint32_t last_feedback_ms;
static uint32_t last_legacy_ms;
static uint8_t reset_pending;
static uint32_t reset_at_ms;

static uint8_t frame_checksum(const uint8_t *data)
{
    return (uint8_t)(data[0] ^ data[1] ^ data[2] ^ data[4] ^ data[5] ^ data[6] ^ data[7]);
}

static float read_f32(const uint8_t *data)
{
    union { uint32_t bits; float value; } decoded;
    decoded.bits = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                   ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    return decoded.value;
}

static uint16_t read_u16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static int32_t read_s16(const uint8_t *data)
{
    uint16_t value = read_u16(data);
    return (int32_t)value - ((value >= 0x8000u) ? 65536 : 0);
}

static void write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static int32_t scale_signed(float value, float scale, int32_t min, int32_t max)
{
    if (isnan(value))
    {
        return 0;
    }
    float scaled = value * scale;
    if (scaled >= (float)max)
    {
        return max;
    }
    if (scaled <= (float)min)
    {
        return min;
    }
    return (int32_t)scaled;
}

static void can_send(uint32_t id, uint8_t data[8])
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox;
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8u;
    (void)HAL_CAN_AddTxMessage(&hcan, &header, data, &mailbox);
}

static void send_ack(uint8_t address, uint8_t cmd, uint8_t status, uint8_t value)
{
    uint8_t data[8] = {(uint8_t)(cmd | CAN_CFG_ACK), status, value};
    data[3] = frame_checksum(data);
    can_send(CAN_ID_CONFIG_BASE + address, data);
}

static uint8_t ack_status(int result)
{
    switch (result)
    {
    case APP_OK:         return CAN_ACK_OK;
    case APP_BUSY:       return CAN_ACK_BUSY;
    case APP_FLASH_FAIL: return CAN_ACK_FLASH_FAIL;
    default:             return CAN_ACK_BAD_ARG;
    }
}

static void handle_config(const uint8_t *data)
{
    uint8_t cmd = data[0];
    uint8_t address = node_id;
    int result = APP_BAD_ARG;
    uint8_t value = 0u;

    /* Requests and responses share the ID. */
    if ((cmd & CAN_CFG_ACK) != 0u)
    {
        return;
    }
    if (frame_checksum(data) != data[3])
    {
        send_ack(address, cmd, CAN_ACK_BAD_CHECKSUM, 0u);
        return;
    }

    switch (cmd)
    {
    case CAN_CFG_SET_ID:
        value = data[1];
        if ((value < CAN_NODE_ID_MIN) || (value > CAN_NODE_ID_MAX))
        {
            send_ack(address, cmd, CAN_ACK_BAD_ID, value);
            return;
        }
        result = MotorApp_SetNodeId(value, data[2]);
        break;

    case CAN_CFG_SET_MODE:
        value = data[1];
        result = MotorApp_SetMode((MotorMode)value, data[2]);
        break;

    case CAN_CFG_SAVE:
        result = MotorApp_SaveParams();
        break;

    case CAN_CFG_FACTORY_RESET:
    case CAN_CFG_REBOOT:
        result = (cmd == CAN_CFG_FACTORY_RESET) ? MotorApp_LoadDefaults() : APP_OK;
        if (result == APP_OK)
        {
            MotorApp_Stop();
            reset_pending = 1u;
            reset_at_ms = HAL_GetTick();
        }
        break;

    case CAN_CFG_SET_LIMITS:
        result = MotorApp_SetLimits((float)read_u16(&data[1]) * 0.01f,
                                    (float)read_u16(&data[4]) * 0.1f, data[6]);
        break;

    case CAN_CFG_SET_GAINS:
        result = MotorApp_SetGains((float)read_s16(&data[1]) * 0.01f,
                                   (float)read_s16(&data[4]) * 0.1f,
                                   (float)data[6] * 0.1f, data[7]);
        break;

    case CAN_CFG_SET_RATCHET:
        result = MotorApp_SetRatchetParams((float)read_u16(&data[1]) * 0.001f,
                                           (float)read_u16(&data[4]) * 0.01f,
                                           (float)data[6] * 0.01f, data[7]);
        break;

    case CAN_CFG_ZERO:
        result = MotorApp_SetZero();
        break;

    case CAN_CFG_CALIBRATE:
        if ((data[1] == 0x5Au) && (data[2] == 0xA5u))
        {
            result = MotorApp_RequestCalibration();
        }
        break;

    case CAN_CFG_CLEAR_FAULT:
        result = MotorApp_ClearFault();
        break;

    case CAN_CFG_SET_POLES:
        value = data[1];
        result = MotorApp_SetPolePairs((int32_t)value, data[2]);
        break;

    default:
        break;
    }

    send_ack(address, cmd, ack_status(result), value);
}

static uint32_t legacy_command_id(uint8_t id)
{
    return (id < 5u) ? CAN_ID_LEGACY_LOW : CAN_ID_LEGACY_HIGH;
}

static void configure_filter(uint32_t bank, uint32_t first_id, uint32_t second_id,
                             uint32_t fifo, uint32_t active)
{
    /* Scale 32, identifier list. Standard ID occupies bits 31:21. The
     * low word also matches IDE=0 and RTR=0. */
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = first_id << 5;
    filter.FilterMaskIdHigh = second_id << 5;
    filter.FilterFIFOAssignment = fifo;
    filter.FilterActivation = active;
    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK)
    {
        Error_Handler();
    }
}

static void configure_address_filters(void)
{
    configure_filter(0u, CAN_ID_CMD_BASE + node_id, CAN_ID_CONFIG_BASE + node_id,
                     CAN_FILTER_FIFO0, ENABLE);
    uint32_t legacy_id = legacy_command_id(node_id);
    uint32_t active = ((g_config.legacy_enable != 0u) && (node_id <= CAN_PROTO_LEGACY_MAX_ID))
                        ? ENABLE : DISABLE;
    configure_filter(1u, legacy_id, legacy_id, CAN_FILTER_FIFO0, active);
}

void CanProtocol_Init(uint8_t id)
{
    node_id = ((id >= CAN_NODE_ID_MIN) && (id <= CAN_NODE_ID_MAX)) ? id : CAN_NODE_ID_DEFAULT;
    configure_address_filters();
    configure_filter(2u, CAN_ID_BROADCAST, CAN_ID_BROADCAST, CAN_FILTER_FIFO1, ENABLE);
    if (HAL_CAN_Start(&hcan) != HAL_OK)
    {
        Error_Handler();
    }

    last_feedback_ms = HAL_GetTick();
    last_legacy_ms = last_feedback_ms;
}

static void send_legacy_feedback(void)
{
    uint8_t data[8] = {0};
    uint32_t angle = (uint32_t)scale_signed(g_motor.shaft_angle, 1000.0f, INT32_MIN, INT32_MAX);
    uint16_t speed = (uint16_t)scale_signed(g_motor.shaft_velocity, 10.0f, INT16_MIN, INT16_MAX);
    write_u16(&data[0], (uint16_t)angle);
    write_u16(&data[2], (uint16_t)(angle >> 16));
    write_u16(&data[4], speed);
    can_send(CAN_ID_LEGACY_LOW + node_id, data);
}

void CanProtocol_Process(void)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    uint8_t stopped = 0u;
    for (uint8_t i = 0u; i < 3u &&
         HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO1) != 0u; i++)
    {
        if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO1, &header, data) != HAL_OK)
        {
            break;
        }
        MotorApp_LatchStop();
        stopped = 1u;
    }

    /* Discard commands queued before the stop, including an older clear. */
    if (stopped != 0u)
    {
        uint32_t queued = HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0);
        for (uint32_t i = 0u; i < queued; i++)
        {
            if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
            {
                break;
            }
        }
    }

    for (uint8_t i = 0u; i < 4u && stopped == 0u && reset_pending == 0u; i++)
    {
        if ((HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO1) != 0u) ||
            (HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) == 0u) ||
            (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &header, data) != HAL_OK))
        {
            break;
        }
        if ((header.IDE != CAN_ID_STD) || (header.RTR != CAN_RTR_DATA) || (header.DLC != 8u))
        {
            continue;
        }

        uint32_t id = header.StdId;
        if ((id == (CAN_ID_CMD_BASE + node_id)) && (frame_checksum(data) == data[3]))
        {
            if (MotorApp_ApplyCommand(data[0], data[1], read_f32(&data[4]), 1u) == APP_OK)
            {
                last_seq = data[2];
            }
        }
        else if (id == (CAN_ID_CONFIG_BASE + node_id))
        {
            handle_config(data);
        }
        else if ((g_config.legacy_enable != 0u) && (node_id <= CAN_PROTO_LEGACY_MAX_ID) &&
                 (id == legacy_command_id(node_id)))
        {
            uint8_t index = (uint8_t)((node_id - 1u) % 4u);
            float voltage = (float)read_s16(&data[index * 2u]) * 0.001f;
            (void)MotorApp_ApplyCommand(MOTOR_MODE_TORQUE, CMD_FLAG_ENABLE, voltage, 1u);
        }
    }

    uint32_t now = HAL_GetTick();
    if (reset_pending != 0u)
    {
        if ((now - reset_at_ms) >= 100u)
        {
            MotorApp_Reboot();
        }
        return;
    }

    /* Keep a transmit mailbox available for configuration responses. */
    if ((g_config.legacy_enable != 0u) && (node_id <= CAN_PROTO_LEGACY_MAX_ID) &&
        ((now - last_legacy_ms) >= CAN_LEGACY_FEEDBACK_PERIOD_MS) &&
        (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 1u))
    {
        last_legacy_ms = now;
        send_legacy_feedback();
    }

    if (((now - last_feedback_ms) >= CAN_FEEDBACK_PERIOD_MS) &&
        (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 1u))
    {
        last_feedback_ms = now;
        CanProtocol_SendFeedback();
    }
}

void CanProtocol_SendFeedback(void)
{
    uint8_t data[8] = {(uint8_t)g_motor.mode, g_motor.status, g_motor.fault, last_seq};
    uint16_t angle = (uint16_t)scale_signed(g_motor.shaft_angle, 100.0f, INT16_MIN, INT16_MAX);
    uint16_t speed = (uint16_t)scale_signed(g_motor.shaft_velocity, 10.0f, INT16_MIN, INT16_MAX);
    write_u16(&data[4], angle);
    write_u16(&data[6], speed);
    can_send(CAN_ID_FEEDBACK_BASE + node_id, data);
}

void CanProtocol_SetNodeId(uint8_t id)
{
    if ((id >= CAN_NODE_ID_MIN) && (id <= CAN_NODE_ID_MAX))
    {
        node_id = id;
        last_seq = 0u;
        configure_address_filters();
    }
}

uint8_t CanProtocol_GetNodeId(void)
{
    return node_id;
}

uint8_t CanProtocol_IsResetPending(void)
{
    return reset_pending;
}
