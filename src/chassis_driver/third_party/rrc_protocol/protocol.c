/**
 * @file protocol.c
 * @brief 协议编解码: CRC16-CCITT-FALSE + 流式帧解析器
 */
#include "protocol.h"
#include <string.h>

/* 解析状态 */
enum {
    ST_SOF1 = 0,
    ST_SOF2,
    ST_MSG_ID,
    ST_SEQ,
    ST_LEN_LO,
    ST_LEN_HI,
    ST_PAYLOAD,
    ST_CRC_LO,
    ST_CRC_HI,
};

/* CRC16-CCITT-FALSE: poly=0x1021, init=0xFFFF, 不反转, 无 xorout */
static uint16_t crc16_update(uint16_t crc, uint8_t data)
{
    crc ^= (uint16_t)data << 8;
    for (int i = 0; i < 8; i++) {
        if (crc & 0x8000U) {
            crc = (uint16_t)((crc << 1) ^ 0x1021U);
        } else {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t proto_crc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0; i < len; i++) {
        crc = crc16_update(crc, data[i]);
    }
    return crc;
}

uint32_t proto_encode(uint8_t *buf, uint32_t buf_size, uint8_t msg_id, uint8_t seq,
                      const uint8_t *payload, uint16_t len)
{
    uint32_t total = PROTO_OVERHEAD + len;
    if (total > buf_size || len > COMM_FRAME_MAX_PAYLOAD) {
        return 0;
    }

    buf[0] = PROTO_SOF1;
    buf[1] = PROTO_SOF2;
    buf[2] = msg_id;
    buf[3] = seq;
    buf[4] = (uint8_t)(len & 0xFFU);
    buf[5] = (uint8_t)(len >> 8);

    if (len && payload) {
        memcpy(&buf[PROTO_HEADER_LEN], payload, len);
    }

    uint16_t crc = proto_crc16(&buf[2], (uint32_t)len + 4U);   /* msg_id..payload */
    buf[PROTO_HEADER_LEN + len]      = (uint8_t)(crc & 0xFFU);
    buf[PROTO_HEADER_LEN + len + 1]  = (uint8_t)(crc >> 8);
    return total;
}

void proto_parser_init(proto_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->state = ST_SOF1;
}

bool proto_parser_feed(proto_parser_t *p, uint8_t byte)
{
    switch (p->state) {
    case ST_SOF1:
        if (byte == PROTO_SOF1) {
            p->state = ST_SOF2;
        }
        return false;

    case ST_SOF2:
        if (byte == PROTO_SOF2) {
            p->state = ST_MSG_ID;
        } else if (byte == PROTO_SOF1) {
            /* 连续 0xA5, 重新等第二个字节 */
            p->state = ST_SOF2;
        } else {
            p->state = ST_SOF1;
        }
        return false;

    case ST_MSG_ID:
        p->frame.msg_id = byte;
        p->crc_calc = crc16_update(0xFFFFU, byte);
        p->state = ST_SEQ;
        return false;

    case ST_SEQ:
        p->frame.seq = byte;
        p->crc_calc = crc16_update(p->crc_calc, byte);
        p->state = ST_LEN_LO;
        return false;

    case ST_LEN_LO:
        p->len = byte;
        p->crc_calc = crc16_update(p->crc_calc, byte);
        p->state = ST_LEN_HI;
        return false;

    case ST_LEN_HI:
        p->len = (uint16_t)(p->len | ((uint16_t)byte << 8));
        p->crc_calc = crc16_update(p->crc_calc, byte);
        p->idx = 0;
        if (p->len > COMM_FRAME_MAX_PAYLOAD) {
            p->stat_overflow++;
            p->state = ST_SOF1;
            return false;
        }
        p->state = (p->len == 0) ? ST_CRC_LO : ST_PAYLOAD;
        return false;

    case ST_PAYLOAD:
        p->frame.payload[p->idx++] = byte;
        p->crc_calc = crc16_update(p->crc_calc, byte);
        if (p->idx >= p->len) {
            p->state = ST_CRC_LO;
        }
        return false;

    case ST_CRC_LO:
        p->crc_lo = byte;
        p->state = ST_CRC_HI;
        return false;

    case ST_CRC_HI: {
        uint16_t crc_rx = (uint16_t)(p->crc_lo | ((uint16_t)byte << 8));
        p->state = ST_SOF1;
        if (crc_rx != p->crc_calc) {
            p->stat_crc_err++;
            return false;
        }
        p->frame.len = p->len;
        p->stat_ok++;
        return true;
    }

    default:
        p->state = ST_SOF1;
        return false;
    }
}