/*=============================================================================
 *  modbus_core.c - Lõi Modbus RTU slave (xem modbus_core.h)
 *===========================================================================*/
#include "modbus_core.h"

uint16_t mb_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint8_t  i;

    while (len--) {
        crc ^= *buf++;
        for (i = 0; i < 8; i++) {
            if (crc & 1u) crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            else          crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

/* G?n CRC (byte th?p tr??c) vào cu?i khung dài len; tr? v? ?? dài m?i,
 * ho?c 0 n?u là broadcast (không ???c tr? l?i).                              */
static uint16_t finish(uint8_t *resp, uint16_t len, uint8_t bcast)
{
    uint16_t crc;

    if (bcast) return 0;
    crc = mb_crc16(resp, len);
    resp[len++] = (uint8_t)(crc & 0xFFu);
    resp[len++] = (uint8_t)(crc >> 8);
    return len;
}

static uint16_t exception(uint8_t *resp, uint8_t addr, uint8_t fc, uint8_t code, uint8_t bcast)
{
    resp[0] = addr;
    resp[1] = (uint8_t)(fc | 0x80u);
    resp[2] = code;
    return finish(resp, 3, bcast);
}

uint16_t mb_process(uint8_t slave_addr,
                    const uint8_t *req, uint16_t req_len,
                    uint8_t *resp, uint16_t resp_max,
                    mb_read_fn rd, mb_write_fn wr)
{
    uint8_t  addr, fc, bcast, st;
    uint16_t crc_rx, start, qty, i, v, n;

    if (req_len < 4u || req_len > MB_MAX_FRAME || resp_max < 8u) return 0;

    addr = req[0];
    if (addr != slave_addr && addr != 0u) return 0;

    crc_rx = (uint16_t)(req[req_len - 2u] | ((uint16_t)req[req_len - 1u] << 8));
    if (crc_rx != mb_crc16(req, (uint16_t)(req_len - 2u))) return 0;

    fc    = req[1];
    bcast = (addr == 0u) ? 1u : 0u;

    switch (fc) {

    case 0x03:
    case 0x04:
        if (bcast) return 0;                        /* ??c không có broadcast  */
        if (req_len != 8u) return 0;                /* khung sai ??nh d?ng     */
        start = (uint16_t)(((uint16_t)req[2] << 8) | req[3]);
        qty   = (uint16_t)(((uint16_t)req[4] << 8) | req[5]);
        if (qty < 1u || qty > MB_MAX_READ_REGS)
            return exception(resp, addr, fc, MB_EXC_ILLEGAL_VALUE, bcast);
        if (resp_max < (uint16_t)(5u + 2u * qty)) return 0;

        resp[0] = addr;
        resp[1] = fc;
        resp[2] = (uint8_t)(qty * 2u);
        for (i = 0; i < qty; i++) {
            if (rd((uint16_t)(start + i), &v) != 0u)
                return exception(resp, addr, fc, MB_EXC_ILLEGAL_ADDRESS, bcast);
            resp[3u + 2u * i] = (uint8_t)(v >> 8);
            resp[4u + 2u * i] = (uint8_t)(v & 0xFFu);
        }
        return finish(resp, (uint16_t)(3u + 2u * qty), bcast);

    case 0x06:
        if (req_len != 8u) return 0;
        start = (uint16_t)(((uint16_t)req[2] << 8) | req[3]);
        v     = (uint16_t)(((uint16_t)req[4] << 8) | req[5]);
        st = wr(start, v, 0u);
        if (st != 0u) return exception(resp, addr, fc, st, bcast);
        (void)wr(start, v, 1u);
        if (bcast) return 0;
        for (n = 0; n < 6u; n++) resp[n] = req[n];  /* tr? l?i y nguyên yêu c?u */
        return finish(resp, 6u, bcast);

    case 0x10:
        if (req_len < 9u) return 0;
        start = (uint16_t)(((uint16_t)req[2] << 8) | req[3]);
        qty   = (uint16_t)(((uint16_t)req[4] << 8) | req[5]);
        if (qty < 1u || qty > MB_MAX_WRITE_REGS ||
            req[6] != (uint8_t)(qty * 2u) ||
            req_len != (uint16_t)(9u + qty * 2u))
            return exception(resp, addr, fc, MB_EXC_ILLEGAL_VALUE, bcast);

        for (i = 0; i < qty; i++) {                 /* l??t 1: ki?m tra t?t c? */
            v  = (uint16_t)(((uint16_t)req[7u + 2u * i] << 8) | req[8u + 2u * i]);
            st = wr((uint16_t)(start + i), v, 0u);
            if (st != 0u) return exception(resp, addr, fc, st, bcast);
        }
        for (i = 0; i < qty; i++) {                 /* l??t 2: ghi th?t        */
            v = (uint16_t)(((uint16_t)req[7u + 2u * i] << 8) | req[8u + 2u * i]);
            (void)wr((uint16_t)(start + i), v, 1u);
        }
        if (bcast) return 0;
        for (n = 0; n < 6u; n++) resp[n] = req[n];  /* addr, fc, start, qty    */
        return finish(resp, 6u, bcast);

    default:
        return exception(resp, addr, fc, MB_EXC_ILLEGAL_FUNCTION, bcast);
    }
}