/*=============================================================================
 *  modbus_core.h - Lõi Modbus RTU slave, KHÔNG ph? thu?c ph?n c?ng
 *
 *  Dùng chung cho firmware dsPIC (XC16) và b? ki?m th? trên máy tính (gcc).
 *  H? tr?: 0x03 Read Holding, 0x04 Read Input, 0x06 Write Single,
 *          0x10 Write Multiple. ??a ch? 0 = broadcast (ghi, không tr? l?i).
 *===========================================================================*/
#ifndef MODBUS_CORE_H
#define MODBUS_CORE_H

#include <stdint.h>

#define MB_MAX_FRAME        72u     /* ?? cho ??c 32 thanh ghi: 3 + 64 + 2   */
#define MB_MAX_READ_REGS    32u
#define MB_MAX_WRITE_REGS   16u

/* Mã ngo?i l? Modbus */
#define MB_EXC_ILLEGAL_FUNCTION   1u
#define MB_EXC_ILLEGAL_ADDRESS    2u
#define MB_EXC_ILLEGAL_VALUE      3u
#define MB_EXC_DEVICE_FAILURE     4u    /* dùng cho "ghi b? khóa"             */

/* ??c 1 thanh ghi. Tr? 0 n?u thành công, khác 0 n?u ??a ch? không h?p l?.    */
typedef uint8_t (*mb_read_fn)(uint16_t addr, uint16_t *value);

/* Ghi 1 thanh ghi. commit = 0: ch? ki?m tra; commit = 1: ghi th?t.
 * Tr? 0 = OK; khác 0 = mã ngo?i l? s? g?i v? (th??ng 2, 3 ho?c 4).           */
typedef uint8_t (*mb_write_fn)(uint16_t addr, uint16_t value, uint8_t commit);

uint16_t mb_crc16(const uint8_t *buf, uint16_t len);

/* X? lý 1 khung yêu c?u. Tr? v? ?? dài khung tr? l?i (?ã g?m CRC), ho?c 0 n?u
 * không ph?i g?i gì (sai ??a ch?, sai CRC, khung quá ng?n, broadcast).        */
uint16_t mb_process(uint8_t slave_addr,
                    const uint8_t *req, uint16_t req_len,
                    uint8_t *resp, uint16_t resp_max,
                    mb_read_fn rd, mb_write_fn wr);

#endif /* MODBUS_CORE_H */