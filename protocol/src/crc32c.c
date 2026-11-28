#include "rso_proto/crc32c.h"

/* Nibble-wise table (16 entries, 64 bytes): small enough for any MCU, ~2x faster than bitwise. */
static const uint32_t kNibble[16] = {
    0x00000000u, 0x105EC76Fu, 0x20BD8EDEu, 0x30E349B1u, 0x417B1DBCu, 0x5125DAD3u,
    0x61C69362u, 0x7198540Du, 0x82F63B78u, 0x92A8FC17u, 0xA24BB5A6u, 0xB21572C9u,
    0xC38D26C4u, 0xD3D3E1ABu, 0xE330A81Au, 0xF36E6F75u,
};

uint32_t rso_crc32c(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    if (data == NULL) {
        return crc ^ 0xFFFFFFFFu;
    }
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        crc = (crc >> 4) ^ kNibble[crc & 0x0Fu];
        crc = (crc >> 4) ^ kNibble[crc & 0x0Fu];
    }
    return crc ^ 0xFFFFFFFFu;
}
