#include "rso_proto/cobs.h"

size_t rso_cobs_encode(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
    if ((in == NULL && len > 0u) || out == NULL || cap < RSO_COBS_MAX_ENCODED(len)) {
        return 0u;
    }
    size_t code_idx = 0u; /* position of the pending code byte */
    size_t o = 1u;
    uint8_t code = 1u;
    for (size_t i = 0; i < len; ++i) {
        if (in[i] == 0u) {
            out[code_idx] = code;
            code_idx = o++;
            code = 1u;
            continue;
        }
        out[o++] = in[i];
        code++;
        if (code == 0xFFu) { /* full 254-byte block: emit code, start a new block */
            out[code_idx] = code;
            code_idx = o++;
            code = 1u;
        }
    }
    out[code_idx] = code;
    return o;
}

bool rso_cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t cap, size_t *out_len)
{
    if (in == NULL || out == NULL || out_len == NULL) {
        return false;
    }
    size_t i = 0u;
    size_t o = 0u;
    while (i < len) {
        const uint8_t code = in[i++];
        if (code == 0u) {
            return false;
        }
        const size_t run = (size_t)code - 1u;
        if (run > len - i) {
            return false; /* code points past the end of the input */
        }
        for (size_t k = 0; k < run; ++k) {
            if (in[i] == 0u || o >= cap) {
                return false;
            }
            out[o++] = in[i++];
        }
        /* A zero follows every block except a full (0xFF) block and the final block. */
        if (code != 0xFFu && i < len) {
            if (o >= cap) {
                return false;
            }
            out[o++] = 0u;
        }
    }
    *out_len = o;
    return true;
}
