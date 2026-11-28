/* libFuzzer target: arbitrary byte streams into the streaming decoder and typed decoders.
 * Build: cmake -DRSO_FUZZ=ON with Clang; run: rso_fuzz_decoder -max_total_time=60 corpus/ */
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "rso_proto/messages.h"
#include "rso_proto/wire.h"

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
    rso_decoder_t d;
    rso_decoder_init(&d);
    for (size_t i = 0; i < size; ++i) {
        rso_packet_t p;
        if (rso_decoder_feed(&d, data[i], &p) == RSO_DEC_PACKET) {
            if (p.len > RSO_MAX_PAYLOAD || p.version != RSO_PROTO_VERSION) {
                abort();
            }
            rso_msg_telemetry_t t;
            rso_msg_wheel_cmd_t w;
            rso_msg_hello_ack_t h;
            (void)rso_msg_telemetry_decode(&p, &t);
            (void)rso_msg_wheel_cmd_decode(&p, &w);
            (void)rso_msg_hello_ack_decode(&p, &h);
            uint8_t frame[RSO_MAX_FRAME];
            if (rso_frame_encode(&p, frame, sizeof frame) == 0u) {
                abort(); /* every accepted packet must be re-encodable */
            }
        }
        if (d.len > sizeof d.buf) {
            abort();
        }
    }
    return 0;
}
