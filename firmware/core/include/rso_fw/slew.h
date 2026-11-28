/* Rate (slew) limiter: the output approaches the target by at most max_rate * dt per step. */
#ifndef RSO_FW_SLEW_H
#define RSO_FW_SLEW_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float value;
    float max_rate; /* units per second, > 0 */
} rso_slew_t;

bool rso_slew_init(rso_slew_t *s, float max_rate, float initial);
void rso_slew_reset(rso_slew_t *s, float value);
/* Non-finite target or invalid dt leaves the value unchanged. */
float rso_slew_step(rso_slew_t *s, float target, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* RSO_FW_SLEW_H */
