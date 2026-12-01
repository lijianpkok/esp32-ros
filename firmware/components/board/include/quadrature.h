#ifndef STAGE5M_QUADRATURE_H
#define STAGE5M_QUADRATURE_H

#include <stdint.h>

static inline int8_t stage5m_quadrature_delta(uint8_t previous, uint8_t current)
{
    const int8_t delta[16] = {0, -1, 1, 0, 1, 0, 0, -1,
                            -1, 0, 0, 1, 0, 1, -1, 0};
    return delta[((previous & 3u) << 2) | (current & 3u)];
}

#endif
