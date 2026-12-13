#ifndef STAGE5M_TCP_TX_H
#define STAGE5M_TCP_TX_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* One server task owns this bounded FIFO. Never enqueue a fraction of a line
 * or discard the tail of a line already sent. A full FIFO skips optional new
 * reports; it does not stop command reception or the independent watchdog. */
#define STAGE5M_TX_CAPACITY 8192
typedef struct {
    char data[STAGE5M_TX_CAPACITY];
    size_t begin, end;
} stage5m_tcp_tx_t;

static inline bool stage5m_tx_enqueue(stage5m_tcp_tx_t *tx, const char *line, size_t length)
{
    if (!length || line[length - 1] != '\n' || length > sizeof(tx->data) - (tx->end - tx->begin))
        return false;
    if (length > sizeof(tx->data) - tx->end) {
        memmove(tx->data, tx->data + tx->begin, tx->end - tx->begin);
        tx->end -= tx->begin;
        tx->begin = 0;
    }
    memcpy(tx->data + tx->end, line, length);
    tx->end += length;
    return true;
}

#ifndef STAGE5M_TX_SEND
#define STAGE5M_TX_SEND send
#endif

/* 0: sent/temporarily blocked, -1: peer failure. One nonblocking call per
 * iteration keeps receiving STOP/heartbeats even while the peer cannot read. */
static inline int stage5m_tx_flush(stage5m_tcp_tx_t *tx, int socket_fd)
{
    if (tx->begin == tx->end) return 0;
    int n = STAGE5M_TX_SEND(socket_fd, tx->data + tx->begin, tx->end - tx->begin, 0);
    if (n < 0) return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
    if (n == 0) return -1;
    tx->begin += (size_t)n;
    if (tx->begin == tx->end) tx->begin = tx->end = 0;
    return 0;
}

#endif
