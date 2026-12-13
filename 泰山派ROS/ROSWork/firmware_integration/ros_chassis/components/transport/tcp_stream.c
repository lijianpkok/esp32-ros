#include "car_system.h"
int stream_open_server(uint16_t port)
{
    int server = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (server < 0) return -1;
    int reuse = 1;
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_port = htons(port),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(server, (struct sockaddr *)&address, sizeof(address)) != 0 ||
        listen(server, 1) != 0 || fcntl(server, F_SETFL, O_NONBLOCK) < 0) {
        close(server);
        return -1;
    }
    return server;
}

bool send_all(int client, const uint8_t *data, size_t length)
{
    size_t offset = 0;
    TickType_t start = xTaskGetTickCount();
    while (offset < length) {
        if ((TickType_t)(xTaskGetTickCount() - start) > pdMS_TO_TICKS(2000)) return false;
        int sent = send(client, data + offset, length - offset, 0);
        if (sent < 0 && errno == EINTR) continue;
        if (sent <= 0) return false;
        offset += (size_t)sent;
    }
    return true;
}

