#include "vofa_udp_bridge.h"
#ifdef _WIN32
#include <winsock2.h>
typedef SOCKET bridge_socket_t;
#define BRIDGE_INVALID INVALID_SOCKET
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int bridge_socket_t;
#define BRIDGE_INVALID (-1)
#endif

static bridge_socket_t bridge_socket = BRIDGE_INVALID;
static struct sockaddr_in wave_address;

void udp_close(void)
{
    if (bridge_socket != BRIDGE_INVALID) {
#ifdef _WIN32
        closesocket(bridge_socket);
#else
        close(bridge_socket);
#endif
        bridge_socket = BRIDGE_INVALID;
    }
#ifdef _WIN32
    WSACleanup();
#endif
}

bool udp_open(void)
{
    struct sockaddr_in local = {0};
#ifdef _WIN32
    WSADATA data;
    u_long nonblocking = 1UL;
    if (WSAStartup(MAKEWORD(2, 2), &data) != 0) {
        return false;
    }
#endif
    bridge_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    local.sin_port = htons(1348);
    if (bridge_socket == BRIDGE_INVALID ||
        bind(bridge_socket, (struct sockaddr *)&local, sizeof(local)) != 0) {
        udp_close();
        return false;
    }
#ifdef _WIN32
    if (ioctlsocket(bridge_socket, FIONBIO, &nonblocking) != 0) {
#else
    if (fcntl(bridge_socket, F_SETFL, O_NONBLOCK) == -1) {
#endif
        udp_close();
        return false;
    }
    wave_address = local;
    wave_address.sin_port = htons(1347);
    return true;
}

bool udp_send_wave(const uint8_t *bytes, size_t length)
{
    return sendto(bridge_socket, (const char *)bytes, (int)length, 0,
                  (struct sockaddr *)&wave_address, sizeof(wave_address))
           == (int)length;
}

int udp_receive(uint8_t bytes[UDP_MAX_COMMAND + 1U])
{
    const int count = (int)recvfrom(bridge_socket, (char *)bytes,
                                    UDP_MAX_COMMAND + 1U, 0, NULL, NULL);
    if (count < 0) {
#ifdef _WIN32
        const int error = WSAGetLastError();
        if (error == WSAEMSGSIZE) {
            return -1;
        }
        /* 对方未开 1347 时 Windows 可能回报上一帧 ICMP 端口不可达。 */
        if (error == WSAEWOULDBLOCK || error == WSAECONNRESET) {
#else
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
#endif
            return 0;
        }
        return -2;
    }
    if (count == 0 || count > (int)UDP_MAX_COMMAND) {
        return -1;
    }
    return count;
}
