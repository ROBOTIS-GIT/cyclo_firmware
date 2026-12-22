/**
 * service_sock.h - DYNAMIXEL Protocol 2.0 control-table service over UDP.
 *
 * Listens on W5300 socket SERVICE_SOCK / UDP port SERVICE_PORT. Each UDP
 * datagram is treated as one raw DYNAMIXEL Protocol 2.0 transaction against
 * the DYNAMIXEL Hub control table. Replies are sent back to the datagram source.
 */
#ifndef ETHERNET_SERVICE_SOCK_H_
#define ETHERNET_SERVICE_SOCK_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SERVICE_SOCK
#define SERVICE_SOCK              7u
#endif

#ifndef SERVICE_PORT
#define SERVICE_PORT              5008u
#endif

#ifndef SERVICE_MAX_PKTS_PER_RUN
#define SERVICE_MAX_PKTS_PER_RUN  1u
#endif

#define SERVICE_SOCK_PROFILE_BASE_ADDR 800u
#define SERVICE_SOCK_PROFILE_SIZE      32u
#define SERVICE_SOCK_PROFILE_VERSION   1u

void ServiceSock_Init(void);
void ServiceSock_Process(void);
uint8_t ServiceSock_ProfileRead(uint16_t address, uint8_t *data,
                                uint16_t length);
void ServiceSock_ProfileReset(void);

#ifdef __cplusplus
}
#endif

#endif /* ETHERNET_SERVICE_SOCK_H_ */
