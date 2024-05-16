
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>


#define PORT 8080

// Defined in tcp.c
void tcp_server(void);
void tcp_client(void);


