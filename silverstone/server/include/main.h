#ifndef _MAIN_H_
#define _MAIN_H_

#include <stddef.h>
#include <stdio.h>
#include <malloc.h>
#include <memory.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <arpa/inet.h>
// #include <mpi.h>
// Include twice for clangd error checking.. makes no difference to cmake
#include <mpi/mpi.h>

// Default Buffer Size
#define BUFFER_SIZE 4096

// Network port to use
#define PORT 8080

#define FREE(arr) if(arr != NULL) { free(arr); arr=NULL; }

extern int main(int argc, char **argv);


#endif
