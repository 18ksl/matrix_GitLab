#ifndef _MAIN_H_
#define _MAIN_H_

#include <stddef.h>
#include <malloc.h>
#include <memory.h>
// #include <mpi/mpi.h>

#define BENCHMARK(timestamp) timestamp = (1000.00*(double)(clock() - timestamp)/CLOCKS_PER_SEC)

#define FREE(arr) if(arr != NULL) { free(arr); arr=NULL;}

extern int main(int argc, char **argv);

extern int test(int argc, char **argv);

#endif
