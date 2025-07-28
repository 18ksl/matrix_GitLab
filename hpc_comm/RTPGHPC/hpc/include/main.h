/**
 * @file main.h
 * @author Kieran Lachmansingh
 * @author Jacob Chisholm
 * @brief Main header file
 * @version 3.0
 * @date 2025-05-01
 * 
 * @copyright Copyright (c) 2025
 */

#ifndef _MAIN_H_
#define _MAIN_H_

// DO NOT COMPILE MPI WITH CPP OPTIONS
#define OMPI_SKIP_MPICXX

// Common includes
#if !defined(__cplusplus) && !defined(NO_MPI)
#if __has_include(<mpi.h>)
    #include <mpi.h>
#elif __has_include(<mpi/mpi.h>)
    #include <mpi/mpi.h>
#else
    #error "MPI header not found"
#endif

#include "aml.h"
#endif
#include <assert.h>
#include <malloc.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include "libcomm/defs/definitions.h"

#define START 0
#define TARGET 1

// // //#define DEBUG 1

// define to use trig lookup table
// #define TRIG_LUT

// define to include benchmark print statements
#define BENCH

extern int main(int argc, char **argv);

// log_2(n_procs)
extern int lgsize;
#if !defined(__cplusplus) && !defined(NO_MPI)
extern MPI_Comm comm, comm_intra;
#endif
// Returns id of owning MPI process
#define VERTEX_OWNER(v) (int)((v) & ((1 << lgsize)-1))
// Returns ID of vertex local to owning process
#define VERTEX_LOCAL(v) ((v) >> (lgsize))
// Returns Global ID of vertex using id of calling process
#define VERTEX_GLOBAL(v) ((uint32_t)(v<<lgsize) + (uint32_t)proc_id)
// Returns the number of elements in a global size belonging to the calling process
#define PROCESS_SIZE(global_size) ((size_t)VERTEX_LOCAL(global_size + n_procs - 1 - proc_id))

#define ulong_bits 64
#define ulong_mask &63
#define ulong_shift >>6
// Macro to set a bit to 1 in an array at the position corresponding to the local vertex index
#define SET_BIT(arr, v) do {arr[VERTEX_LOCAL((v)) ulong_shift] |= (1UL << (VERTEX_LOCAL((v)) ulong_mask));} while (0)

// Macro to set a bit to 1 in an array at the position corresponding to the given index
#define SET_BITLOC(arr, v) do {arr[(v) ulong_shift] |= (1ULL << ((v) ulong_mask));} while (0)

// Macro to set a bit to 0 in an array at the position corresponding to the local vertex index
#define RESET_BIT(arr,v) do {arr[VERTEX_LOCAL((v)) ulong_shift] &= ~(1UL << (VERTEX_LOCAL((v)) ulong_mask));} while (0)

// Macro to test if a bit is set to 1 in an array at the position corresponding to the local vertex index
#define TEST_BIT(arr, v) ((arr[VERTEX_LOCAL((v)) ulong_shift] & (1UL << (VERTEX_LOCAL((v)) ulong_mask))) != 0)

// Macro to test if a bit is set to 1 in an array at the position corresponding to the given index
#define TEST_BITLOC(arr, v) ((arr[(v) ulong_shift] & (1ULL << ((v) ulong_mask))) != 0)

// Macro to test if both checked and invalids are set for a given vertex
// NOTE: This tests if both bits are one
#define TEST_TWO_ARRAYS(arr1, arr2, v) ({ \
    size_t _local = VERTEX_LOCAL((v)); \
    size_t _idx = _local >> 6; \
    size_t _bit = _local & 63; \
    ((arr1[_idx] & arr2[_idx] & (1UL << _bit)) != 0); \
})

#endif
