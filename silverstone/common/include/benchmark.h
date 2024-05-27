/**
 * @file benchmark.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief inline functions to help benchmark the system
 * @version 0.1
 * @date 2024-05-25
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _BENCHMARK_H
#define _BENCHMARK_H

#include <time.h>
#include <sys/time.h>
#include <inttypes.h>

/**
 * @brief Get the UTC time in ns
 *
 * @returns The UTC time in ms
 */
static inline uint64_t UTCTimeMS(void){
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000 + (uint64_t)tv.tv_usec / 1000;
}

/**
 * @brief Get the UTC time in ns
 *
 * @returns The lower 64 bits of the utc time in ns
 */
static inline uint64_t UTCTimeNS(void){
    struct timeval tv;
    gettimeofday(&tv, NULL);
    uint64_t seconds = (uint64_t)tv.tv_sec * 1000000000;
    uint64_t usec = (uint64_t)tv.tv_usec;
    return seconds + usec;

}

static inline uint64_t benchmark(uint64_t time_start, uint64_t time_end){
    return time_end - time_start;
}

#endif
