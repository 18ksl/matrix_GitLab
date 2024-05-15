/**
 * @file packer.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Pack Structs into byte arrays
 * @version 0.1
 * @date 2024-05-15
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#include <stddef.h>
#include "grid.h"
#include "csr.h"

typedef struct {
    int *arr;
    size_t len;
} data_t;

// Pack an array of 0s and 1s into integers
void packArray(const int* input, int* output, int size) {
    int i, j;
    for (i = 0, j = 0; i < size; i += 32, j++) {
        int k;
        output[j] = 0;
        for (k = 0; k < 32 && i + k < size; k++) {
            output[j] |= input[i + k] << k;
        }
    }
}

// Unpack integers into an array of 0s and 1s
void unpackArray(const int* input, int* output, int size) {
    int i, j;
    for (i = 0, j = 0; i < size; i += 32, j++) {
        int k;
        for (k = 0; k < 32 && i + k < size; k++) {
            output[i + k] = (input[j] >> k) & 1;
        }
    }
}
