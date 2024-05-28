/**
 * @file definitions.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Common definitions and macros
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#ifndef _DEFINITIONS_H_
#define _DEFINITIONS_H_

// Default Buffer Size
#define BUFFER_SIZE 4096

// Macro to free a dynamic array
#define FREE(arr) if(arr != NULL) { free(arr); arr=NULL; }

// Network port to use
#define PORT 8080

#endif
