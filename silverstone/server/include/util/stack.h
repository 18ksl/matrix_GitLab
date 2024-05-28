/**
 * @file stack.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Simple stack implementation for integers
 * @version 0.1
 * @date 2023-09-10
 * 
 * @copyright Copyright (c) 2023
 * 
 */
#ifndef _STACK_H_
#define _STACK_H_

#include <malloc.h>
#include <memory.h>

typedef struct {
    int *data;
    size_t capacity;
    size_t length;
} stack_t;


/**
 * @brief Create a new stack
 *
 * @param sp Stack Pointer
 */
static inline void stack_new(stack_t *sp){
    sp->length = 0;
    sp->capacity = 0; 
    sp->data = NULL;
}

/**
 * @brief Free a Stack Object
 *
 * @param sp Stack Pointer
 */
static inline void stack_free(stack_t *sp){
    if(sp->data != NULL){
        free(sp->data);
        sp->length = 0;
        sp->capacity = 0; 
        sp->data = NULL;
    }
}

/**
 * @brief Push an integer to the stack
 *
 * @param sp Stack Pointer
 * @param data_in 
 */
static inline void stack_push(stack_t *sp, int data_in){
    if(sp->capacity == 0){
        sp->capacity = 0xF;
        sp->data = (int*) malloc(sp->capacity*sizeof(int));
        memset(sp->data, 0, sp->capacity*sizeof(int));
    }
    if(sp->length == (sp->capacity-1)){
        sp->capacity *= 2;
        sp->data = (int*) realloc(sp->data, sp->capacity*sizeof(int));
    }
    sp->data[sp->length++] = data_in;
}

/**
 * @brief Pop an integer from the stack
 *
 * @param sp Stack Pointer
 * @param data_out 
 * @returns 0 if the stack is empty, 1 else
 */
static inline int stack_pop(stack_t *sp, int *data_out){
    if(sp->length == 0) return 0;
    if(sp->length == (sp->capacity/4)){
        sp->capacity /= 2;
        sp->data = (int*) realloc(sp->data, sp->capacity*sizeof(int));
    }
    *data_out = sp->data[--sp->length];
    return 1;
}


#endif
