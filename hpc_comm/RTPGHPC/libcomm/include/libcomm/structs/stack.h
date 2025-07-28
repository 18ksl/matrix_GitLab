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

#include "main.h"
#include <malloc.h>
#include <memory.h>
#include <memory.h>
#include <inttypes.h>

typedef struct {
    uint32_t *data;
    size_t capacity;
    size_t length;
} stack_t;


/**
 * @brief Create a new stack
 *
 * @param sp Stack Pointer
 */
static inline stack_t *stack_new(void){
    stack_t *sp = malloc(sizeof(stack_t));
    if(sp == NULL) {
        #if !defined NO_MPI
        MPI_Abort(MPI_COMM_WORLD, -1);
        #endif
    }
    sp->length = 0;
    sp->capacity = 0; 
    sp->data = NULL;
    return sp;
}

static inline stack_t *sstack_new(size_t n_elements){
    stack_t *sp = malloc(sizeof(stack_t));
    sp->length = 0;
    sp->capacity = n_elements;
    sp->data = malloc(n_elements*sizeof(uint32_t));
    return sp;
}

/**
 * @brief Free a Stack Object
 *
 * @param sp Stack Pointer
 */
static inline void stack_free(stack_t *sp){
    if(sp == NULL) return;
    if(sp->data != NULL){
        free(sp->data);
        sp->length = 0;
        sp->capacity = 0; 
        sp->data = NULL;
    }
    free(sp);
}

/**
 * @brief Push an integer to the stack
 *
 * @param sp Stack Pointer
 * @param data_in 
 */
static inline void stack_push(stack_t *sp, uint32_t data_in){
    if(sp->capacity == 0){
        sp->capacity = 0xF;
        sp->data = (uint32_t*) malloc(sp->capacity*sizeof(uint32_t));
        memset(sp->data, 0, sp->capacity*sizeof(int));
    }
    if(sp->length == (sp->capacity-1)){
        sp->capacity *= 2;
        sp->data = (uint32_t*) realloc(sp->data, sp->capacity*sizeof(uint32_t));
    }
    sp->data[sp->length++] = data_in;
}

/**
 * @brief Push an integer to the stack (do not reallocate the stack)
 *
 * @param sp Stack Pointer
 * @param data_in 
 * @retuns the number of elements pushed to the stack
 */
static inline int sstack_push(stack_t *sp, uint32_t data_in){
    if(sp->length == sp->capacity-1){
        return 0;
    }
    sp->data[sp->length++] = data_in;
    return 1;
}

/**
 * @brief Pop an integer from the stack
 *
 * @param sp Stack Pointer
 * @param data_out 
 * @returns 0 if the stack is empty, 1 else
 */
static inline int stack_pop(stack_t *sp, uint32_t *data_out){
    if(sp->length == 0) return 0;
    if(sp->length == (sp->capacity/4)){
        sp->capacity /= 2;
        sp->data = (uint32_t*) realloc(sp->data, sp->capacity*sizeof(uint32_t));
    }
    *data_out = sp->data[--sp->length];
    return 1;
}

/**
 * @brief Pop an integer from the stack (do not reallocate the stack)
 *
 * @param sp Stack Pointer
 * @param data_out 
 * @returns 0 if the stack is empty, 1 else
 */

static inline int sstack_pop(stack_t *sp, uint32_t *data_out){
    if(sp->length == 0) return 0;
    *data_out = sp->data[--sp->length];
    return 1;
}


static inline void stack_clear(stack_t *sp){
    sp->length = 0;
    memset(sp->data, 0, sp->capacity * sizeof(uint32_t));
}


#endif
