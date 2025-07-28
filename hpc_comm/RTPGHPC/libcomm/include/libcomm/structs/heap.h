/**
 * @file heap.h
 * @author Kieran Lachmansingh (optimized version)
 * @brief High-performance Min-Heap Implementation
 * @version 0.2
 * @date 2025-01-28
 * 
 * Taken from https://www.geeksforgeeks.org/heap-in-c/
 * 
 * @copyright Copyright (c) 2025
 * 
 */

#ifndef _HEAP_H_
#define _HEAP_H_

#include <stdlib.h>  // Include stdlib.h first for aligned_alloc
#include <malloc.h>
#include <memory.h>
#include <inttypes.h>
#include <main.h>

// Force inlining for critical functions
#if defined(__GNUC__) || defined(__clang__)
#define HEAP_FORCE_INLINE __attribute__((always_inline)) static inline
#else
#define HEAP_FORCE_INLINE static inline
#endif

// Growth factor for dynamic heap resizing
#define HEAP_GROWTH_FACTOR 1.5
// Prefetch distance for heap operations
#define HEAP_PREFETCH_DISTANCE 2

// Define our own aligned allocation function to avoid warnings
HEAP_FORCE_INLINE void* heap_aligned_alloc(size_t alignment, size_t size) {
    #if defined(_ISOC11_SOURCE) || (defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L)
        // C11 standard aligned_alloc
        return aligned_alloc(alignment, size);
    #elif defined(_POSIX_C_SOURCE) && _POSIX_C_SOURCE >= 200112L
        // POSIX posix_memalign
        void* ptr = NULL;
        if (posix_memalign(&ptr, alignment, size) != 0) {
            return NULL;
        }
        return ptr;
    #elif defined(_MSC_VER) || defined(__MINGW32__) || defined(__MINGW64__)
        // Windows _aligned_malloc
        return _aligned_malloc(size, alignment);
    #else
        // Fallback to regular malloc
        return malloc(size);
    #endif
}

// Define our own aligned free function
HEAP_FORCE_INLINE void heap_aligned_free(void* ptr) {
    #if defined(_MSC_VER) || defined(__MINGW32__) || defined(__MINGW64__)
        _aligned_free(ptr);
    #else
        free(ptr);
    #endif
}

typedef struct {
    uint32_t node;
    float f_score;
} heap_node_t;

typedef struct {
    heap_node_t *nodes;
    size_t capacity;
    size_t length;
} heap_t;

/**
 * @brief Create a new heap with no initial allocation
 *
 * @return Pointer to new heap
 */
HEAP_FORCE_INLINE heap_t *hheap_new(void) {
    heap_t *hp = (heap_t*) malloc(sizeof(heap_t));
    if(hp == NULL) return NULL;
    hp->length = 0;
    hp->capacity = 0; 
    hp->nodes = NULL;
    return hp;
}

/**
 * @brief Create a new heap with initial capacity
 *
 * @param capacity Initial capacity for the heap
 * @return Pointer to new heap
 */
HEAP_FORCE_INLINE heap_t *heap_new(size_t capacity) {
    heap_t *hp = (heap_t*) malloc(sizeof(heap_t));
    if(hp == NULL) return NULL;
    hp->length = 0;
    hp->capacity = capacity;
    
    // Align memory for better cache performance using our custom function
    hp->nodes = (heap_node_t*) heap_aligned_alloc(64, capacity * sizeof(heap_node_t));
    
    if(hp->nodes == NULL) {
        free(hp);
        return NULL;
    }
    return hp;
}

/**
 * @brief Swap two heap nodes (optimized)
 *
 * @param a First node
 * @param b Second node
 */
HEAP_FORCE_INLINE void swap_nodes(heap_node_t *a, heap_node_t *b) {
    heap_node_t temp = *a;
    *a = *b;
    *b = temp;
}

/**
 * @brief Grow heap capacity if needed
 *
 * @param heap Heap to resize
 * @return 1 if successful, 0 if failed
 */
HEAP_FORCE_INLINE int heap_ensure_capacity(heap_t *heap) {
    if (heap->length >= heap->capacity) {
        size_t new_capacity = heap->capacity == 0 ? 16 : 
                             (size_t)(heap->capacity * HEAP_GROWTH_FACTOR);
        
        heap_node_t *new_nodes = (heap_node_t*)heap_aligned_alloc(64, new_capacity * sizeof(heap_node_t));
        
        if (new_nodes == NULL) return 0;
        
        if (heap->nodes != NULL) {
            memcpy(new_nodes, heap->nodes, heap->length * sizeof(heap_node_t));
            heap_aligned_free(heap->nodes);
        }
        
        heap->nodes = new_nodes;
        heap->capacity = new_capacity;
    }
    return 1;
}

/**
 * @brief Heapify the heap (min-heap) - non-recursive version
 *
 * @param hp Heap Pointer
 * @param i Index of the element to heapify
 */
HEAP_FORCE_INLINE void heapify(heap_t *hp, size_t i) {
    size_t smallest;
    heap_node_t moving_node = hp->nodes[i];
    size_t current = i;
    
    while (1) {
        smallest = current;
        size_t left = 2 * current + 1;
        size_t right = 2 * current + 2;
        
        // Prefetch nodes for next iterations if possible
        if (left + HEAP_PREFETCH_DISTANCE < hp->length) {
            __builtin_prefetch(&hp->nodes[left + HEAP_PREFETCH_DISTANCE], 0, 0);
        }
        if (right + HEAP_PREFETCH_DISTANCE < hp->length) {
            __builtin_prefetch(&hp->nodes[right + HEAP_PREFETCH_DISTANCE], 0, 0);
        }
        
        // Find smallest among root, left child and right child
        if (left < hp->length && hp->nodes[left].f_score < moving_node.f_score) {
            smallest = left;
        }
        
        if (right < hp->length && hp->nodes[right].f_score < 
            (smallest == current ? moving_node.f_score : hp->nodes[smallest].f_score)) {
            smallest = right;
        }
        
        // If smallest is current, we're done
        if (smallest == current) {
            hp->nodes[current] = moving_node;
            break;
        }
        
        // Move the smallest child up
        hp->nodes[current] = hp->nodes[smallest];
        current = smallest;
    }
}

/**
 * @brief Insert a node into the heap (min-heap) with amortized memory allocation
 *
 * @param heap Heap Pointer
 * @param node Node to insert
 * @return 1 if successful, 0 if failed (out of memory)
 */
HEAP_FORCE_INLINE int heap_insert(heap_t *heap, heap_node_t node) {
    // Ensure we have capacity for the new node
    if (!heap_ensure_capacity(heap)) return 0;
    
    // Sift-up operation - optimized by tracking the moving node
    size_t current = heap->length;
    heap->length++;
    
    heap_node_t moving_node = node;
    
    // Bubble up - iterative instead of recursive
    while (current > 0) {
        size_t parent = (current - 1) / 2;
        
        // Prefetch the parent's parent for the next iteration
        if (parent > 0) {
            __builtin_prefetch(&heap->nodes[(parent - 1) / 2], 0, 0);
        }
        
        // If parent is smaller or equal, we've found the right place
        if (heap->nodes[parent].f_score <= moving_node.f_score) {
            break;
        }
        
        // Move parent down
        heap->nodes[current] = heap->nodes[parent];
        current = parent;
    }
    
    // Place the moving node in its final position
    heap->nodes[current] = moving_node;
    return 1;
}

/**
 * @brief Batch insert multiple nodes into the heap
 *
 * @param heap Heap Pointer
 * @param nodes Array of nodes to insert
 * @param count Number of nodes to insert
 * @return Number of nodes successfully inserted
 */
HEAP_FORCE_INLINE size_t heap_batch_insert(heap_t *heap, heap_node_t *nodes, size_t count) {
    // Make sure we have enough capacity
    size_t new_size = heap->length + count;
    if (new_size > heap->capacity) {
        size_t new_capacity = (size_t)(new_size * HEAP_GROWTH_FACTOR);
        
        heap_node_t *new_nodes = (heap_node_t*)heap_aligned_alloc(64, new_capacity * sizeof(heap_node_t));
        
        if (new_nodes == NULL) return 0;
        
        if (heap->nodes != NULL) {
            memcpy(new_nodes, heap->nodes, heap->length * sizeof(heap_node_t));
            heap_aligned_free(heap->nodes);
        }
        
        heap->nodes = new_nodes;
        heap->capacity = new_capacity;
    }
    
    // Add all the new nodes at the end
    memcpy(&heap->nodes[heap->length], nodes, count * sizeof(heap_node_t));
    heap->length += count;
    
    // Heapify the entire heap from the bottom up
    for (int i = (heap->length / 2) - 1; i >= 0; i--) {
        heapify(heap, i);
    }
    
    return count;
}

/**
 * @brief Pop a node from the heap - iterative version
 *
 * @param heap Heap Pointer
 * @returns The node with the lowest f_score
 */
HEAP_FORCE_INLINE uint32_t heap_pop(heap_t *heap) {
    if (heap->length == 0) {
        fprintf(stderr, "Heap is empty\n");
        #if !defined NO_MPI
        MPI_Abort(MPI_COMM_WORLD, 1);
        #endif
    }

    // Get the node with the lowest f_score
    uint32_t result = heap->nodes[0].node;
    
    // Special case: if this is the last element, just remove it
    if (heap->length == 1) {
        heap->length = 0;
        return result;
    }
    
    // Save the last node
    heap_node_t moving_node = heap->nodes[heap->length - 1];
    heap->length--;
    
    // Start sift-down from the root
    size_t current = 0;
    
    while (1) {
        size_t left_child = 2 * current + 1;
        size_t right_child = 2 * current + 2;
        size_t smallest_child;
        
        // If no children, we're done
        if (left_child >= heap->length) {
            break;
        }
        
        // Find the smaller child
        if (right_child >= heap->length || 
            heap->nodes[left_child].f_score < heap->nodes[right_child].f_score) {
            smallest_child = left_child;
        } else {
            smallest_child = right_child;
        }
        
        // Prefetch grandchildren for next iteration
        size_t left_grandchild = 2 * smallest_child + 1;
        if (left_grandchild < heap->length) {
            __builtin_prefetch(&heap->nodes[left_grandchild], 0, 0);
        }
        
        // If moving node is smaller than the smallest child, we're done
        if (moving_node.f_score <= heap->nodes[smallest_child].f_score) {
            break;
        }
        
        // Move smallest child up
        heap->nodes[current] = heap->nodes[smallest_child];
        current = smallest_child;
    }
    
    // Place the moving node in its final position
    heap->nodes[current] = moving_node;
    
    return result;
}

/**
 * @brief Pop a node from the heap - iterative version
 *
 * @param heap Heap Pointer
 * @returns The node with the lowest f_score
 */
HEAP_FORCE_INLINE heap_node_t heap_pop_dist(heap_t *heap) {
    if (heap->length == 0) {
        fprintf(stderr, "Heap is empty\n");
        #if !defined NO_MPI
        MPI_Abort(MPI_COMM_WORLD, 1);
        #endif
    }

    // Get the node with the lowest f_score
    heap_node_t result = heap->nodes[0];
    
    // Special case: if this is the last element, just remove it
    if (heap->length == 1) {
        heap->length = 0;
        return result;
    }
    
    // Save the last node
    heap_node_t moving_node = heap->nodes[heap->length - 1];
    heap->length--;
    
    // Start sift-down from the root
    size_t current = 0;
    
    while (1) {
        size_t left_child = 2 * current + 1;
        size_t right_child = 2 * current + 2;
        size_t smallest_child;
        
        // If no children, we're done
        if (left_child >= heap->length) {
            break;
        }
        
        // Find the smaller child
        if (right_child >= heap->length || 
            heap->nodes[left_child].f_score < heap->nodes[right_child].f_score) {
            smallest_child = left_child;
        } else {
            smallest_child = right_child;
        }
        
        // Prefetch grandchildren for next iteration
        size_t left_grandchild = 2 * smallest_child + 1;
        if (left_grandchild < heap->length) {
            __builtin_prefetch(&heap->nodes[left_grandchild], 0, 0);
        }
        
        // If moving node is smaller than the smallest child, we're done
        if (moving_node.f_score <= heap->nodes[smallest_child].f_score) {
            break;
        }
        
        // Move smallest child up
        heap->nodes[current] = heap->nodes[smallest_child];
        current = smallest_child;
    }
    
    // Place the moving node in its final position
    heap->nodes[current] = moving_node;
    
    return result;
}

/**
 * @brief Pop multiple nodes from the heap efficiently
 *
 * @param heap Heap pointer
 * @param out_nodes Array to store popped nodes
 * @param count Number of nodes to pop
 * @return Actual number of nodes popped
 */
HEAP_FORCE_INLINE size_t heap_batch_pop(heap_t *heap, uint32_t *out_nodes, size_t count) {
    size_t popped = 0;
    
    // Don't try to pop more than we have
    count = (count < heap->length) ? count : heap->length;
    
    for (size_t i = 0; i < count; i++) {
        out_nodes[i] = heap_pop(heap);
        popped++;
    }
    
    return popped;
}

/**
 * @brief Free the heap
 *
 * @param heap Heap to free
 */
HEAP_FORCE_INLINE void heap_free(heap_t *heap) {
    if (heap == NULL) return;
    if (heap->nodes != NULL) {
        heap_aligned_free(heap->nodes);
        heap->nodes = NULL;
    }
    heap->length = 0;
    heap->capacity = 0;
    free(heap);
}

/**
 * @brief Clear the heap without deallocating memory
 *
 * @param heap Heap to clear
 */
HEAP_FORCE_INLINE void heap_clear(heap_t *heap) {
    heap->length = 0;
}

/**
 * @brief Shrink heap capacity to fit current size plus some margin
 *
 * @param heap Heap to shrink
 * @param extra_capacity Additional capacity to keep beyond current length
 * @return 1 if successful, 0 if failed
 */
HEAP_FORCE_INLINE int heap_shrink_to_fit(heap_t *heap, size_t extra_capacity) {
    if (heap == NULL || heap->nodes == NULL) return 0;
    
    size_t new_capacity = heap->length + extra_capacity;
    if (new_capacity >= heap->capacity) return 1; // No need to shrink
    
    heap_node_t *new_nodes = (heap_node_t*)heap_aligned_alloc(64, new_capacity * sizeof(heap_node_t));
    
    if (new_nodes == NULL) return 0;
    
    memcpy(new_nodes, heap->nodes, heap->length * sizeof(heap_node_t));
    heap_aligned_free(heap->nodes);
    
    heap->nodes = new_nodes;
    heap->capacity = new_capacity;
    return 1;
}

#endif // _HEAP_H_
