#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include "libcomm/structs/heap.h"

// void print_heap(heap_t* hp) {
//     printf("Heap (length=%zu, capacity=%zu): ", hp->length, hp->capacity);
//     for(size_t i = 0; i < hp->length; i++) {
//         printf("%u ", hp->data[i]);
//     }
//     printf("\n");
// }

// // Verify heap property (for min heap)
// void verify_heap_property(heap_t* hp) {
//     for(size_t i = 0; i < hp->length; i++) {
//         size_t left = 2 * i + 1;
//         size_t right = 2 * i + 2;
        
//         if(left < hp->length) {
//             assert(hp->data[i] <= hp->data[left]);
//         }
//         if(right < hp->length) {
//             assert(hp->data[i] <= hp->data[right]);
//         }
//     }
// }

// int main() {
//     // Test heap swap functionality
//     heap_t* h1 = heap_new(5);
//     heap_t* h2 = heap_new(5);
//     assert(h1 != NULL && h2 != NULL);
//     printf("Initialized heaps\n");

//     // Test insertion pattern similar to solver.c
//     uint32_t vertices[] = {100, 150, 75, 200, 50, 125, 175};
//     int n_vertices = sizeof(vertices) / sizeof(vertices[0]);

//     printf("Testing solver-like behavior:\n");
    
//     // Insert into h1 (simulating initial vertex)
//     printf("\nInitial insertion into h1:\n");
//     heap_insert(h1, vertices[0]);
//     print_heap(h1);
//     verify_heap_property(h1);

//     // Simulate solver's main loop
//     for(int iter = 1; iter < n_vertices; iter++) {
//         printf("\nIteration %d:\n", iter);
        
//         // Process vertices in h1
//         printf("Processing h1:\n");
//         while(h1->length > 0) {
//             uint32_t node;
//             heap_pop(h1, &node);
//             printf("Popped %u from h1\n", node);
            
//             // Simulate finding neighbors by adding next vertex to h2
//             heap_insert(h2, vertices[iter]);
//             printf("Added neighbor %u to h2\n", vertices[iter]);
//             print_heap(h2);
//             verify_heap_property(h2);
//         }

//         // Swap heaps (like in solver.c)
//         printf("Swapping heaps:\n");
//         heap_t* tmp = h1;
//         h1 = h2;
//         h2 = tmp;
//         print_heap(h1);
//         print_heap(h2);
//         verify_heap_property(h1);
//         verify_heap_property(h2);
//     }

//     // Final cleanup
//     printf("\nFinal heap states:\n");
//     print_heap(h1);
//     print_heap(h2);

//     // Test empty heap behavior
//     uint32_t extracted;
//     while(heap_pop(h1, &extracted)) {
//         printf("Extracted from h1: %u\n", extracted);
//         verify_heap_property(h1);
//     }
//     while(heap_pop(h2, &extracted)) {
//         printf("Extracted from h2: %u\n", extracted);
//         verify_heap_property(h2);
//     }

//     // Cleanup
//     heap_free(h1);
//     heap_free(h2);
//     printf("All tests passed!\n");
//     return 0;
// }