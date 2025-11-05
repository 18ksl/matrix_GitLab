#ifndef HPC_CONSTANTS_
#define HPC_CONSTANTS_

// Maximum xyz values of grid
#define ELBOW_POSITIONS 16U
#define SIZE_X 150
#define SIZE_Y 150
#define SIZE_Z 150
#define SAFETY_BUFFER 0.05 //m
#define BLASTER_RADIUS 8
#define BLASTER_LENGTH 500
#define BLASTER_PI_SEGMENTS 48 //24 for 15 degree segments, was 48
#define RAY_LEN BLASTER_LENGTH*BLASTER_RADIUS*BLASTER_PI_SEGMENTS 
#endif