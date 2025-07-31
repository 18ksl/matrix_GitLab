#ifndef HPC_CONSTANTS_
#define HPC_CONSTANTS_

// Maximum xyz values of grid

#define SIZE_X 100
#define SIZE_Y 100
#define SIZE_Z 100
#define SAFETY_BUFFER 0.05 //m
#define BLASTER_RADIUS 10
#define BLASTER_LENGTH 500
#define BLASTER_PI_SEGMENTS 48 //24 for 15 degree segments
#define RAY_LEN BLASTER_LENGTH*BLASTER_RADIUS*BLASTER_PI_SEGMENTS 
#endif