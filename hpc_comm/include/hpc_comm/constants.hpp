#ifndef HPC_CONSTANTS_
#define HPC_CONSTANTS_

// Maximum xyz values of grid

#define SIZE_X 150
#define SIZE_Y 150
#define SIZE_Z 150
#define SAFETY_BUFFER 0.05 //m
#define BLASTER_RADIUS 7
#define BLASTER_LENGTH 800
#define BLASTER_PI_SEGMENTS 48 //24 for 15 degree segments
#define RAY_LEN BLASTER_LENGTH*BLASTER_RADIUS*BLASTER_PI_SEGMENTS 
#endif