/**
 * @file LUT_gen.cpp
 * @author Kieran Lachmansingh
 * @brief Sample program to perform inverse kinematics of Franka Emika Panda given a wrist angle
 * @version 0.1
 * @date 2024-06-17
 *
 * @copyright Copyright (c) 2024
 *
 */

#include "lut_gen_cpp/LUT_gen.h"

// #define SINGLE 1

using namespace std;
using namespace Eigen;

int main(int argc, char *argv[])
{
	// Create panda object
	PandaKinematics panda;

	// Vector of Vectors to return store all possible joint combinations from the ikin
#ifdef SINGLE
	VecXd qout;
#endif

#ifndef SINGLE
	std::vector<VecXd> qout;
#endif

	// 6D vector to hold end effector x,y,z and axis angle representation
	Vec6d pose;

	// Set desired angle to search
	double a = atof(argv[1]); // [rad]
	// Set desired pose of EE
	pose << .3, .0, .3, .0, .0, 3.1416; // x,y,z: [m] | x,y,z [rad]

	// Set printing format to display results to screen
	Eigen::IOFormat format(-1, 0, " ", "\n", "  ");

	// Create time variable to store start time
	std::chrono::high_resolution_clock::time_point start;
	Duration duration;

#ifdef SINGLE
	// ----------------- SECTION USED FOR DEBUGGING PURPOSES ----------------- //
	// Single Joint Calculation

	start = std::chrono::high_resolution_clock::now();
	qout = panda.xToQ(pose, a);
	duration = std::chrono::high_resolution_clock::now() - start;
	std::cout << "  Time: " << duration.count() << "sec" << std::endl;
	std::cout << "  Solution:" << std::endl;
	std::cout << qout.format(format) << std::endl;

	// --------------- END SECTION USED FOR DEBUGGING PURPOSES --------------- //
#endif

#ifndef SINGLE
	// ----------------- All Joint Calculation ----------------- //
	start = std::chrono::high_resolution_clock::now();			  // Get start time
	qout = panda.xToAllQ(pose, a);								  // Compute ikin.
	duration = std::chrono::high_resolution_clock::now() - start; // Calculate duration of function
	std::cout << "  Time: " << duration.count() << "sec" << std::endl;
	std::cout << "  Solution:" << std::endl;
	for (VecXd q : qout)
	{
		// q *= 180.0 / 3.1416;
		std::cout << q.format(format) << std::endl;
	}
#endif
}