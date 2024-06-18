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

using namespace std;
using namespace Eigen;

int main(int argc, char *argv[])
{
	// Create panda object
	PandaKinematics panda;

	// 6D vector to hold end effector x,y,z and axis angle representation
	std::vector<VecXd> qoutall;
	VecXd qout;
	Vec6d pose;
	double a = -1.0;
	pose << .6, .0, .6, 3.1416, .0, .0;

	Eigen::IOFormat format(-1, 0, " ", "\n", "  ");
	std::chrono::high_resolution_clock::time_point start;
	Duration duration;

	// for (double angle : angles)

	// Single Joint Calculation
	start = std::chrono::high_resolution_clock::now();
	qout = panda.xToQ(pose, a);
	duration = std::chrono::high_resolution_clock::now() - start;
	std::cout << "  Time: " << duration.count() << "sec" << std::endl;
	std::cout << "  Solution:" << std::endl;
	std::cout << qout.format(format) << std::endl;

	// All Joint Calculation
	start = std::chrono::high_resolution_clock::now();
	qoutall = panda.xToAllQ(pose, a);
	duration = std::chrono::high_resolution_clock::now() - start;
	std::cout << "  Time: " << duration.count() << "sec" << std::endl;
	std::cout << "  Solution:" << std::endl;
	for (VecXd q : qoutall)
	{
		q *= 180.0 / 3.1416;
		std::cout << q.format(format) << std::endl;
	}
}