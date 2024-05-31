#include "LUT_gen.h"

// using namespace frankx;
using namespace std;
using namespace Eigen;

int main(int argc, char *argv[])
{
	// { // frankx IK implementation

	// 	std::array<double, 7> q = {-1.4554923355, 1.1540154275, 1.50061583024, -2.30909621308, -1.3141626213, 1.93919787437, 0.028150367940};
	// 	std::array<double, 6> x = {0.473971, -0.307686, 0.340767, 0.545131, -0.510650, -0.552355};

	// 	Eigen::Matrix<double, 6, 1> x_target = Eigen::Map<Eigen::Matrix<double, 6, 1>>(x.data(), x.size());
	// 	Eigen::Matrix<double, 7, 1> q_current = Eigen::Map<Eigen::Matrix<double, 7, 1>>(q.data(), q.size());

	// 	// auto x_target=frankx::Affine(0.1, 0.0, 0.0);
	// 	auto start = std::chrono::high_resolution_clock::now();

	// 	// for (int i = 0; i < 18; i++)
	// 	// {
	// 	// For one cartesian position of the end effector, calculate 18, 10deg increments of q4
	// 	auto q_new = frankx::Kinematics::inverse(x_target, q_current, Kinematics::NullSpaceHandling{2, 10 * (3.14 / 180)});

	// 	// // VARY OVER q4
	// 	// }
	// 	auto stop = std::chrono::high_resolution_clock::now();
	// 	if ((q_new[0] >= -2.8973) || (q_new[0] <= 2.8973) || (q_new[1] >= -1.7628) || (q_new[1] <= 1.7628) || (q_new[2] >= -2.8973) || (q_new[2] <= 2.8973) || (q_new[3] >= -3.0718) || (q_new[3] <= -0.0698) || (q_new[4] >= -2.8973) || (q_new[4] <= 2.8973) || (q_new[5] >= -0.0175) || (q_new[5] <= 3.7525) || (q_new[6] >= -2.8973) || (q_new[6] <= 2.8973))
	// 	{
	// 		cout << "q_new: " << q_new * 180 / 3.14 << endl;
	// 	}
	// 	double t = std::chrono::duration_cast<std::chrono::nanoseconds>(stop - start).count() / 1000000.0;
	// 	std::cout << "calculation time: " << t << "milliseconds" << std::endl;
	// }

	// IRP IK implementation
	PandaKinematics panda;
	std::vector<Vec6d> poses;
	std::vector<double> angles({0});

	Vec6d pose;
	if (argc < 2)
	{
		std::cout << "performance test" << std::endl;
		// performance test
		pose << .3, .0, .6, 3.1416, .0, .0;
		// srand(time(NULL));
		for (int i = 0; i < 4; i++)
			poses.push_back(pose);
		for (int i = 0; i < 4; i++)
			angles.push_back(i * 0.7854);
	}
	else
	{
		std::cout << "idk test" << std::endl;

		pose.setZero();
		for (int i = 1; i < argc; i++)
			if (i < 7)
				pose[i - 1] = std::atof(argv[i]);
			else
				angles.push_back(std::atof(argv[i]));
		poses.push_back(pose);
	}

	std::vector<VecXd> qout;
	Eigen::IOFormat format(-1, 0, " ", "\n", "  ");

	std::chrono::high_resolution_clock::time_point start;
	Duration duration;
	start = std::chrono::high_resolution_clock::now();
	for (Vec6d x : poses)
		for (double angle : angles)
			qout = panda.xToAllQ(pose, angle);

	duration = std::chrono::high_resolution_clock::now() - start;

	// if (poses.size() > 1)
	std::cout << "  Time: " << duration.count() << "sec" << std::endl;
	// else
	// {
	std::cout << "  Solutions:" << std::endl;
	for (VecXd q : qout)
	{
		q *= 180.0 / 3.1416;
		std::cout << q.format(format) << std::endl;
	}
	// }
}