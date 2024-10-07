#include <iostream>
#include <math.h>
#include <ruckig/ruckig.hpp>

using namespace ruckig;
template<class Vector>
std::string join(const Vector &array)
{
    std::ostringstream ss;
    for (size_t i = 0; i < array.size(); ++i)
    {
        if (i)
            ss << ", ";
        ss << std::setprecision(16) << array[i];
    }
    return ss.str();
}
int main()
{
    Ruckig<3> otg(0.001); // control cycle
    InputParameter<3> input;
    OutputParameter<3> output;

    input.current_position = {0, -M_PI_4, 0};
    input.current_velocity = {0.0, 0.0, 0.0};
    input.current_acceleration = {0.0, 0.0, 0.0};

    input.target_position = {0.4, -M_PI_4, 0};
    input.target_velocity = {0.0, 0.0, 0.0};
    input.target_acceleration = {0.0, 0.0, 0.0};

    input.max_velocity = {2.1750, 2.1750, 2.1750};
    input.max_acceleration = {15, 7.5, 10};
    input.max_jerk = {7500, 3750, 5000};

    // Generate the trajectory within the control loop
    std::cout << "t | position" << std::endl;
    while (otg.update(input, output) == Result::Working)
    {
        std::cout << output.time << " | " << join(output.new_position) << std::endl;

        output.pass_to_input(input);
    }
    std::cout << "Trajectory duration: " << output.trajectory.get_duration() << " [s]." << std::endl;
}