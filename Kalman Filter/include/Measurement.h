#pragma once

#include <Eigen/Dense>

struct Measurement
{
   double time;
   Eigen::VectorXd y;
   Eigen::VectorXd u;
};