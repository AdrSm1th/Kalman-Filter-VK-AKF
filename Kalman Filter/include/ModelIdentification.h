#pragma once

#include <vector>

#include "Measurement.h"

struct ModelParameters
{
   double a = 0;
   Eigen::VectorXd b;

   void identifyModel(const std::vector<Measurement> &measurements,
      int nX, int nY, int trainSteps);
};