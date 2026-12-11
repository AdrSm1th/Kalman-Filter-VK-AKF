#pragma once

#include <vector>

#include "Measurement.h"

struct ModelParameters
{
   double a = 0;
   double b = 0;

   void identifyModel(const std::vector<Measurement> &measurements,
      int nX, int nY, int heatZone, int trainSteps);
};