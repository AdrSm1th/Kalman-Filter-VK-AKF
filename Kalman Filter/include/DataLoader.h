#pragma once

#include "Measurement.h"
#include <vector>
#include <string>

std::vector<Measurement> loadMeasurements(const std::string &path,
   int sensorCount, int inputCount);