#pragma once

#include "TemperatureModel.h"

#include <vector>
#include <Eigen\Dense>

struct Sample {
	int step = 0;
	Eigen::VectorXd trueTemperature;
	Eigen::VectorXd measurement;
	Eigen::VectorXd trueR;
   Eigen::VectorXd u;
};

enum class NoiseType {
   Constant,
   Jump,
   Sinusoidal
};

struct GeneratorConfig {
   int sampleCount = 300;

   double initialTemperature = 22.0;
   double Q = 0.01;

   double lowR = 0.2;
   double highR = 1.0;

   int jumpStart = 100;
   int jumpEnd = 200;

   int seed = 42;

   double period = 100.0;

   NoiseType scenario = NoiseType::Constant;

   double u1(int step) const;
   double u2(int step) const;
};


std::vector<Sample> gen_samples(const GeneratorConfig &config, TemperatureModel &model);