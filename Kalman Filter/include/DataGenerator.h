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

enum class NoiseDistribution {
   Gaussian,
   Laplace,
   Student,
   Outliers
};

struct GeneratorConfig {
   int sampleCount = 300;

   double initialTemperature = 22.0;
   double Q = 0.01;

   double lowR = 0.2;
   double highR = 50;

   int jumpStart = 100;
   int jumpEnd = 200;

   int seed = 42;

   double period = 100.0;

   double rho = 0.8;
   int iterations = 50;

   NoiseDistribution distribution = NoiseDistribution::Gaussian;

   double studentNu = 3;

   // Параметры выбросов
   double outlierProbability = 0.05;
   double outlierScale = 50.0;

   NoiseType scenario = NoiseType::Jump;

   double u1(int step) const;
   double u2(int step) const;
};


std::vector<Sample> gen_samples(const GeneratorConfig &config, TemperatureModel &model);
void findBestRho(GeneratorConfig config);