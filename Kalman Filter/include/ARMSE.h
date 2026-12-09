#pragma once

#include "VBAKF.h"
#include "KalmanFilter.h"
#include "DataGenerator.h"
#include <type_traits>
#include <vector>
#include <math.h>

const int EXP_COUNT = 100;
template <typename Filter>
double ARMSE(bool isFiltered)
{
	//double armse = 0.0;
	//GeneratorConfig config;

	//std::vector<double> RMSE(config.sampleCount);

	//for (int seed = 0; seed < EXP_COUNT; seed++)
	//{
	//	config.seed = seed;

	//	//std::vector<Sample> samples = gen_samples(config);
	//	
	//	double m0 = config.initialTemperature;
	//	double P0 = 1.0;
	//	double Q = config.Q;
	//	//double R = samples[0].trueR;

	//	double alpha0 = 1.0;
	//	double beta0 = 1.0;
	//	double rho = 0.98;
	//	int iterations = 3;

	//	Filter filter;

	//	if constexpr (std::is_same_v<Filter, KalmanFilter>)
	//	{
	//		filter.init(m0, P0, Q, R);
	//	}
	//	else if constexpr (std::is_same_v<Filter, VBAKF>)
	//	{
	//		filter.init(m0, P0, alpha0, beta0, Q, rho, iterations);
	//	}

	//	for (int i = 0; i < config.sampleCount; i++)
	//	{
	//		if (isFiltered)
	//		{
	//			//filter.update(samples[i].measurement);
	//			RMSE[i] += pow((samples[i].trueTemperature - filter.getM()), 2);
	//		}
	//		else
	//		{
	//			//RMSE[i] += pow((samples[i].trueTemperature - samples[i].measurement), 2);
	//		}
	//	}

	//}

	//for (int i = 0; i < config.sampleCount; i++)
	//{
	//	armse += sqrt(RMSE[i] / EXP_COUNT);
	//}
	//armse = armse / config.sampleCount;

	//return armse;
}
