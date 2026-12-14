#pragma once

#include "VBAKF.h"
#include "TemperatureModel.h"
#include <Eigen/Sparse>
#include <Eigen/Dense>
#include "KalmanFilter.h"
#include "DataGenerator.h"
#include <type_traits>
#include <vector>
#include <math.h>

const int EXP_COUNT = 100;
template <typename Filter>
Eigen::VectorXd ARMSE(bool isFiltered, GeneratorConfig &config)
{
	TemperatureModel model("data/in.txt");

	auto A = model.getFi();
	auto B = model.getPsi();
	auto H = model.getH();

	int zones = A.rows();
	int sensors = H.rows();

	Eigen::VectorXd armse = Eigen::VectorXd::Zero(zones);

	std::vector<Eigen::VectorXd> RMSE(config.sampleCount, Eigen::VectorXd::Zero(zones));

	for (int seed = 0; seed < EXP_COUNT; seed++)
	{
		config.seed = seed;

		std::vector<Sample> samples = gen_samples(config, model);
		
		Eigen::VectorXd m0(zones);
		m0.setConstant(config.initialTemperature);
		Eigen::MatrixXd P0 = 0.1 * Eigen::MatrixXd::Identity(zones,zones);

		Eigen::DiagonalMatrix<double, Eigen::Dynamic> Q(zones);
		Q.diagonal().setConstant(config.Q);


		Eigen::VectorXd R = samples[0].trueR;

		Eigen::VectorXd alpha0 = Eigen::VectorXd::Ones(sensors);
		Eigen::VectorXd beta0 = alpha0.cwiseProduct(R);
		double rho = config.rho;
		int iterations = config.iterations;

		Filter filter;

		if constexpr (std::is_same_v<Filter, KalmanFilter>)
		{
			filter.init(m0, P0, config.Q, R, A, B, H);
		}
		else if constexpr (std::is_same_v<Filter, VBAKF>)
		{
			filter.init(m0, P0, alpha0, beta0, Q, A, B, H, rho, iterations);
		}

		for (int i = 0; i < config.sampleCount; i++)
		{
			if (isFiltered)
			{
				filter.update(samples[i].measurement, samples[i].u);
				RMSE[i].array() += (samples[i].trueTemperature - filter.getM()).array() * (samples[i].trueTemperature - filter.getM()).array();
			}
			else
			{
				RMSE[i].array() += (samples[i].trueTemperature - samples[i].measurement).array() * (samples[i].trueTemperature - samples[i].measurement).array();
			}
		}

	}

	for (int i = 0; i < config.sampleCount; i++)
	{
		armse.array() += (RMSE[i].array() / EXP_COUNT).sqrt();
	}
	armse.array() = armse.array() / config.sampleCount;

	return armse;


}
