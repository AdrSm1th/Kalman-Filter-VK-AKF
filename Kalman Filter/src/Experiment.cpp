#include "Experiment.h"

#include <Eigen/Dense>
#include <random>
#include <iostream>
#include <iomanip>
#include <fstream>

#include "DataGenerator.h"
#include "ARMSE.h"
#include "Measurement.h"
#include "DataLoader.h"

void findBestRho(GeneratorConfig config)
{
	std::vector<double> rhoValues = {
		 0.5, 0.6, 0.7, 0.8, 0.85,
		 0.9, 0.95, 0.98, 0.99, 1.0
	};

	double bestARMSE = std::numeric_limits<double>::infinity();
	double armseKF = ARMSE<KalmanFilter>(true, config).mean();
	double bestRho = 0.0;

	for (double rho : rhoValues)
	{
		config.rho = rho;

		double armse = ARMSE<VBAKF>(true, config).mean();

		if (armse < bestARMSE)
		{
			bestARMSE = armse;
			bestRho = rho;
		}
	}

	std::cout << "Best rho = " << bestRho
		<< ", ARMSE = " << bestARMSE << ", KF ARMSE " << armseKF << '\n';
}

void runRealOutliers()
{
	const double probability = 0.05;
	const double outlierSigma = 0.5;
	const unsigned seed = 42;
	const double rho = 0.8;
	const int iterations = 3;
	const double Q = 0.0002;
	const double R0 = 0.0001;

	auto measurements = loadMeasurements("data/position_19.csv", 20, 1);
	if (measurements.size() < 41)
		throw std::runtime_error("At least 41 measurements are required");
	TemperatureModel model("data/in_real.txt", false, &measurements);
	const int n = model.getN();
	const int d = model.getH().rows();
	if (n != 20 || d != 20 ||
		!Eigen::MatrixXd(model.getH()).isApprox(Eigen::MatrixXd::Identity(n, n)))
		throw std::runtime_error("This experiment requires H = I20");

	const Eigen::VectorXd m0 = measurements.front().y;
	const Eigen::MatrixXd P0 = R0 * Eigen::MatrixXd::Identity(n, n);
	const Eigen::VectorXd R = Eigen::VectorXd::Constant(d, R0);
	const Eigen::VectorXd alpha0 = Eigen::VectorXd::Ones(d);
	const Eigen::VectorXd beta0 = alpha0.cwiseProduct(R);
	Eigen::DiagonalMatrix<double, Eigen::Dynamic> Q_mat(n);
	Q_mat.diagonal().setConstant(Q);

	KalmanFilter kfClean(m0, P0, Q, R, model.getFi(), model.getPsi(), model.getH());
	KalmanFilter kfOutliers = kfClean;
	VBAKF vbClean(m0, P0, alpha0, beta0, Q_mat,
		model.getFi(), model.getPsi(), model.getH(), rho, iterations);
	VBAKF vbOutliers = vbClean;

	std::mt19937 gen(seed);
	std::bernoulli_distribution isOutlier(probability);
	std::normal_distribution<double> outlierNoise(0.0, outlierSigma);

	std::ofstream file("real_outliers.csv");
	if (!file)
		throw std::runtime_error("Cannot open real_outliers.csv");
	file << std::setprecision(12);
	file << "step,time,zone,original,measurement,outlier,added_noise,"
		"kf_m,vbakf_m,kf_clean,vbakf_clean,vbakf_R,vbakf_R_clean,u\n";

	double rawError = 0.0, kfError = 0.0, vbError = 0.0;
	double kfSensitivity = 0.0, vbSensitivity = 0.0;
	int outlierCount = 0;
	std::size_t count = 0;

	// First observation initializes all four filters and is not corrupted.
	for (std::size_t k = 1; k < measurements.size(); ++k)
	{
		const auto &sample = measurements[k];
		Eigen::VectorXd corrupted = sample.y;
		Eigen::VectorXd added = Eigen::VectorXd::Zero(d);
		std::vector<int> flags(d, 0);

		for (int i = 0; i < d; ++i)
		{
			if (isOutlier(gen))
			{
				flags[i] = 1;
				added(i) = outlierNoise(gen);
				corrupted(i) += added(i);
				++outlierCount;
			}
		}

		kfClean.update(sample.y, sample.u);
		vbClean.update(sample.y, sample.u);
		kfOutliers.update(corrupted, sample.u);
		vbOutliers.update(corrupted, sample.u);

		const Eigen::VectorXd kf = kfOutliers.getM();
		const Eigen::VectorXd vb = vbOutliers.getM();
		const Eigen::VectorXd kfRef = kfClean.getM();
		const Eigen::VectorXd vbRef = vbClean.getM();
		const Eigen::VectorXd vbR = vbOutliers.getEffectiveR().diagonal();
		const Eigen::VectorXd vbRRef = vbClean.getEffectiveR().diagonal();

		rawError += (corrupted - sample.y).squaredNorm();
		kfError += (kf - sample.y).squaredNorm();
		vbError += (vb - sample.y).squaredNorm();
		kfSensitivity += (kf - kfRef).squaredNorm();
		vbSensitivity += (vb - vbRef).squaredNorm();
		count += d;

		for (int i = 0; i < d; ++i)
		{
			file << k << ',' << sample.time << ',' << i << ','
				<< sample.y(i) << ',' << corrupted(i) << ',' << flags[i] << ','
				<< added(i) << ',' << kf(i) << ',' << vb(i) << ','
				<< kfRef(i) << ',' << vbRef(i) << ',' << vbR(i) << ','
				<< vbRRef(i) << ',' << sample.u(0) << '\n';
		}
	}
	file.close();
	if (!file)
		throw std::runtime_error("Failed to write real_outliers.csv");

	std::cout << std::setprecision(8)
		<< "Outliers: " << outlierCount << " / " << count << '\n'
		<< "p = " << probability << ", sigma = " << outlierSigma
		<< ", rho = " << rho << ", iterations = " << iterations << '\n'
		<< "RMS deviation from original measurements (not true-state RMSE):\n"
		<< "Raw: " << std::sqrt(rawError / count) << '\n'
		<< "KF: " << std::sqrt(kfError / count) << '\n'
		<< "VB-AKF: " << std::sqrt(vbError / count) << '\n'
		<< "RMS change relative to each filter's clean run:\n"
		<< "KF: " << std::sqrt(kfSensitivity / count) << '\n'
		<< "VB-AKF: " << std::sqrt(vbSensitivity / count) << '\n'
		<< "Saved real_outliers.csv\n";
}

void bestRhoJumpExperiment()
{
	GeneratorConfig config;

	std::vector<double> highRValues = {
		 0.5, 1.0, 5.0, 10.0, 50.0
	};

	for (double highR : highRValues)
	{
		config.highR = highR;

		std::cout << "R = " << highR;

		findBestRho(config);
	}
}

void bestRhoAExperiment() 
{
	GeneratorConfig config;

	config.scenario = NoiseType::Sinusoidal;
	config.distribution = NoiseDistribution::Gaussian;

	config.lowR = 1.0;
	config.period = 100;

	std::vector<double> amplitudes = {
		 2.0, 5.0, 10.0, 25.0, 50.0
	};


	for (double amplitude : amplitudes)
	{
		config.highR = config.lowR + 2.0 * amplitude;

		std::cout << "A = " << amplitude << ", ";

		findBestRho(config);
	}
}

void bestRhoTExperiment()
{
	GeneratorConfig config;

	config.scenario = NoiseType::Sinusoidal;
	config.distribution = NoiseDistribution::Gaussian;

	config.lowR = 1.0;
	config.highR = 5.0;

	std::vector<int> periods = {
		 10, 25, 50, 100, 150, 300
	};

	for (int period : periods)
	{
		config.period = period;

		std::cout << "T = " << period << ", ";

		findBestRho(config);
	}
}