#include "DataGenerator.h"
#include "TemperatureModel.h"

#include <random>

double getTrueR(int step, const GeneratorConfig &config) {
	switch (config.scenario) {
	case NoiseType::Constant:
		return config.lowR;

	case NoiseType::Jump:
		if (step >= config.jumpStart &&
			step < config.jumpEnd) {
			return config.highR;
		}
		return config.lowR;

	case NoiseType::Sinusoidal: {
		constexpr double PI = 3.14159265358979323846;

		double amplitude = (config.highR - config.lowR) / 2.0;
		double mean = (config.highR + config.lowR) / 2.0;

		return mean + amplitude *
			std::sin(2.0 * PI * step / config.period);
	}
	}
}

double GeneratorConfig::u1(int step) const {
	return step < 100 || (step >= 200 && step < 300) ? 1.0 : 0.0;
}
double GeneratorConfig::u2(int step) const {
	return step >= 100 ? 1.0 : 0.0;
}


std::vector<Sample> gen_samples(const GeneratorConfig &config, TemperatureModel &model) {
	std::vector<Sample> samples;
	samples.reserve(config.sampleCount);

	std::mt19937 gen(config.seed);

	std::normal_distribution<double> processNoise(
		0.0, std::sqrt(config.Q)
	);

	std::normal_distribution<double> measurementNoise(
		0.0, 1.0
	);

	std::exponential_distribution<double> exponentialNoise(1.0);

	std::student_t_distribution<double> studentNoise(
		config.studentNu
	);

	std::bernoulli_distribution outlier(
		config.outlierProbability
	);

	Sample sample;

	int n = model.getN();
	int d = model.getH().rows();

	sample.trueTemperature.setConstant(n, config.initialTemperature);
	sample.measurement = model.getH() * sample.trueTemperature;
	sample.trueR.setConstant(d, getTrueR(0, config));

	for (int i = 0; i < config.sampleCount; i++) {
		Eigen::VectorXd u(2);
		u << config.u1(i), config.u2(i);
		sample.u = u;
		sample.trueTemperature = model.getFi() * sample.trueTemperature + model.getPsi() * u;

		for (int i = 0; i < n; i++)
		{
			sample.trueTemperature[i] += processNoise(gen);
		}

		sample.trueR.setConstant(getTrueR(i, config));

		sample.measurement = model.getH() * sample.trueTemperature;

		for (int j = 0; j < d; j++)
		{
			double R = sample.trueR[j];
			double noise = 0.0;

			switch (config.distribution)
			{
			case NoiseDistribution::Gaussian:
				noise = measurementNoise(gen) * std::sqrt(R);
				break;

			case NoiseDistribution::Laplace: {
				double e1 = exponentialNoise(gen);
				double e2 = exponentialNoise(gen);

				noise = (e1 - e2) * std::sqrt(R / 2.0);
				break;
			}

			case NoiseDistribution::Student:
				noise = studentNoise(gen) *
					std::sqrt(R * (config.studentNu - 2.0)
						/ config.studentNu);
				break;

			case NoiseDistribution::Outliers: {
				double p = config.outlierProbability;
				double c = config.outlierScale;

				double scale = std::sqrt(
					R / (1.0 - p + p * c * c)
				);

				noise = measurementNoise(gen) * scale;

				if (outlier(gen))
					noise *= c;

				break;
			}
			}

			sample.measurement[j] += noise;
		}

		sample.step = i + 1;

		samples.push_back(sample);

	}

	return samples;
}