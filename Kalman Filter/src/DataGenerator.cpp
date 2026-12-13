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

		for (int i = 0; i < n; i++)
		{
			sample.measurement[i] += measurementNoise(gen) * std::sqrt(sample.trueR[i]);
		}

		sample.step = i + 1;

		samples.push_back(sample);

	}

	return samples;
}