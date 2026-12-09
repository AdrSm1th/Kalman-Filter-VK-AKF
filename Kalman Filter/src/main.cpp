#include "DataGenerator.h"
#include "KalmanFilter.h"
#include "VBAKF.h"
#include "ARMSE.h"
#include "TemperatureModel.h"

#include <vector>
#include <fstream>
#include <iostream>
#include <Eigen/Sparse>
#include <Eigen/Dense>

int main() {
	//Генерация истинной температуры, данных датчика и дисперсии шума
	GeneratorConfig config;
	TemperatureModel temperatureModel("data/in.txt");

	std::vector<Sample> samples = gen_samples(config, temperatureModel);

	int n = temperatureModel.getA().rows();

	std::cout << "n: " << n << '\n';
	std::cout << "samples: " << samples.size() << '\n';
	std::cout << "sampleCount: " << config.sampleCount << '\n';
	std::cout << "A: " << temperatureModel.getA().rows()
		<< "x" << temperatureModel.getA().cols() << '\n';

	//Обычный Фильтр Калмана
	Eigen::VectorXd m0 = Eigen::VectorXd::Constant(
		n, config.initialTemperature
	);
	Eigen::MatrixXd P0 = Eigen::MatrixXd::Identity(n, n);
	double Q = config.Q;
	Eigen::VectorXd R = samples[0].trueR;

	std::vector<Eigen::VectorXd> kf_m;
	std::vector<Eigen::MatrixXd> kf_P;
	kf_m.reserve(config.sampleCount);
	//kf_P.reserve(config.sampleCount);

	KalmanFilter KF(m0, P0, Q, samples[0].trueR, temperatureModel.getA(), temperatureModel.getH());

	for (const Sample& sample : samples)
	{
		KF.update(sample.measurement);
		kf_m.push_back(KF.getM());
		//kf_P.push_back(KF.getP());
	}

	std::ofstream kf_data("kf_data.csv");
	if (!kf_data.is_open()) {
		std::cerr << "Ошибка открытия файла\n";
		return 1;
	}

	for (int step = 0; step < config.sampleCount; step++) {
		for (int zone = 0; zone < n; zone++) {
			kf_data << step << "," << zone << "," << samples[step].trueTemperature[zone] << "," << samples[step].measurement[zone] << "," << kf_m[step][zone] << "\n";
		}
	}

	//VBAKF
	//double alpha0 = 1.0;
	//double beta0 = 1.0;
	//double rho = 0.98;
	//int iterations = 3;
	//
	//std::vector<double> vbakf_m, vbakf_P, vbakf_Reff;
	//vbakf_m.reserve(config.sampleCount);
	//vbakf_P.reserve(config.sampleCount);
	//vbakf_Reff.reserve(config.sampleCount);

	//VBAKF VBA_KF(m0, P0, alpha0, beta0, Q, rho, iterations);

	//for (const Sample& sample : samples)
	//{
	//	VBA_KF.update(sample.measurement);
	//	vbakf_m.push_back(VBA_KF.getM());
	//	vbakf_P.push_back(VBA_KF.getP());
	//	vbakf_Reff.push_back(VBA_KF.getEffectiveR());

	//}

	//Создание единого csv
	//std::ofstream data("data.csv");
	//if (!data.is_open()) {
	//	std::cerr << "Ошибка открытия файла\n";
	//	return 1;
	//}

	//for (int i = 0; i < config.sampleCount; i++)
	//{
	//	data << samples[i].step << "," << samples[i].trueTemperature << "," << samples[i].measurement << "," << samples[i].trueR 
	//		<< kf_m[i] << "," << kf_P[i] 
	//		<< vbakf_m[i] << "," << vbakf_P[i] << "," << vbakf_Reff[i] << "\n";
	//}
	//data.close();


	//double err_kf = ARMSE<KalmanFilter>(true);
	//double err_vbakf = ARMSE<VBAKF>(true);
	//double err_nofilter = ARMSE<VBAKF>(false);
	//std::cout << err_kf << "\n" << err_vbakf << "\n" << err_nofilter << std::endl;


}