#include "DataGenerator.h"
#include "KalmanFilter.h"
#include "VBAKF.h"
#include "ARMSE.h"

#include <vector>
#include <fstream>
#include <iostream>

int main() {
	//Генерация истинной температуры, данных датчика и дисперсии шума
	GeneratorConfig config;

	std::vector<Sample> samples = gen_samples(config);

	//Обычный Фильтр Калмана
	double m0 = config.initialTemperature;
	double P0 = 1.0;
	double Q = config.Q;
	double R = samples[0].trueR;

	std::vector<double> kf_m, kf_P;
	kf_m.reserve(config.sampleCount);
	kf_P.reserve(config.sampleCount);

	KalmanFilter KF(m0, P0, Q, R);
	

	for (const Sample& sample : samples)
	{
		KF.update(sample.measurement);
		kf_m.push_back(KF.getM());
		kf_P.push_back(KF.getP());

	}

	//VBAKF
	double alpha0 = 1.0;
	double beta0 = 1.0;
	double rho = 0.98;
	int iterations = 3;
	
	std::vector<double> vbakf_m, vbakf_P, vbakf_Reff;
	vbakf_m.reserve(config.sampleCount);
	vbakf_P.reserve(config.sampleCount);
	vbakf_Reff.reserve(config.sampleCount);

	VBAKF VBA_KF(m0, P0, alpha0, beta0, Q, rho, iterations);

	for (const Sample& sample : samples)
	{
		VBA_KF.update(sample.measurement);
		vbakf_m.push_back(VBA_KF.getM());
		vbakf_P.push_back(VBA_KF.getP());
		vbakf_Reff.push_back(VBA_KF.getEffectiveR());

	}

	//Создание единого csv
	std::ofstream data("data.csv");
	if (!data.is_open()) {
		std::cerr << "Ошибка открытия файла\n";
		return 1;
	}

	for (int i = 0; i < config.sampleCount; i++)
	{
		data << samples[i].step << "," << samples[i].trueTemperature << "," << samples[i].measurement << "," << samples[i].trueR 
			<< kf_m[i] << "," << kf_P[i] 
			<< vbakf_m[i] << "," << vbakf_P[i] << "," << vbakf_Reff[i] << "\n";
	}
	data.close();


	double err_kf = ARMSE<KalmanFilter>(true);
	double err_vbakf = ARMSE<VBAKF>(true);
	double err_nofilter = ARMSE<VBAKF>(false);
	std::cout << err_kf << "\n" << err_vbakf << "\n" << err_nofilter << std::endl;


}