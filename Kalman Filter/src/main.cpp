#include "DataGenerator.h"
#include "KalmanFilter.h"
#include "VBAKF.h"
#include "ARMSE.h"
#include "TemperatureModel.h"
#include "DataLoader.h"
#include "ModelIdentification.h"

#include <vector>
#include <fstream>
#include <iostream>
#include <Eigen/Sparse>
#include <Eigen/Dense>
#include <locale.h>

void findBestRho(GeneratorConfig config);

int main() {
	setlocale(LC_ALL, "Russian");
	setlocale(LC_NUMERIC, "C");

	int type = 1;

	if (type == 0) {
		//Генерация истинной температуры, данных датчика и дисперсии шума
		TemperatureModel temperatureModel("data/in.txt");
		int n = temperatureModel.getN();
		GeneratorConfig config;
		std::vector<Sample> samples = gen_samples(config, temperatureModel);

		//Обычный Фильтр Калмана
		Eigen::VectorXd m0 = Eigen::VectorXd::Constant(
			n, config.initialTemperature
		);
		Eigen::MatrixXd P0 =
			0.01 * Eigen::MatrixXd::Identity(n, n);
		double Q = config.Q;

		Eigen::VectorXd R = samples[0].trueR;

		std::vector<Eigen::VectorXd> kf_m;
		std::vector<Eigen::MatrixXd> kf_P;
		kf_m.reserve(config.sampleCount);
		//kf_P.reserve(config.sampleCount);

		KalmanFilter KF(m0, P0, Q, R,
			temperatureModel.getFi(),
			temperatureModel.getPsi(),
			temperatureModel.getH());

		for (const Sample &sample : samples)
		{
			KF.update(sample.measurement, sample.u);
			kf_m.push_back(KF.getM());
			//kf_P.push_back(KF.getP());
		}

		std::ofstream kf_data("kf_data.csv");
		if (!kf_data.is_open()) {
			std::cerr << "Ошибка открытия файла\n";
			return 1;
		}

		kf_data << "step,zone,true_temp,measurement,kf_m\n";

		for (int step = 0; step < config.sampleCount; step++) {
			for (int zone = 0; zone < n; zone++) {
				kf_data << step << "," << zone << "," << samples[step].trueTemperature[zone] << "," << samples[step].measurement[zone] << "," << kf_m[step][zone] << "\n";
			}
		}
		kf_data.close();

		//VBAKF
		int d = temperatureModel.getH().rows();

		Eigen::VectorXd alpha0 = Eigen::VectorXd::Ones(d);
		Eigen::VectorXd beta0 = alpha0.cwiseProduct(R);

		Eigen::DiagonalMatrix<double, Eigen::Dynamic> Q_mat(n);
		Q_mat.diagonal().setConstant(Q);

		double rho = config.rho;
		int iterations = config.iterations;

		VBAKF VBA_KF(m0, P0, alpha0, beta0, Q_mat,
			temperatureModel.getFi(),
			temperatureModel.getPsi(),
			temperatureModel.getH(),
			rho, config.iterations);

		std::vector<Eigen::VectorXd> vbakf_m;
		std::vector<Eigen::MatrixXd> vbakf_P;
		std::vector<Eigen::VectorXd> vbakf_Reff;

		vbakf_m.reserve(config.sampleCount);
		vbakf_P.reserve(config.sampleCount);
		vbakf_Reff.reserve(config.sampleCount);

		for (const Sample &sample : samples)
		{
			VBA_KF.update(sample.measurement, sample.u);
			vbakf_m.push_back(VBA_KF.getM());
			vbakf_P.push_back(VBA_KF.getP());
			vbakf_Reff.push_back(VBA_KF.getEffectiveR().diagonal());
		}

		std::ofstream vbakf_data("vbakf_results.csv");
		if (!vbakf_data.is_open()) {
			std::cerr << "Ошибка открытия файла vbakf_results.csv\n";
			return 1;
		}

		vbakf_data << "step,zone,true_temp,measurement,vbakf_m,vbakf_R\n";

		for (int step = 0; step < config.sampleCount; step++) {
			for (int zone = 0; zone < n; zone++) {
				// Проверка на всякий случай: если количество датчиков (d) меньше, чем зон (n)
				double meas_val = (zone < samples[step].measurement.size()) ? samples[step].measurement[zone] : 0.0;
				double vbakf_r_val = (zone < vbakf_Reff[step].size()) ? vbakf_Reff[step][zone] : 0.0;

				vbakf_data << step << ","
					<< zone << ","
					<< samples[step].trueTemperature[zone] << ","
					<< meas_val << ","
					<< vbakf_m[step][zone] << ","
					<< vbakf_r_val << "\n";
			}
		}
		vbakf_data.close();


		std::cout << "\nЗапуск расчета ARMSE (100 экспериментов)... Пожалуйста, подождите.\n";

		// Считаем ошибки для обоих фильтров
		Eigen::VectorXd armse_kf = ARMSE<KalmanFilter>(true, config);
		Eigen::VectorXd armse_vbakf = ARMSE<VBAKF>(true, config);

		// Опционально: считаем ошибку без фильтра (только по датчикам)
		Eigen::VectorXd armse_raw = ARMSE<VBAKF>(false, config);

		double mean_kf = armse_kf.mean();
		double mean_vbakf = armse_vbakf.mean();
		double mean_raw = armse_raw.mean();

		std::cout << "KF: " << mean_kf << "  VB-AKF: " << mean_vbakf << " Raw: " << mean_raw << std::endl;
		std::cout << "VB-AKF adv: " << (1.0 - mean_vbakf / mean_kf) * 100.0 << " %\n";

		// Сохраняем в CSV
		std::ofstream armse_file("armse_results.csv");
		if (armse_file.is_open())
		{
			armse_file << "zone,kf_armse,vbakf_armse,not_filtered\n";

			for (int i = 0; i < armse_kf.size(); ++i)
			{
				armse_file << i << ","
					<< armse_kf[i] << ","
					<< armse_vbakf[i] << ","
					<< armse_raw[i] << "\n";
			}

			armse_file.close();
			std::cout << "Результаты ARMSE успешно сохранены в 'armse_results.csv'\n";
		}
		else
		{
			std::cerr << "Ошибка: Не удалось открыть 'armse_results.csv' для записи.\n";
		}
	}
	else if (type == 1)
	{
		auto measurements = loadMeasurements(
			"data/position_19.csv", 20, 1
		);

		std::ofstream kf_data("kf_data.csv");
		if (!kf_data.is_open()) {
			std::cerr << "Ошибка открытия файла\n";
			return 1;
		}

		std::ofstream vbakf_data("vbakf_results.csv");
		if (!vbakf_data.is_open()) {
			std::cerr << "Ошибка открытия файла vbakf_results.csv\n";
			return 1;
		}

		TemperatureModel temperatureModel("data/in_real.txt", false, &measurements);
		int n = temperatureModel.getN();

		Eigen::MatrixXd P0 =
			Eigen::MatrixXd::Identity(n, n) * 0.0001;

		double Q = 0.0002;

		int d = temperatureModel.getH().rows();

		Eigen::VectorXd R =
			Eigen::VectorXd::Constant(d, 0.0001);

		Eigen::VectorXd alpha0 =
			Eigen::VectorXd::Ones(d);

		Eigen::VectorXd beta0 =
			alpha0.cwiseProduct(R);

		Eigen::DiagonalMatrix<double, Eigen::Dynamic> Q_mat(n);
		Q_mat.diagonal().setConstant(Q);

		double rho = 0.98;
		int iterations = 3;

		KalmanFilter KF(measurements[0].y, P0, Q, R,
			temperatureModel.getFi(),
			temperatureModel.getPsi(),
			temperatureModel.getH());


		VBAKF VBA_KF(measurements[0].y, P0, alpha0, beta0, Q_mat,
			temperatureModel.getFi(),
			temperatureModel.getPsi(),
			temperatureModel.getH(),
			rho, iterations);

		for (int k = 1; k < measurements.size(); k++)
		{
			const auto &measurement = measurements[k];

			KF.update(measurement.y, measurement.u);
			VBA_KF.update(measurement.y, measurement.u);

			Eigen::VectorXd kf_m = KF.getM();
			Eigen::VectorXd vbakf_m = VBA_KF.getM();
			Eigen::VectorXd vbakf_R =
				VBA_KF.getEffectiveR().diagonal();

			for (int i = 0; i < n; i++)
			{
				kf_data << k << ","
					<< measurement.time << ","
					<< i << ","
					<< measurement.y(i) << ","
					<< kf_m(i) << ","
					<< measurement.u(0) << "\n";

				vbakf_data << k << ","
					<< measurement.time << ","
					<< i << ","
					<< measurement.y(i) << ","
					<< vbakf_m(i) << ","
					<< vbakf_R(i) << ","
					<< measurement.u(0) << "\n";
			}
		}
	}
	else if (type == 2)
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
	else if (type == 3)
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

	else if (type == 4) 
	{
		GeneratorConfig config;

		config.scenario = NoiseType::Sinusoidal;
		config.distribution = NoiseDistribution::Gaussian;

		config.lowR = 1.0;
		config.highR = 11.0;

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
}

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