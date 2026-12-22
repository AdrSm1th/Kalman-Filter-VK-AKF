#include "DataGenerator.h"
#include "KalmanFilter.h"
#include "VBAKF.h"
#include "ARMSE.h"
#include "TemperatureModel.h"
#include "DataLoader.h"
#include "ModelIdentification.h"
#include "Experiment.h"
#include "RecordCSV.h"

#include <vector>
#include <fstream>
#include <iostream>
#include <Eigen/Sparse>
#include <Eigen/Dense>
#include <locale.h>
#include <random>
#include <iomanip>

int main() {
	setlocale(LC_ALL, "Russian");
	setlocale(LC_NUMERIC, "C");

	int type = 0;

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
			0.1 * Eigen::MatrixXd::Identity(n, n);
		double Q = config.Q;

		Eigen::VectorXd R = samples[0].trueR;

		std::vector<Eigen::VectorXd> kf_m;
		std::vector<Eigen::MatrixXd> kf_P;
		kf_m.reserve(config.sampleCount);

		KalmanFilter KF(m0, P0, Q, R,
			temperatureModel.getFi(),
			temperatureModel.getPsi(),
			temperatureModel.getH());

		for (const Sample &sample : samples)
		{
			KF.update(sample.measurement, sample.u);
			kf_m.push_back(KF.getM());
		}

		recordKF(config, kf_m, samples);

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

		recordVBAKF(config, vbakf_m, vbakf_P, vbakf_Reff, samples);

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

		recordARMSE(armse_kf, armse_vbakf, armse_raw);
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
		bestRhoJumpExperiment();
	}
	else if (type == 3)
	{
		bestRhoAExperiment();
	}

	else if (type == 4) 
	{
		bestRhoTExperiment();
	}
	else if (type == 5)
	{
		runRealOutliers();
	}
}