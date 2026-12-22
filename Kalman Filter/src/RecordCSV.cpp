#include "RecordCSV.h"

#include <fstream>
#include <vector>
#include <Eigen/Dense>
#include <iostream>

#include "DataGenerator.h"
#include "KalmanFilter.h"
#include "VBAKF.h"
#include "ARMSE.h"

int recordKF(const GeneratorConfig &config, 
	const std::vector<Eigen::VectorXd> &kf_m, 
	const std::vector<Sample> &samples)
{
	int n = samples.size();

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
}

int recordVBAKF(const GeneratorConfig &config,
	const std::vector<Eigen::VectorXd> &vbakf_m,
	const std::vector<Eigen::MatrixXd> &vbakf_P,
	const std::vector<Eigen::VectorXd> &vbakf_Reff,
	const std::vector<Sample> &samples)
{
	int n = samples.size();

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
}

void recordARMSE(const Eigen::VectorXd &armse_kf,
	const Eigen::VectorXd &armse_vbakf,
	const Eigen::VectorXd &armse_raw)
{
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