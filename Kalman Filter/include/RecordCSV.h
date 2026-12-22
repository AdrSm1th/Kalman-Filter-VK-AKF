#pragma once

#include <vector>
#include <Eigen/Dense>

#include "DataGenerator.h"
#include "KalmanFilter.h"
#include "VBAKF.h"
#include "ARMSE.h"

int recordKF(const GeneratorConfig &config,
	const std::vector<Eigen::VectorXd> &kf_m,
	const std::vector<Sample> &samples);

int recordVBAKF(const GeneratorConfig &config,
	const std::vector<Eigen::VectorXd> &vbakf_m,
	const std::vector<Eigen::MatrixXd> &vbakf_P,
	const std::vector<Eigen::VectorXd> &vbakf_Reff,
	const std::vector<Sample> &samples);

void recordARMSE(const Eigen::VectorXd &armse_kf,
	const Eigen::VectorXd &armse_vbakf,
	const Eigen::VectorXd &armse_raw);