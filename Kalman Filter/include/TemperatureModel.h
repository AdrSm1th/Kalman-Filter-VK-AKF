#pragma once
#include <Eigen\Dense>
#include <Eigen\Sparse>
#include <vector>

#include "ModelIdentification.h"
#include "Measurement.h"

class TemperatureModel
{
public:
	TemperatureModel(const char* filename, bool test = true, std::vector<Measurement> *measurements = nullptr);

	//double getHeatFlow(int i, int j);

	int getN();

	//void setCurrentTemperature(const Eigen::VectorXd &vec);

	const Eigen::MatrixXd &getFi();
	const Eigen::MatrixXd &getPsi();
	const Eigen::SparseMatrix<double> &getH();

private:
	//Eigen::VectorXd temperature_;
	int nX_;
	int nY_;
	ModelParameters params_;
	double delta_t_;
	int neighboursCount(int i, int j) const;
	Eigen::MatrixXd Fi_;
	Eigen::MatrixXd Psi_;
	Eigen::SparseMatrix<double> H_;
	Eigen::MatrixXd build_A();
};