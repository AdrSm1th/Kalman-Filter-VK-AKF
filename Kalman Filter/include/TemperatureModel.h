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

	const Eigen::SparseMatrix<double> &getA();
	const Eigen::SparseMatrix<double> &getH();
	const Eigen::MatrixXd &getB();

private:
	//Eigen::VectorXd temperature_;
	int nX_;
	int nY_;
	ModelParameters params_;
	double delta_t_;
	int neighboursCount(int i, int j) const;
	Eigen::SparseMatrix<double> A_;
	Eigen::MatrixXd B_;
	Eigen::SparseMatrix<double> H_;
	void build_A();
	void build_B(const Eigen::MatrixXd &b);
};