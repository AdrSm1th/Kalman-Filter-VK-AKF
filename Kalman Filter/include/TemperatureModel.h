#pragma once
#include <Eigen\Dense>
#include <Eigen\Sparse>


class TemperatureModel
{
public:
	TemperatureModel(const char* filename);

	//double getHeatFlow(int i, int j);

	int getN();

	//void setCurrentTemperature(const Eigen::VectorXd &vec);

	Eigen::SparseMatrix<double> getA();
	Eigen::SparseMatrix<double> getH();
	Eigen::MatrixXd getB();

private:
	//Eigen::VectorXd temperature_;
	int nX_;
	int nY_;
	double a_;
	double delta_t_;
	int neighboursCount(int i, int j) const;
	Eigen::SparseMatrix<double> A_;
	Eigen::MatrixXd B_;
	Eigen::SparseMatrix<double> H_;
	void build_A();
	void build_B(const Eigen::MatrixXd &b);
};