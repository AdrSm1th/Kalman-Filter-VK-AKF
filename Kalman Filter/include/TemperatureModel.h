#pragma once
#include <Eigen\Dense>
#include <Eigen\Sparse>


class TemperatureModel
{
public:
	TemperatureModel(const char* filename);

	double getHeatFlow(int i, int j);




private:
	Eigen::VectorXd temperature_;
	double nX_;
	double nY_;
	double a_;
	double delta_t_;
	int neighboursCount(int i, int j) const;
	Eigen::SparseMatrix<double> A_;
	void build_A();
};