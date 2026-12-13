#include "TemperatureModel.h"
#include <Eigen\Sparse>
#include <Eigen/Eigenvalues>
#include <vector>
#include <fstream>
#include <cmath>

TemperatureModel::TemperatureModel(const char* filename, bool test, std::vector<Measurement> *measurements)
{
	std::ifstream data(filename);
	if (!data.is_open())
	{
		throw std::runtime_error("Cannot open model file");
	}

	int nB = 0;
	Eigen::MatrixXd B;

	if (test) {
		data >> nX_ >> nY_ >> nB >> params_.a >> delta_t_;
		B.setZero(nX_ * nY_, nB);

		for (int j = 0; j < nB; j++)
		{
			for (int i = 0; i < nX_ * nY_; i++)
			{
				double bij = 0;
				data >> bij;
				B(i, j) = bij;
			}
		}
	}
	else {
		int heatZone = 0;
		data >> nX_ >> nY_ >> nB >> delta_t_ >> heatZone;
		B.setZero(nX_ * nY_, nB);
		params_.identifyModel(*measurements, nX_, nY_, heatZone, 40);
		B(heatZone, 0) = params_.b;
	}

	int n = nX_ * nY_;

	Eigen::MatrixXd A = build_A();

	Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(A);
	Eigen::VectorXd lambda = solver.eigenvalues();
	Eigen::MatrixXd P = solver.eigenvectors();

	Eigen::VectorXd expLambda(n);
	Eigen::VectorXd delta(n);

	for (int i = 0; i < n; i++)
	{
		expLambda(i) = std::exp(lambda(i) * delta_t_);

		if (std::abs(lambda(i)) < 1e-12)
			delta(i) = delta_t_;
		else
			delta(i) = std::expm1(lambda(i) * delta_t_) / lambda(i);
	}

	Fi_ = P * expLambda.asDiagonal() * P.transpose();
	Psi_ = P * delta.asDiagonal() * P.transpose() * B;

	int d = 0;
	data >> d;

	H_.resize(d, nX_ * nY_);

	std::vector<Eigen::Triplet<double>> triplets;
	triplets.reserve(d);

	for (int i = 0; i < d; i++)
	{
		int d_id;
		data >> d_id;

		triplets.emplace_back(i, d_id, 1);
	}
	H_.setFromTriplets(triplets.begin(), triplets.end());
}

int TemperatureModel::neighboursCount(int i, int j) const
{
	int nn = 0;

	if (i > 0)
	{
		nn++;
	}
	if (i < nX_ - 1)
	{
		nn++;
	}
	if (j > 0)
	{
		nn++;
	}
	if (j < nY_ - 1)
	{
		nn++;
	}

	return nn;
}

Eigen::MatrixXd TemperatureModel::build_A()
{
	int n = nX_ * nY_;
	double a = params_.a;

	Eigen::MatrixXd A = Eigen::MatrixXd::Zero(n, n);

	for (int k = 0; k < n; k++)
	{
		int i = k / nY_;
		int j = k % nY_;

		A(k, k) = -a * neighboursCount(i, j);

		if (i > 0)
			A(k, k - nY_) = a;

		if (i < nX_ - 1)
			A(k, k + nY_) = a;

		if (j > 0)
			A(k, k - 1) = a;

		if (j < nY_ - 1)
			A(k, k + 1) = a;
	}

	return A;
}

int TemperatureModel::getN()
{
	return nX_ * nY_;
}

//void TemperatureModel::setCurrentTemperature(const Eigen::VectorXd& vec)
//{
//	temperature_ = vec;
//}

const Eigen::MatrixXd &TemperatureModel::getFi()
{
	return Fi_;
}

const Eigen::MatrixXd &TemperatureModel::getPsi()
{
	return Psi_;
}

const Eigen::SparseMatrix<double> &TemperatureModel::getH()
{
	return H_;
}