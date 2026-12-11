#include "TemperatureModel.h"
#include <Eigen\Sparse>
#include <vector>
#include <fstream>

TemperatureModel::TemperatureModel(const char* filename, bool test, std::vector<Measurement> *measurements)
{
	std::ifstream data(filename);
	if (!data.is_open())
	{
		throw std::runtime_error("Cannot open model file");
	}

	int nB = 0;
	Eigen::MatrixXd b;

	if (test) {
		data >> nX_ >> nY_ >> nB >> params_.a >> delta_t_;
		b.setZero(nX_ * nY_, nB);

		for (int j = 0; j < nB; j++)
		{
			for (int i = 0; i < nX_ * nY_; i++)
			{
				double bij = 0;
				data >> bij;
				b(i, j) = bij;
			}
		}
	}
	else {
		int heatZone = 0;
		data >> nX_ >> nY_ >> nB >> delta_t_ >> heatZone;
		b.setZero(nX_ * nY_, nB);
		params_.identifyModel(*measurements, nX_, nY_, heatZone, 40);
		b(heatZone, 0) = params_.b;
	}

	build_A();
	build_B(b);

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

void TemperatureModel::build_A()
{
	int n = nX_ * nY_;
	double adt = params_.a * delta_t_;

	A_.resize(n, n);

	std::vector<Eigen::Triplet<double>> triplets;
	triplets.reserve(5 * n);

	for (int k = 0; k < n; k++)
	{
		int i = k / nY_;
		int j = k % nY_;

		triplets.emplace_back(k, k,
			1.0 - adt * neighboursCount(i, j));

		if (i > 0)
		{
			triplets.emplace_back(k, k - nY_, adt);
		}
		if (i < nX_ - 1)
		{
			triplets.emplace_back(k, k + nY_, adt);
		}
		if (j > 0)
		{
			triplets.emplace_back(k, k - 1, adt);
		}
		if (j < nY_ - 1)
		{
			triplets.emplace_back(k, k + 1, adt);
		}
	}

	A_.setFromTriplets(triplets.begin(), triplets.end());
}

void TemperatureModel::build_B(const Eigen::MatrixXd &b)
{
	if (b.rows() != nX_ * nY_)
		throw std::invalid_argument("Invalid B size");

	B_ = b * delta_t_;
}

int TemperatureModel::getN()
{
	return nX_ * nY_;
}

//void TemperatureModel::setCurrentTemperature(const Eigen::VectorXd& vec)
//{
//	temperature_ = vec;
//}

const Eigen::SparseMatrix<double> &TemperatureModel::getA()
{
	return A_;
}

const Eigen::MatrixXd &TemperatureModel::getB()
{
	return B_;
}

const Eigen::SparseMatrix<double> &TemperatureModel::getH()
{
	return H_;
}