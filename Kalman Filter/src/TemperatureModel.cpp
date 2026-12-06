#include "TemperatureModel.h"
#include <fstream>

TemperatureModel::TemperatureModel(const char* filename)
{
	std::ifstream data(filename);
	data >> nX_ >> nY_ >> a_ >> delta_t_;

	temperature_.resize(nX_ * nY_);
	for (int i = 0; i < nX_ * nY_; i++)
	{
		data >> temperature_[i];
	}
}

double TemperatureModel::getHeatFlow(int i, int j)
{
	int nn = 0;

	double result = 0.0;

	if (i > 0)
	{
		nn++;
		result += temperature_[(i - 1) * nY_ + j];
	}
	if (i < nX_ - 1)
	{
		nn++;
		result += temperature_[(i + 1) * nY_ + j];
	}
	if (j > 0)
	{
		nn++;
		result += temperature_[i * nY_ + j - 1];
	}
	if (j < nY_ - 1)
	{
		nn++;
		result += temperature_[i * nY_ + j + 1];
	}

	result *= a_;
	result += -a_ * nn * temperature_[i * nY_ + j];

	return result;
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

	double adt = a_ * delta_t_;
	std::vector<Eigen::Triplet<double>> triplets;
	for (int i = 0; i < nX_ * nY_; i++)
	{
		triplets.emplace_back(i, i, 1.0 - adt * neighboursCount(i, i));
		for (int j = i + 1; j < nX_ * nY_; j++)
		{
			if (i > 0)
			{
				triplets.emplace_back(i - 1, j, adt);
				triplets.emplace_back(j, i - 1, adt);
			}
			if (i < nX_ - 1)
			{
				triplets.emplace_back(i + 1, j, adt);
				triplets.emplace_back(j, i + 1, adt);
			}
			if (j > 0)
			{
				triplets.emplace_back(i, j - 1, adt);
				triplets.emplace_back(j - 1, i, adt);
			}
			if (j < nY_ - 1)
			{
				triplets.emplace_back(i, j + 1, adt);
				triplets.emplace_back(j + 1, i, adt);
			}
		}
	}
	A_.setFromTriplets(triplets.begin(), triplets.end());
}