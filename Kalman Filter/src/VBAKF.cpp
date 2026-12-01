#include "VBAKF.h"
#include <cmath>
#include <stdexcept>

VBAKF::VBAKF(double m0, double P0, double alpha0, double beta0, double Q, double rho, int iterations)
	: m_(m0), P_(P0), alpha_(alpha0), beta_(beta0), Q_(Q), rho_(rho), iterations_(iterations)
{
	if (Q < 0) throw std::invalid_argument("Q must be >= 0");
	if (P0 < 0) throw std::invalid_argument("P0 must be >= 0");
	if (alpha0 <= 0) throw std::invalid_argument("alpha0 must be > 0");
	if (beta0 <= 0) throw std::invalid_argument("beta0 must be > 0");
	if (rho <= 0 || rho > 1) throw std::invalid_argument("rho must be > 0 and <= 1");
	if (iterations < 1) throw std::invalid_argument("iterations count must be >= 1");
}

VBAKF::VBAKF()
	: m_(0), P_(0), alpha_(0), beta_(0), Q_(0), rho_(0), iterations_(0)
{

}

void VBAKF::init(double m0, double P0, double alpha0, double beta0, double Q, double rho, int iterations)
{
	if (Q < 0) throw std::invalid_argument("Q must be >= 0");
	if (P0 < 0) throw std::invalid_argument("P0 must be >= 0");
	if (alpha0 <= 0) throw std::invalid_argument("alpha0 must be > 0");
	if (beta0 <= 0) throw std::invalid_argument("beta0 must be > 0");
	if (rho <= 0 || rho > 1) throw std::invalid_argument("rho must be > 0 and <= 1");
	if (iterations < 1) throw std::invalid_argument("iterations count must be >= 1");

	m_ = m0;
	P_ = P0;
	alpha_ = alpha0;
	beta_ = beta0;
	Q_ = Q;
	rho_ = rho;
	iterations_ = iterations;
}

void VBAKF::update(double measurement)
{
	double m_pred = m_;
	double P_pred = P_ + Q_;

	double alpha_pred = rho_ * alpha_;
	double beta_pred = rho_ * beta_;
	
	double alpha_new = alpha_pred + 0.5;
	double beta_iter = beta_pred;

	double m_iter = m_pred;
	double P_iter = P_pred;
	for (int i = 0; i < iterations_; i++)
	{
		double R_effective = beta_iter / alpha_new;

		double K = P_pred / (P_pred + R_effective);

		m_iter = m_pred + K * (measurement - m_pred);
		P_iter = (1.0 - K) * P_pred;

		beta_iter = beta_pred + 0.5 * (pow(measurement - m_iter, 2) + P_iter);
	}

	m_ = m_iter;
	P_ = P_iter;
	alpha_ = alpha_new;
	beta_ = beta_iter;

}

double VBAKF::getEffectiveR()
{
	return beta_ / alpha_;
}

double VBAKF::getPosteriorMeanR()
{
	if (alpha_ > 1)
	{
		return beta_ / (alpha_ - 1);
	}
	return beta_ / alpha_;
}

double VBAKF::getM()
{
	return m_;
}

double VBAKF::getP()
{
	return P_;
}
