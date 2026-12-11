#include "VBAKF.h"
#include <cmath>
#include <stdexcept>
#include <Eigen/Sparse>
#include <Eigen/Dense>

VBAKF::VBAKF(const Eigen::VectorXd& m0, const Eigen::MatrixXd& P0,
	const Eigen::VectorXd& alpha0, const Eigen::VectorXd& beta0,
	const Eigen::DiagonalMatrix<double, Eigen::Dynamic>& Q,
	const Eigen::SparseMatrix<double>& A, const Eigen::MatrixXd &B,
	const Eigen::SparseMatrix<double>& H,
	double rho, int iterations)
	: m_(m0), P_(P0), alpha_(alpha0), beta_(beta0), Q_(Q), A_(A), B_(B), H_(H), rho_(rho), iterations_(iterations)
{
	if ((Q.diagonal().array() < 0.0).any()) throw std::invalid_argument("Q must be >= 0");
	if ((P0.diagonal().array() < 0.0).any()) throw std::invalid_argument("P0 must be >= 0");
	if ((alpha0.array() <= 0.0).any()) throw std::invalid_argument("alpha0 must be > 0");
	if ((beta0.array() <= 0.0).any()) throw std::invalid_argument("beta0 must be > 0");

	if (rho <= 0.0 || rho > 1.0) throw std::invalid_argument("rho must be > 0 and <= 1");
	if (iterations < 1) throw std::invalid_argument("iterations count must be >= 1");

	if (P0.rows() != P0.cols()) throw std::invalid_argument("P0 must be square");
	if (m0.size() != P0.rows()) throw std::invalid_argument("m0 size must match P0");
	if (A.rows() != A.cols()) throw std::invalid_argument("A must be square");
	if (A.rows() != m0.size()) throw std::invalid_argument("A size must match m0");
	if (Q.rows() != m0.size()) throw std::invalid_argument("Q size must match m0");

	if (alpha0.size() != H.rows()) throw std::invalid_argument("alpha0 size must match number of sensors");
	if (beta0.size() != H.rows()) throw std::invalid_argument("beta0 size must match number of sensors");
}

VBAKF::VBAKF()
	: m_(0), P_(0,0), alpha_(0), beta_(0), Q_(0), A_(0,0), H_(0,0), rho_(0), iterations_(0)
{

}

void VBAKF::init(const Eigen::VectorXd& m0, const Eigen::MatrixXd& P0,
	const Eigen::VectorXd& alpha0, const Eigen::VectorXd& beta0,
	const Eigen::DiagonalMatrix<double, Eigen::Dynamic>& Q,
	const Eigen::SparseMatrix<double>& A, const Eigen::MatrixXd &B,
	const Eigen::SparseMatrix<double>& H,
	double rho, int iterations)
{
	if ((Q.diagonal().array() < 0.0).any()) throw std::invalid_argument("Q must be >= 0");
	if ((P0.diagonal().array() < 0.0).any()) throw std::invalid_argument("P0 must be >= 0");
	if ((alpha0.array() <= 0.0).any()) throw std::invalid_argument("alpha0 must be > 0");
	if ((beta0.array() <= 0.0).any()) throw std::invalid_argument("beta0 must be > 0");

	if (rho <= 0.0 || rho > 1.0) throw std::invalid_argument("rho must be > 0 and <= 1");
	if (iterations < 1) throw std::invalid_argument("iterations count must be >= 1");

	if (P0.rows() != P0.cols()) throw std::invalid_argument("P0 must be square");
	if (m0.size() != P0.rows()) throw std::invalid_argument("m0 size must match P0");
	if (A.rows() != A.cols()) throw std::invalid_argument("A must be square");
	if (A.rows() != m0.size()) throw std::invalid_argument("A size must match m0");
	if (Q.rows() != m0.size()) throw std::invalid_argument("Q size must match m0");

	if (alpha0.size() != H.rows()) throw std::invalid_argument("alpha0 size must match number of sensors");
	if (beta0.size() != H.rows()) throw std::invalid_argument("beta0 size must match number of sensors");

	m_ = m0;
	P_ = P0;
	alpha_ = alpha0;
	beta_ = beta0;
	Q_ = Q;
	A_ = A;
	B_ = B;
	H_ = H;
	rho_ = rho;
	iterations_ = iterations;
}

void VBAKF::update(const Eigen::VectorXd& measurement, const Eigen::VectorXd &u)
{
	Eigen::VectorXd m_pred = A_ * m_ + B_ * u;
	Eigen::MatrixXd P_pred = A_ * P_ * A_.transpose();
	P_pred.diagonal() += Q_.diagonal();

	Eigen::VectorXd alpha_pred = alpha_ * rho_;
	Eigen::VectorXd beta_pred = beta_ * rho_;

	Eigen::VectorXd alpha_new = alpha_pred.array() + 0.5;
	Eigen::VectorXd beta_iter = beta_pred;

	Eigen::VectorXd m_iter = m_pred;
	Eigen::MatrixXd P_iter = P_pred;


	for (int i = 0; i < iterations_; i++)
	{
		Eigen::VectorXd r_eff_vec = beta_iter.cwiseQuotient(alpha_new);
		Eigen::VectorXd residual;
		Eigen::VectorXd residual_iter;
		residual = measurement - H_ * m_pred;
		Eigen::MatrixXd S = H_ * P_pred * H_.transpose();
		S.diagonal() += r_eff_vec;

		Eigen::MatrixXd K = S.ldlt().solve(H_ * P_pred).transpose();
		m_iter = m_pred + K * residual;

		Eigen::MatrixXd I = Eigen::MatrixXd::Identity(P_pred.rows(), P_pred.cols());
		P_iter = (I - K * H_) * P_pred;

		residual_iter = measurement - H_ * m_iter;
		Eigen::VectorXd HPH_diag = (H_ * P_iter * H_.transpose()).diagonal();
		beta_iter = beta_pred + 0.5 * (residual_iter.cwiseProduct(residual_iter) + HPH_diag);
	}

	m_ = m_iter;
	P_ = P_iter;
	alpha_ = alpha_new;
	beta_ = beta_iter;
}

void VBAKF::update(const Eigen::VectorXd &measurement)
{
	update(measurement, Eigen::VectorXd::Zero(B_.cols()));
}

Eigen::DiagonalMatrix<double, Eigen::Dynamic> VBAKF::getEffectiveR()
{
	Eigen::VectorXd r_eff_vec = beta_.array() / alpha_.array();

	return Eigen::DiagonalMatrix<double, Eigen::Dynamic>(r_eff_vec);
}

Eigen::VectorXd VBAKF::getPosteriorMeanR()
{
	Eigen::VectorXd result(beta_.size());
	for (int i = 0; i < beta_.size(); i++)
	{
		if (alpha_[i] > 1.0)
		{
			result[i] = beta_[i] / (alpha_[i] - 1.0);
		}
		else
		{
			result[i] = beta_[i] / alpha_[i];
		}
	}

	return result;
}

Eigen::VectorXd VBAKF::getM()
{
	return m_;
}

Eigen::MatrixXd VBAKF::getP()
{
	return P_;
}
