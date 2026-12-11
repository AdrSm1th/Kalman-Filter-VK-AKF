#include "KalmanFilter.h"

#include <Eigen/Sparse>
#include <Eigen/Dense>

KalmanFilter::KalmanFilter(const Eigen::VectorXd &m0, const Eigen::MatrixXd &P0, double Q,
	const Eigen::VectorXd &R, const Eigen::SparseMatrix<double> &A,
	const Eigen::MatrixXd &B, const Eigen::SparseMatrix<double> &H)
	: m_(m0), P_(P0), R_(R), A_(A), B_(B), H_(H)
{
	Q_.resize(A.rows());
	Q_.diagonal().setConstant(Q);
}

KalmanFilter::KalmanFilter()
	: m_(0), P_(0, 0), Q_(0), R_(0)
{

}

void KalmanFilter::init(const Eigen::VectorXd &m0, const Eigen::MatrixXd &P0, double Q,
	const Eigen::VectorXd &R, const Eigen::SparseMatrix<double> &A,
	const Eigen::MatrixXd &B, const Eigen::SparseMatrix<double> &H)
{
	m_ = m0;
	P_ = P0;
	A_ = A;
	B_ = B;
	H_ = H;
	Q_.resize(A.rows());
	Q_.diagonal().setConstant(Q);
	R_ = R;
}

void KalmanFilter::update(const Eigen::VectorXd &measurement, const Eigen::VectorXd &u)
{
	m_ = A_ * m_ + B_ * u;

	Eigen::MatrixXd P = A_ * P_ * A_.transpose();

	P.diagonal() += Q_.diagonal();

	Eigen::VectorXd e = measurement - H_ * m_;
	Eigen::MatrixXd S = H_ * P * H_.transpose();
	S.diagonal() += R_;

	Eigen::MatrixXd Z = S.ldlt().solve(H_ * P);
	Eigen::MatrixXd K = Z.transpose();

	m_ = m_ + K * e;
	Eigen::MatrixXd I = Eigen::MatrixXd::Identity(A_.rows(), A_.cols());
	P_ = (I - K * H_) * P;
}

void KalmanFilter::update(const Eigen::VectorXd &measurement) 
{
	update(measurement, Eigen::VectorXd::Zero(B_.cols()));
}

Eigen::VectorXd KalmanFilter::getM() const noexcept { return m_; }
Eigen::MatrixXd KalmanFilter::getP() const noexcept { return P_; }