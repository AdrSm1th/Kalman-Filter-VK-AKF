#pragma once

#include <Eigen/Sparse>
#include <Eigen/Dense>

class KalmanFilter
{
public:
	KalmanFilter(const Eigen::VectorXd &m0, const Eigen::MatrixXd &P0, double Q,
		const Eigen::VectorXd &R, const Eigen::SparseMatrix<double> &A,
		const Eigen::MatrixXd &B, const Eigen::SparseMatrix<double> &H);

	KalmanFilter();

	void init(const Eigen::VectorXd &m0, const Eigen::MatrixXd &P0,
		double Q, const Eigen::VectorXd &R, const Eigen::SparseMatrix<double> &A,
		const Eigen::MatrixXd &B, const Eigen::SparseMatrix<double> &H);

	void update(const Eigen::VectorXd &measurement, const Eigen::VectorXd &u);
	void update(const Eigen::VectorXd &measurement);

	Eigen::VectorXd getM() const noexcept;
	Eigen::MatrixXd getP() const noexcept;

private:
	Eigen::VectorXd m_;
	Eigen::MatrixXd P_;
	Eigen::VectorXd R_;
	Eigen::DiagonalMatrix<double, Eigen::Dynamic> Q_;
	Eigen::SparseMatrix<double> A_;
	Eigen::MatrixXd B_;
	Eigen::SparseMatrix<double> H_;
};