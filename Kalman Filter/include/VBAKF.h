#pragma once

#include <Eigen/Sparse>
#include <Eigen/Dense>

class VBAKF
{
public:
	VBAKF(const Eigen::VectorXd &m0, const Eigen::MatrixXd &P0, 
		const Eigen::VectorXd &alpha0, const Eigen::VectorXd &beta0,
		const Eigen::DiagonalMatrix<double, Eigen::Dynamic> &Q, 
		const Eigen::SparseMatrix<double> &A, const Eigen::MatrixXd &B,
		const Eigen::SparseMatrix<double> &H,
		double rho, int iterations);
	VBAKF();
	void init(const Eigen::VectorXd &m0, const Eigen::MatrixXd &P0,
		const Eigen::VectorXd &alpha0, const Eigen::VectorXd &beta0,
		const Eigen::DiagonalMatrix<double, Eigen::Dynamic> &Q, 
		const Eigen::SparseMatrix<double>& A, const Eigen::MatrixXd &B,
		const Eigen::SparseMatrix<double>& H,
		double rho, int iterations);

	void update(const Eigen::VectorXd &measurement, const Eigen::VectorXd &u);
	void update(const Eigen::VectorXd &measurement);

	Eigen::DiagonalMatrix<double, Eigen::Dynamic> getEffectiveR();
	Eigen::VectorXd getPosteriorMeanR();

	Eigen::VectorXd getM();
	Eigen::MatrixXd getP();
	
private:
	Eigen::VectorXd m_;
	Eigen::MatrixXd P_;
	Eigen::VectorXd alpha_;
	Eigen::VectorXd beta_;
	Eigen::DiagonalMatrix<double, Eigen::Dynamic> Q_;
	Eigen::SparseMatrix<double> A_;
	Eigen::MatrixXd B_;
	Eigen::SparseMatrix<double> H_;
	double rho_;
	int iterations_;
};

