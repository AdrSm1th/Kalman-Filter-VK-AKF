#pragma once

class VBAKF
{
public:
	VBAKF(double m0, double P0, double alpha0, double beta0, double Q, double rho, int iterations);
	VBAKF();
	void init(double m0, double P0, double alpha0, double beta0, double Q, double rho, int iterations);
	void update(double measurement);

	double getEffectiveR();
	double getPosteriorMeanR();

	double getM();
	double getP();
	
private:
	double m_;
	double P_;
	double alpha_;
	double beta_;
	double Q_;
	double rho_;
	int iterations_;
};

