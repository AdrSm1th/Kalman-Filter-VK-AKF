#include "ModelIdentification.h"

#include <vector>

#include "Measurement.h"

void ModelParameters::identifyModel(const std::vector<Measurement> &measurements,
   int nX, int nY, int trainSteps) {
   int n = nX * nY;

   Eigen::MatrixXd D = Eigen::MatrixXd::Zero(n * trainSteps, n + 1);
   Eigen::VectorXd z(n * trainSteps);

   for (int k = 0; k < trainSteps; k++)
   {
      const auto &current = measurements[k];
      const auto &next = measurements[k + 1];

      double dt = next.time - current.time;

      double u = next.u(0);

      for (int k = 0; k < trainSteps; k++)
      {
         const auto &current = measurements[k];
         const auto &next = measurements[k + 1];

         double dt = next.time - current.time;
         double u = next.u(0);

         for (int index = 0; index < n; index++)
         {
            int i = index / nY;
            int j = index % nY;

            double Ti = current.y(index);
            double heatFlow = 0.0;

            if (i > 0)
               heatFlow += current.y(index - nY) - Ti;

            if (i < nX - 1)
               heatFlow += current.y(index + nY) - Ti;

            if (j > 0)
               heatFlow += current.y(index - 1) - Ti;

            if (j < nY - 1)
               heatFlow += current.y(index + 1) - Ti;

            int row = k * n + index;

            D(row, 0) = heatFlow;
            D(row, index + 1) = u;

            z(row) = (next.y(index) - Ti) / dt;
         }
      }
   }

   Eigen::VectorXd theta =
      D.colPivHouseholderQr().solve(z);

   a = theta(0);
   b = theta.tail(n);
}