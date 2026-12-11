#include "ModelIdentification.h"

#include <vector>

#include "Measurement.h"

void ModelParameters::identifyModel(const std::vector<Measurement> &measurements,
   int nX, int nY, int heatZone, int trainSteps) {
   int n = nX * nY;

   Eigen::MatrixXd D(n * trainSteps, 2);
   Eigen::VectorXd z(n * trainSteps);

   for (int k = 0; k < trainSteps; k++)
   {
      const auto &current = measurements[k];
      const auto &next = measurements[k + 1];

      double dt = next.time - current.time;

      double u = next.u(0);

      for (int i = 0; i < nX; i++)
      {
         for (int j = 0; j < nY; j++)
         {
            int index = i * nY + j;

            double T = current.y(index);

            double heatFlow = 0.0;

            if (i > 0)
               heatFlow += current.y(index - nY) - T;

            if (i + 1 < nX)
               heatFlow += current.y(index + nY) - T;

            if (j > 0)
               heatFlow += current.y(index - 1) - T;

            if (j + 1 < nY)
               heatFlow += current.y(index + 1) - T;

            double heating = index == heatZone ? u : 0.0;

            double derivative = (next.y(index) - T) / dt;

            int row = k * n + index;
            D(row, 0) = heatFlow;
            D(row, 1) = heating;

            z(row) = derivative;
         }
      }
   }

   Eigen::Vector2d theta =
      D.colPivHouseholderQr().solve(z);

   a = theta(0);
   b = theta(1);
}