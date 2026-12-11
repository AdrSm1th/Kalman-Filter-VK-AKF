#include "DataLoader.h"

#include <fstream>
#include <sstream>
#include <stdexcept>

std::vector<Measurement> loadMeasurements(const std::string &path,
   int sensorCount, int inputCount)
{
   std::ifstream file(path);

   if (!file.is_open())
   {
      throw std::runtime_error("Cannot open file: " + path);
   }

   std::vector<Measurement> measurements;

   std::string line;
   std::string value;

   if (!std::getline(file, line))
   {
      throw std::runtime_error("Empty CSV file");
   }

   int lineNumber = 1;

   while (std::getline(file, line))
   {
      lineNumber++;

      if (line.empty())
         continue;

      std::stringstream ss(line);

      Measurement measurement;

      measurement.y.resize(sensorCount);
      measurement.u.resize(inputCount);

      try
      {
         // Номер временного шага
         if (!std::getline(ss, value, ','))
            throw std::runtime_error("Missing step");

         // Время
         if (!std::getline(ss, value, ','))
            throw std::runtime_error("Missing time");

         measurement.time = std::stod(value);

         // Управляющие воздействия
         for (int i = 0; i < inputCount; i++)
         {
            if (!std::getline(ss, value, ','))
               throw std::runtime_error("Missing input");

            measurement.u(i) = std::stod(value);
         }

         // Показания датчиков
         for (int i = 0; i < sensorCount; i++)
         {
            if (!std::getline(ss, value, ','))
               throw std::runtime_error("Missing temperature");

            measurement.y(i) = std::stod(value);
         }

         if (std::getline(ss, value, ','))
            throw std::runtime_error("Unexpected column");
      }
      catch (const std::exception &e)
      {
         throw std::runtime_error(
            "CSV error at line " +
            std::to_string(lineNumber) +
            ": " + e.what()
         );
      }

      if (!measurements.empty() &&
         measurement.time <= measurements.back().time)
      {
         throw std::runtime_error(
            "Invalid timestamp at line " +
            std::to_string(lineNumber)
         );
      }

      measurements.push_back(measurement);
   }

   return measurements;
}