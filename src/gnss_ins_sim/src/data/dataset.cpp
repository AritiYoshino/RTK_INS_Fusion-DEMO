#include "gnss_ins_sim/data/dataset.hpp"

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace gnss_ins_sim
{
using Eigen::Vector3d;

template<typename Sample>
void validate_times(const std::vector<Sample> & samples, const std::string & path,
                    const std::string & label);

std::vector<double> parse_row(const std::string & line, const std::size_t expected_columns,
                              const std::string & path, const std::size_t line_number)
{
  std::istringstream stream(line);
  std::vector<double> row;
  double value = 0.0;
  while (stream >> value) {
    if (!std::isfinite(value)) {
      throw std::runtime_error(path + ":" + std::to_string(line_number) + " contains a non-finite value");
    }
    row.push_back(value);
  }
  if (row.empty()) {
    return row;
  }
  if (row.size() != expected_columns) {
    throw std::runtime_error(path + ":" + std::to_string(line_number) + " must have " +
                             std::to_string(expected_columns) + " columns");
  }
  return row;
}

std::vector<ImuSample> read_imu(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open IMU file: " + path);
  }
  std::vector<ImuSample> samples;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(file, line)) {
    ++line_number;
    const auto row = parse_row(line, 7, path, line_number);
    if (row.empty()) {
      continue;
    }
    samples.push_back({row[0], {row[1], row[2], row[3]}, {row[4], row[5], row[6]}});
  }
  validate_times(samples, path, "IMU");
  return samples;
}

std::vector<GnssSample> read_gnss(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open GNSS file: " + path);
  }
  std::vector<GnssSample> samples;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(file, line)) {
    ++line_number;
    const auto row = parse_row(line, 7, path, line_number);
    if (row.empty()) {
      continue;
    }
    if (row[4] <= 0.0 || row[5] <= 0.0 || row[6] <= 0.0) {
      throw std::runtime_error(path + ":" + std::to_string(line_number) +
                               " GNSS standard deviations must be positive");
    }
    samples.push_back({row[0], row[1], row[2], row[3], {row[4], row[5], row[6]}});
  }
  validate_times(samples, path, "GNSS");
  return samples;
}

std::vector<TruthSample> read_truth(const std::string & path)
{
  std::vector<TruthSample> samples;
  if (path.empty()) {
    return samples;
  }
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open truth file: " + path);
  }
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(file, line)) {
    ++line_number;
    const auto row = parse_row(line, 11, path, line_number);
    if (row.empty()) {
      continue;
    }
    samples.push_back({row[1], row[2], row[3], row[4],
                       {row[5], row[6], row[7]}, {row[8], row[9], row[10]}});
  }
  if (!samples.empty()) {
    validate_times(samples, path, "truth");
  }
  return samples;
}

template<typename Sample>
void validate_times(const std::vector<Sample> & samples, const std::string & path,
                    const std::string & label)
{
  if (samples.size() < 2) {
    throw std::runtime_error(label + " file must contain at least two rows: " + path);
  }
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (samples[i].time <= samples[i - 1].time) {
      throw std::runtime_error(label + " timestamps must be strictly increasing: " + path);
    }
  }
}


}  // namespace gnss_ins_sim
