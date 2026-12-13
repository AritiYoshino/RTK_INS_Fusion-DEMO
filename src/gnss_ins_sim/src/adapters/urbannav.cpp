#include "gnss_ins_sim/adapters/urbannav.hpp"

#include <json/json.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>

namespace gnss_ins_sim
{
namespace
{
std::string normalize_satellite(std::string sv)
{
  sv.erase(std::remove_if(sv.begin(), sv.end(), [](unsigned char c) {return std::isspace(c);}), sv.end());
  if (sv.size() == 2 && sv[0] == 'G') {
    sv.insert(1, 1, '0');
  }
  return sv;
}

Json::Value parse_json(const std::string & text)
{
  Json::CharReaderBuilder builder;
  builder["collectComments"] = false;
  const std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value value;
  std::string errors;
  if (!reader->parse(text.data(), text.data() + text.size(), &value, &errors)) {
    throw std::runtime_error("invalid UrbanNav JSON message: " + errors);
  }
  return value;
}

double fixed_number(const std::string & line, std::size_t offset, std::size_t width)
{
  if (offset >= line.size()) {
    return 0.0;
  }
  std::string text = line.substr(offset, width);
  std::replace(text.begin(), text.end(), 'D', 'E');
  std::replace(text.begin(), text.end(), 'd', 'E');
  const auto first = text.find_first_not_of(" \t");
  if (first == std::string::npos) {
    return 0.0;
  }
  return std::stod(text.substr(first));
}

int days_from_civil(int year, unsigned month, unsigned day)
{
  year -= month <= 2;
  const int era = (year >= 0 ? year : year - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(year - era * 400);
  const unsigned doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + static_cast<int>(doe) - 719468;
}

double toc_gps_seconds(const std::string & first_line)
{
  int year = 0, month = 0, day = 0, hour = 0, minute = 0;
  double second = 0.0;
  if (std::sscanf(first_line.c_str() + std::min<std::size_t>(3, first_line.size()),
      "%d %d %d %d %d %lf", &year, &month, &day, &hour, &minute, &second) != 6)
  {
    return 0.0;
  }
  const int gps_epoch_days = days_from_civil(1980, 1, 6);
  const int calendar_days = days_from_civil(year, static_cast<unsigned>(month), static_cast<unsigned>(day));
  return static_cast<double>(calendar_days - gps_epoch_days) * 86400.0 +
         hour * 3600.0 + minute * 60.0 + second;
}

std::optional<double> observation(const Json::Value & observations, const std::string & key)
{
  const auto & item = observations[key];
  if (item.isObject() && item["value"].isNumeric()) {
    const double value = item["value"].asDouble();
    if (std::isfinite(value)) {return value;}
  }
  return std::nullopt;
}

std::optional<double> phase_cycles(const Json::Value & observations, const std::string & key)
{
  auto cycles = observation(observations, key);
  if (!cycles || *cycles == 0.0 || std::abs(*cycles) > 1e10) {return std::nullopt;}
  const auto & lli = observations[key]["lli"];
  // RINEX: bit 0 = loss of lock, bit 1 = half-cycle ambiguity.
  if (!lli.isNull()) {
    const auto text = lli.asString();
    if (text.size() != 1 || text[0] < '0' || text[0] > '7' || ((text[0] - '0') & 3)) {
      return std::nullopt;
    }
  }
  return cycles;
}
}  // namespace

std::vector<GpsEphemeris> parse_gps_ephemerides(const std::string & json)
{
  const Json::Value root = parse_json(json);
  const auto & records = root["rinex_record"];
  if (!records.isArray() || records.size() < 8) {return {};}
  const std::string satellite = normalize_satellite(root.get("satellite", "").asString());
  if (satellite.size() != 3 || satellite[0] != 'G') {return {};}
  std::array<double, 31> fields{};
  fields[0] = fixed_number(records[0].asString(), 23, 19);
  fields[1] = fixed_number(records[0].asString(), 42, 19);
  fields[2] = fixed_number(records[0].asString(), 61, 19);
  std::size_t index = 3;
  for (Json::ArrayIndex row = 1; row < 8; ++row) {
    const std::string line = records[row].asString();
    for (int col = 0; col < 4 && index < fields.size(); ++col, ++index) {
      fields[index] = fixed_number(line, static_cast<std::size_t>(4 + col * 19), 19);
    }
  }
  if (!std::all_of(fields.begin(), fields.end(), [](double v) {return std::isfinite(v);}) ||
    fields[21] < 0.0 || fields[21] > std::numeric_limits<int>::max())
  {
    return {};
  }
  GpsEphemeris eph;
  eph.satellite = satellite;
  eph.toc_gps_s = toc_gps_seconds(records[0].asString());
  eph.af0 = fields[0]; eph.af1 = fields[1]; eph.af2 = fields[2];
  eph.iode = fields[3]; eph.crs = fields[4]; eph.delta_n = fields[5]; eph.mean_anomaly = fields[6];
  eph.cuc = fields[7]; eph.eccentricity = fields[8]; eph.cus = fields[9]; eph.sqrt_a = fields[10];
  eph.toe = fields[11]; eph.cic = fields[12]; eph.omega0 = fields[13]; eph.cis = fields[14];
  eph.inclination0 = fields[15]; eph.crc = fields[16]; eph.argument_perigee = fields[17];
  eph.omega_dot = fields[18]; eph.inclination_dot = fields[19];
  eph.week = static_cast<int>(fields[21]);
  eph.tgd = fields[25];
  if (eph.week == 0 && root["gps_week"].isInt()) {eph.week = root["gps_week"].asInt();}
  if (fields[24] != 0.0 || !(eph.sqrt_a > 4000.0 && eph.sqrt_a < 6000.0 &&
    eph.eccentricity >= 0.0 && eph.eccentricity < 1.0 && eph.week > 0 && eph.toc_gps_s > 0.0))
  {
    return {};
  }
  return {eph};
}

UrbanNavEpoch parse_gps_observations(const std::string & json,
                                     const GpsEphemerisMap & ephemerides)
{
  const Json::Value root = parse_json(json);
  UrbanNavEpoch epoch;
  epoch.gps_time_s = root.get("gps_time", 0.0).asDouble();
  if (!std::isfinite(epoch.gps_time_s) || epoch.gps_time_s <= 0.0) {
    throw std::invalid_argument("invalid gps_time");
  }
  if (root["bag_time"].isNumeric()) {epoch.bag_time_s = root["bag_time"].asDouble();}
  const auto & satellites = root["satellites"];
  if (!satellites.isArray()) {return epoch;}
  for (const auto & satellite : satellites) {
    const std::string sv = normalize_satellite(satellite.get("sv", "").asString());
    if (sv.size() != 3 || sv[0] != 'G') {continue;}
    const auto & obs = satellite["observations"];
    std::string signal;
    std::optional<double> code;
    for (const char * suffix : {"1C", "1W", "1P", "1X", "1S", "1L"}) {
      signal = suffix;
      code = observation(obs, "C" + signal);
      if (code && *code > 1.0e6 && *code < 5.0e7) {break;}
      code.reset();
    }
    if (!code) {continue;}
    GpsRangeMeasurement measurement;
    measurement.satellite = sv;
    measurement.signal = signal;
    measurement.pseudorange_m = *code;
    measurement.cn0_dbhz = observation(obs, "S" + signal).value_or(0.0);
    const auto doppler = observation(obs, "D" + signal);
    if (doppler && std::abs(*doppler) < 10000.0) {
      measurement.range_rate_mps = -kGpsL1Wavelength * *doppler;
    }
    if (const auto phase = phase_cycles(obs, "L" + signal)) {
      measurement.phase_m = *phase * kGpsL1Wavelength;
      for (const char * second : {"L2W", "L2X", "L2L"}) {
        if (const auto l2 = phase_cycles(obs, second)) {
          measurement.secondary_signal = second;
          measurement.geometry_free_m = *measurement.phase_m - *l2 * kGpsL2Wavelength;
          break;
        }
      }
    }
    if (apply_ephemeris(ephemerides, epoch.gps_time_s, measurement)) {
      epoch.measurements.push_back(std::move(measurement));
    }
  }
  return epoch;
}
}  // namespace gnss_ins_sim
