// A matemática do gnss_odometry, só com a biblioteca padrão: conversão do fix em metros,
// posição da base a partir da antena, variâncias e o filtro de saltos do estado.
#ifndef FTL_LOCALIZATION__GNSS_MATH_HPP_
#define FTL_LOCALIZATION__GNSS_MATH_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <tuple>
#include <utility>

namespace ftl_localization
{

struct Quaternion
{
  double x, y, z, w;
};

struct Vec3
{
  double x, y, z;
};

struct Variances
{
  double east, north, up;
};

// Metros por grau de latitude e de longitude no WGS84 (mesma série do geo.py).
inline std::pair<double, double> metres_per_degree(double lat_deg)
{
  const double phi = lat_deg * M_PI / 180.0;
  const double per_lat = 111132.92 - 559.82 * std::cos(2 * phi) + 1.175 * std::cos(4 * phi);
  const double per_lon = 111412.84 * std::cos(phi) - 93.5 * std::cos(3 * phi);
  return {per_lat, per_lon};
}

// Metros leste/norte a partir de um datum, em terra plana.
class LocalFrame
{
public:
  LocalFrame(double lat0, double lon0)
  : lat0_(lat0), lon0_(lon0)
  {
    std::tie(per_lat_, per_lon_) = metres_per_degree(lat0);
  }

  std::pair<double, double> to_enu(double lat, double lon) const
  {
    return {(lon - lon0_) * per_lon_, (lat - lat0_) * per_lat_};
  }

private:
  double lat0_, lon0_, per_lat_{0.0}, per_lon_{0.0};
};

inline double yaw_from_quaternion(const Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// O fix tem solução (status >= STATUS_FIX = 0) e coordenadas utilizáveis.
inline bool valid_fix(int8_t status, double lat, double lon)
{
  if (status < 0) {
    return false;
  }
  if (!(std::isfinite(lat) && std::isfinite(lon))) {
    return false;
  }
  return !(lat == 0.0 && lon == 0.0);
}

// Gira o vetor v pelo quaternion q: v' = v + 2w (q x v) + 2 q x (q x v).
inline Vec3 rotate(const Quaternion & q, const Vec3 & v)
{
  const double cx = q.y * v.z - q.z * v.y;
  const double cy = q.z * v.x - q.x * v.z;
  const double cz = q.x * v.y - q.y * v.x;
  const double ccx = q.y * cz - q.z * cy;
  const double ccy = q.z * cx - q.x * cz;
  const double ccz = q.x * cy - q.y * cx;
  return {v.x + 2.0 * (q.w * cx + ccx), v.y + 2.0 * (q.w * cy + ccy),
    v.z + 2.0 * (q.w * cz + ccz)};
}

// Posição da base: a da antena menos o braço de alavanca girado pela atitude completa.
inline std::pair<double, double> base_position(
  const std::pair<double, double> & antenna, const Quaternion & attitude, const Vec3 & lever)
{
  const Vec3 d = rotate(attitude, lever);
  return {antenna.first - d.x, antenna.second - d.y};
}

// Variâncias do fix quando a covariância é conhecida e não nula; senão as de sigma_h e sigma_v.
inline Variances horizontal_variances(
  const std::array<double, 9> & cov, uint8_t covariance_type, double sigma_h, double sigma_v)
{
  const bool known = covariance_type != 0;  // COVARIANCE_TYPE_UNKNOWN
  if (known && cov[0] > 0.0 && cov[4] > 0.0) {
    return {cov[0], cov[4], std::max(cov[8], 1e-6)};
  }
  return {sigma_h * sigma_h, sigma_h * sigma_h, sigma_v * sigma_v};
}

// Descarta amostras isoladas do estado que pedem uma velocidade impossível.
class StepGate
{
public:
  explicit StepGate(double max_speed = 20.0, int max_drops = 10)
  : max_speed_(max_speed), max_drops_(max_drops) {}

  void clear()
  {
    last_.reset();
    drops_ = 0;
  }

  bool accept(double t, double x, double y)
  {
    if (!(std::isfinite(x) && std::isfinite(y))) {
      return false;
    }
    if (last_ && drops_ < max_drops_) {
      const double step = std::hypot(x - last_->x, y - last_->y);
      if (step > max_speed_ * std::max(t - last_->t, 0.05)) {
        ++drops_;
        return false;
      }
    }
    last_ = Sample{t, x, y};
    drops_ = 0;
    return true;
  }

private:
  struct Sample
  {
    double t, x, y;
  };
  double max_speed_;
  int max_drops_;
  std::optional<Sample> last_;
  int drops_{0};
};

}  // namespace ftl_localization

#endif  // FTL_LOCALIZATION__GNSS_MATH_HPP_
