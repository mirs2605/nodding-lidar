/** @file scan_core.hpp
 * @brief スキャン取得時刻、サーボ補間、測距点の投影をROS非依存で計算する。
 * 時刻は同じ時計の秒[s]、長さはm、角度はrad。機器やTFへアクセスしない。
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include "nodding_lidar/geometry.hpp"

namespace nodding_lidar
{
/** @brief サーボ観測。stamp[s]、position[rad]、velocity[rad/s]。 */
struct ServoSample
{
  double stamp{0.0};
  double position{0.0};
  double velocity{0.0};
};

/** @brief スキャン開始時刻start[s]と、取得時間duration[s]。 */
struct ScanTiming {double start; double duration;};

/**
 * @brief 計測時間とヘッダの意味からスキャン開始時刻を求める。
 * @param stamp ヘッダ時刻[s]。
 * @param scan_time センサのスキャン時間[s]。非有限値・非正値なら既定時間を使う。
 * @param increment 測距点間の時間[s]。有限の正値の場合、increment*countも考慮する。
 * @param count 測距点数。
 * @param fallback 既定の取得時間[s]。有限かつ0以上であること。
 * @param stamp_is_end stampが取得終了を表す場合true。
 * @return 開始時刻と取得時間。stampは有限値であること。
 */
inline ScanTiming scan_timing(
  double stamp, double scan_time, double increment,
  std::size_t count, double fallback, bool stamp_is_end)
{
  double duration = std::isfinite(scan_time) && scan_time > 0.0 ? scan_time : fallback;
  if (std::isfinite(increment) && increment > 0.0) {
    duration = std::max(duration, increment * static_cast<double>(count));
  }
  return {stamp_is_end ? stamp - duration : stamp, duration};
}

/**
 * @brief 配列上の測距点の取得時刻[s]を返す。
 * @param start スキャン開始時刻[s]。
 * @param index 測距点の添字。countより小さいこと。
 * @param increment 点間時間[s]。非有限値・非正値ならduration/countで補う。
 * @param duration スキャン取得時間[s]。有限かつ0以上。
 * @param count 測距点数。1以上。
 * @return 測距点の取得時刻[s]。
 */
inline double beam_time(
  double start, std::size_t index, double increment,
  double duration, std::size_t count)
{
  const double step = std::isfinite(increment) && increment > 0.0 ? increment :
    duration / static_cast<double>(count);
  return start + static_cast<double>(index) * step;
}

/**
 * @brief 角度・角速度の時刻順履歴をHermite補間する。外挿はしない。
 * @param samples 時刻[s]が厳密に増加するサーボ観測。角度[rad]、角速度[rad/s]。
 * @param stamp 求める時刻[s]。
 * @param position 成功時の角度[rad]を格納する。
 * @return 履歴範囲外、区間が不正、計算結果が非有限ならfalse。
 */
inline bool interpolate_servo_angle(
  const std::deque<ServoSample> & samples, double stamp, double & position)
{
  if (samples.empty() || stamp < samples.front().stamp || stamp > samples.back().stamp) {
    return false;
  }
  if (stamp == samples.back().stamp) {
    position = samples.back().position;
    return true;
  }

  const auto right = std::upper_bound(
    samples.begin(), samples.end(), stamp,
    [](double t, const ServoSample & sample) {return t < sample.stamp;});
  if (right == samples.begin() || right == samples.end()) {
    return false;
  }
  const ServoSample & b = *right;
  const ServoSample & a = *std::prev(right);
  const double duration = b.stamp - a.stamp;
  if (duration <= 0.0) {
    return false;
  }
  const double u = (stamp - a.stamp) / duration;
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
  const double h10 = u3 - 2.0 * u2 + u;
  const double h01 = -2.0 * u3 + 3.0 * u2;
  const double h11 = u3 - u2;
  position = h00 * a.position + h10 * duration * a.velocity +
    h01 * b.position + h11 * duration * b.velocity;
  return std::isfinite(position);
}

/**
 * @brief 1測距点をサーボ固定側の座標へ投影する。
 * @param range 有効な測距距離[m]。
 * @param scan_angle スキャン面内の角度[rad]。
 * @param servo_angle Y軸右手系の首振り角度[rad]。
 * @param lidar_height 回転軸からセンサ原点までのオフセット[m]。
 * @return servo_link座標の点[m]。全引数は有限値であること。
 */
inline Vec3 project_beam(double range, double scan_angle, double servo_angle, double lidar_height)
{
  const Vec3 point{range * std::cos(scan_angle), range * std::sin(scan_angle), 0.0};
  return apply_pose(servo_to_lidar_pose(servo_angle, lidar_height), point);
}
}  // namespace nodding_lidar
