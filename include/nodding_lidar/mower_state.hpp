/** @file
 * @brief Unoの草刈り状態CSVを検証し、可変抵抗入力とPWM設定値を取り出す。
 */
#pragma once

#include <cstdio>
#include <string>

namespace nodding_lidar {

/** @brief 草刈り状態。PWMは8 bit設定値であり、回転・電流の実測値ではない。 */
struct MowerState
{
  unsigned long device_time_ms;  ///< Uno起動後時刻 [ms]。32 bitで折り返す。
  unsigned int command;  ///< A0から換算した指令、または期限処理後のROS指令 [0, 255]。
  unsigned int volume_adc;  ///< A0の直近のADC値 [0, 1023]。
  unsigned int volume_pwm_limit;  ///< 可変抵抗によるPWM上限 [0, 191]。
  unsigned int applied_pwm;  ///< D5へ設定したPWM値 [0, 191]。
  unsigned int command_timed_out;  ///< 有効指令が500 ms以上途絶えた場合1、それ以外0。
  bool potentiometer_control;  ///< trueなら可変抵抗による直接操作。
  unsigned int waiting_for_minimum;  ///< 起動後の最小位置確認待ちで1。
};

/**
 * @brief 草刈り状態行を解析し、指令元と各値を検証する。
 * @param line Mは末尾が指令の期限切れ、Pは末尾が最小位置待ち。間の5項目は共通。
 * @param state 成功時に解析値を格納する。失敗時は変更しない。
 * @return 形式と値域が正しい場合true。不正な行はfalse。
 */
inline bool parse_mower_state(const std::string & line, MowerState & state)
{
  const bool potentiometer = line.rfind("P,", 0) == 0;
  if ((!potentiometer && line.rfind("M,", 0) != 0) || line.size() > 36) {
    return false;
  }
  for (size_t i = 2; i < line.size(); ++i) {
    if ((line[i] < '0' || line[i] > '9') && line[i] != ',') {
      return false;
    }
  }
  // 各フィールドを最大10桁に制限し、整数変換のオーバーフローを避ける。
  size_t digits = 0;
  for (size_t i = 2; i < line.size(); ++i) {
    digits = line[i] == ',' ? 0 : digits + 1;
    if (digits > 10) {return false;}
  }
  unsigned long long t = 0, command = 0, adc = 0, limit = 0, pwm = 0, flag = 0;
  char trailing = '\0';
  if (std::sscanf(line.c_str() + 2, "%llu,%llu,%llu,%llu,%llu,%llu%c",
      &t, &command, &adc, &limit, &pwm, &flag, &trailing) != 6 ||
    t > 4294967295UL || command > 255 || adc > 1023 || limit > 191 ||
    pwm > 191 || flag > 1)
  {
    return false;
  }
  state = {static_cast<unsigned long>(t), static_cast<unsigned int>(command),
    static_cast<unsigned int>(adc),
    static_cast<unsigned int>(limit), static_cast<unsigned int>(pwm),
    potentiometer ? 0U : static_cast<unsigned int>(flag), potentiometer,
    potentiometer ? static_cast<unsigned int>(flag) : 0U};
  return true;
}
}  // namespace nodding_lidar
