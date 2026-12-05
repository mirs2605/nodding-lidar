/** @file
 * @brief 草刈り状態CSVの値域、欠損、余分なデータと不正入力の排除を検証する。
 */
#include <cassert>
#include "nodding_lidar/mower_state.hpp"

int main()
{
  nodding_lidar::MowerState state{};
  assert(nodding_lidar::parse_mower_state("M,50,255,512,95,95,0", state));
  assert(state.device_time_ms == 50 && state.command == 255 && state.volume_adc == 512);
  assert(state.volume_pwm_limit == 95 && state.applied_pwm == 95);
  assert(state.command_timed_out == 0);
  assert(nodding_lidar::parse_mower_state("M,4294967295,0,1023,191,0,1", state));
  assert(state.command_timed_out == 1 && state.applied_pwm == 0);
  assert(!state.potentiometer_control && state.waiting_for_minimum == 0);

  for (const char * invalid : {
      "50,90.0000,0.0000", "M,50,255,512,95,95", "M,50,255,512,95,95,0,1",
      "M,50,-1,512,95,95,0", "M,50,256,512,95,95,0", "M,50,0,1024,95,95,0",
      "M,50,0,0,192,0,0", "M,50,0,0,0,192,0", "M,50,0,0,0,0,2",
      "M,50,0,0,0,0,0x", "M,50, 0,0,0,0,0", "M,50,,0,0,0,0",
      "M,4294967296,0,0,0,0,0", "M,0,99999999999999999999,0,0,0,0",
      "P,50,0,0,0,0,2", "P,50,0,0,0,0", "X,50,0,0,0,0,0"})
  {
    assert(!nodding_lidar::parse_mower_state(invalid, state));
    assert(state.device_time_ms == 4294967295UL && state.command_timed_out == 1);
  }
  assert(nodding_lidar::parse_mower_state("P,50,255,1023,191,0,1", state));
  assert(state.potentiometer_control && state.waiting_for_minimum == 1);
  assert(state.command_timed_out == 0 && state.applied_pwm == 0);
  assert(nodding_lidar::parse_mower_state("P,100,127,512,95,95,0", state));
  assert(state.potentiometer_control && state.waiting_for_minimum == 0);
  assert(state.volume_adc == 512 && state.applied_pwm == 95);
}
