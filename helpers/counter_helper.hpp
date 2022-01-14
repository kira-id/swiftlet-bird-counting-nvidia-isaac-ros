/*
 * counter_helper.h
 *
 *  Created on: May 15, 2021
 *      Author: radoxpi
 */

#ifndef SRC_HELPERS_COUNTER_HELPER_H_
#define SRC_HELPERS_COUNTER_HELPER_H_

#include <iostream>
#include <map>
#include <vector>

enum in_out {in, out, neither};

class SiPintarCounter {

private:
  float in_angle;  // in radian
  float out_angle;  // in radian
  float angle_threshold;  // in radian
  float distance_threshold;  // in radian
  int n_frame_before_check;

public:
  unsigned count_in = 0;
  unsigned count_out = 0;

  SiPintarCounter(
    float in_angle, float out_angle, float angle_threshold, float distance_threshold, int n_frame_before_check);

  in_out classify_in_out_from_path(std::vector<std::pair<float, float>> path_tracker);

  void increment_in_out_from_path(std::vector<std::pair<float, float>> path_tracker);
};

#endif /* SRC_HELPERS_COUNTER_HELPER_H_ */
