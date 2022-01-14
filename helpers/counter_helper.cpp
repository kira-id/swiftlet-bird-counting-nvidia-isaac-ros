/*
 * counter_helper.cpp
 *
 *  Created on: May 15, 2021
 *      Author: radoxpi
 */

#include "counter_helper.hpp"
#include "../utils.hpp"

using namespace std;


SiPintarCounter::SiPintarCounter(
  float in_angle, float out_angle, float angle_threshold, float distance_threshold, int n_frame_before_check) :
    in_angle(in_angle),
    out_angle(out_angle),
    angle_threshold(angle_threshold),
    distance_threshold(distance_threshold),
    n_frame_before_check(n_frame_before_check) {}

in_out SiPintarCounter::classify_in_out_from_path(vector<pair<float, float>> path_tracker) {
  auto end_point = path_tracker[path_tracker.size() - 1];

  int begin_index = path_tracker.size() - n_frame_before_check;
  auto begin_point = path_tracker[max(0, begin_index)];

  float change_radius = calc_distance(
    begin_point.first, begin_point.second, end_point.first, end_point.second);

  float change_angle = atan2(
    (end_point.second - begin_point.second), (end_point.first - begin_point.first));

  if (abs(change_radius) >= distance_threshold) {
    if (abs(change_angle - out_angle) <= angle_threshold) {
      return (in_out::out);
    } else if (abs(change_angle - in_angle) <= angle_threshold) {
      return (in_out::in);
    }
  }
  return (in_out::neither);
}

void SiPintarCounter::increment_in_out_from_path(vector<pair<float, float>> path_tracker) {
  in_out state_in_out = classify_in_out_from_path(path_tracker);

  /// TODO: create limit for count_in and count_out
  switch (state_in_out) {
    case (in_out::in): {
      count_in++;
      break;
    }
    case (in_out::out): {
      count_out++;
      break;
    }
    default: {
      break;
    }
  }
}
