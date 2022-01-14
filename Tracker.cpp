////////////////////////////////////////////////////////////////////////////////
// Tracking functionalities
//
// Created on: May 9, 2021
// Copyright 2021 Samuel Matthew Koesnadi
//
// File path: src/helpers/tracker_helper.cpp
// Project name: walet-server
//
//
// This code is intended for commercial use. All rights reserved to the owner listed here.
// Redistribution and modification from third party are prohibited.
////////////////////////////////////////////////////////////////////////////////

#include "Tracker.hpp"

#include <iostream>
#include <vector>
#include <map>
#include <cmath>
#include <set>
#include <algorithm>
#include <iterator>
#include <future>
#include <thread>
#include <memory>
#include <utility>

#include "engine/core/assert.hpp"
#include "engine/gems/tensor/utils.hpp"
#include "engine/gems/image/conversions.hpp"
#include "engine/gems/image/utils.hpp"
#include "messages/camera.hpp"
#include "messages/math.hpp"
#include "messages/tensor.hpp"

#include "opencv2/highgui.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/core/types.hpp>

#include "utils.hpp"

using namespace std;
using namespace cv;

namespace isaac {

void Tracker::start() {
  max_encounter_value = get_max_encounter_value();
  const float in_out_angle_in = get_in_out_angle_in();
  const float in_out_angle_out = get_in_out_angle_out();
  const float in_out_angle_threshold = get_in_out_angle_threshold();
  const float in_out_distance_threshold = get_in_out_distance_threshold();
  const int in_out_frame_before_to_check = get_in_out_frame_before_to_check();

  sipintar_counter = make_unique<SiPintarCounter>(
    in_out_angle_in, in_out_angle_out, in_out_angle_threshold, in_out_distance_threshold, in_out_frame_before_to_check);

  curr_publish_data_timestamp = time(nullptr);

  tickOnMessage(rx_features());
}

void Tracker::stop() {
  sipintar_counter.reset();
}

void Tracker::register_object_state(vector<float> feature) {
  const int intermediate_features_unit = get_intermediate_features_unit();
  const int max_id = get_max_id();

  vector<float> zero_rnn_state(intermediate_features_unit);
  fill(zero_rnn_state.begin(), zero_rnn_state.end(), 0.0);

  frame_storage[nextObjectID] = {feature, zero_rnn_state};
  encounter_counter[nextObjectID] = 1;
  path_keeper[nextObjectID] = {};

  nextObjectID = (nextObjectID + 1) % max_id;
}

vector<pair<float, float>> Tracker::get_path_keeper(int obj_id) {
  return (path_keeper[obj_id]);
}

map<int, pair<int, int>> format_curr_object(
  map<int, pair<vector<float>, vector<float>>> frame_storage) {
  map<int, pair<int, int>> usable_object;

  for (auto const& frame_storage_element : frame_storage) {
    auto frame_key = frame_storage_element.first;
    auto frame_value = frame_storage_element.second;

    vector<float> feature = frame_value.first;
    usable_object[frame_key] = {feature[0] * RES_WIDTH, feature[1] * RES_HEIGHT};
  }

  return (usable_object);
}

map<int, pair<int, int>> Tracker::get_frame_storage() {
  return format_curr_object(frame_storage);
}

uint Tracker::get_count_in() {
  return (sipintar_counter->count_in);
}

uint Tracker::get_count_out() {
  return (sipintar_counter->count_out);
}

void Tracker::tick() {
  // const int intermediate_features_unit = get_intermediate_features_unit();
  const float max_centroid_distance_ratio = get_max_centroid_distance_ratio();
  const float out_of_scope_distance = get_out_of_scope_distance();
  bool ok;
  TensorConstView2f features_tensor;
  ok = FromProto(rx_features().getProto(), rx_features().buffers(), features_tensor);
  if (!ok) {
    reportFailure("Failed to deserialize the features");
    return;
  }

  ImageConstView3ub input_image;
  ok = FromProto(rx_input_image().getProto(), rx_input_image().buffers(), input_image);
  if (!ok) {
    reportFailure("Failed to deserialize the input image");
    return;
  }

  const size_t rows = input_image.rows();
  const size_t cols = input_image.cols();
  Mat ori_image =
      Mat(rows, cols, CV_8UC3,
              const_cast<void*>(static_cast<const void*>(input_image.data().pointer())));


  vector<vector<float>> curr_features;

  for (int i = 0; i < features_tensor.dimensions()[0]; i++) {
    vector<float> curr_feature;
    for (int j = 0; j < features_tensor.dimensions()[1]; j++) {
      curr_feature.push_back(features_tensor(i, j));
    }
    curr_features.push_back(curr_feature);
  }

  set<int> unique_original_left_keys;
  set<int> unique_original_right_keys;

  vector<WeightedBipartiteEdge> cost_edges;
  size_t frame_storage_size = frame_storage.size();

  vector<int> matching;
  map<int, int> matching_map;

  if (curr_features.size() && frame_storage_size) {
    for (auto const frame_storage_element : frame_storage) {
      vector<float> frame_storage_feature = frame_storage_element.second.first;
      int edge_left = frame_storage_element.first;

      for (size_t edge_right = 0; edge_right < curr_features.size(); edge_right++) {
        /// MODIFY DISTANCE WITH A SET OF RULE ///
        float centroid_distance = calc_distance(
          frame_storage_feature[0],
          frame_storage_feature[1],
          curr_features[edge_right][0],
          curr_features[edge_right][1]
        );

        float diameter = calc_distance(
          frame_storage_feature[0],
          frame_storage_feature[1],
          frame_storage_feature[2],
          frame_storage_feature[3]
        ) * 2.;

        /// IF CONDITION MATCHES, PUSH IT TO COST EDGES
        /// AND CALCULATE THE STATISTICS FOR FUTHER FILTERING
        if (centroid_distance <= max_centroid_distance_ratio * diameter) {
          cost_edges.push_back(WeightedBipartiteEdge(
            edge_left, edge_right, calc_distance(
                curr_features[edge_right], frame_storage_feature)));

          unique_original_left_keys.insert(edge_left);
          unique_original_right_keys.insert(edge_right);
        }
      }
    }

    /// REINDEX MATCHING CANDIDATES SO THE LEFT IS IN ORDER FROM 0... ///
    map<int,int> left_key_index_map;
    int i_left = 0;
    int unique_original_left_key_array[unique_original_left_keys.size()];
    for (auto unique_original_left_key = unique_original_left_keys.begin();
        unique_original_left_key != unique_original_left_keys.end(); i_left++, unique_original_left_key++) {
      left_key_index_map[*unique_original_left_key] = i_left;
      unique_original_left_key_array[i_left] = *unique_original_left_key;
    }
    for (auto &cost_edge : cost_edges) {
      cost_edge.left = left_key_index_map[cost_edge.left];
    }

    /// SOLVE MATCHING BY DISTANCE ///
    if (!cost_edges.empty()) {
      vector<vector<double>> costMatrix;
      int max_left = 0, max_right = 0;
      for (auto cost_edge : cost_edges) {
        max_left = max(max_left, cost_edge.left);
        max_right = max(max_right, cost_edge.right);
      }
      
      for (int i = 0; i <= max_left; i++) {
        vector<double> curr_row;
        for (int j = 0; j <= max_right; j++) {
          curr_row.push_back(std::numeric_limits<double>::max());
        }
        costMatrix.push_back(curr_row);
      }

      for (auto cost_edge : cost_edges) {
        costMatrix[cost_edge.left][cost_edge.right] = cost_edge.cost;
      }

      double cost = HungAlgo.Solve(costMatrix, matching);

      // TODO: make statistics of the cost
      cout << "Cost: " << cost << endl;
    }

    /// REINDEX MATCHING RESULT ///
    for (uint i_left = 0; i_left < matching.size(); i_left++) {
      matching_map[unique_original_left_key_array[i_left]] = matching[i_left];
    }
  }

  /// UPDATE FRAME STORAGE ///
  set<int> unique_matched_curr_feature_index;
  auto temp_frame_storage = frame_storage;
  for (auto const frame_storage_element : frame_storage) {
    auto id = frame_storage_element.first;
    auto frame_features = frame_storage_element.second;
  
    int curr_feature_i;
    auto& features = frame_features.first;

    auto found_it = matching_map.find(id);

    if (found_it == matching_map.end()) {
      curr_feature_i = -1;
    } else {
      curr_feature_i = found_it->second;
      unique_matched_curr_feature_index.insert(curr_feature_i);
    }

    bool to_delete = false;

    if (curr_feature_i == -1) {
      encounter_counter[id]--;
    } else {
      temp_frame_storage[id].first = curr_features[curr_feature_i];
      encounter_counter[id] = min(max_encounter_value, encounter_counter[id] + 1);
    }

    /// CHECK FOR OUT OF SCOPE FROM THE NEWLY UPDATED FRAME STORAGE ///
    bool out_of_scope = false;
    if (abs(features[0] - 0.5) > out_of_scope_distance
        || abs(features[1] - 0.5) > out_of_scope_distance
        || abs(features[2] - 0.5) > out_of_scope_distance
        || abs(features[3] - 0.5) > out_of_scope_distance
        || abs(features[4] - 0.5) > out_of_scope_distance
        || abs(features[5] - 0.5) > out_of_scope_distance
        ) {
      to_delete |= true;
      out_of_scope = true;
    }

    if (encounter_counter[id] <= 0) {
      to_delete |= true;
    }

    /// DELETE FRAME STORAGE OBJECT IF APPLIED ///
    if (to_delete) {
      if (out_of_scope) {
        /// COUNT BIRD IN AND OUT BEFORE DELETE ///
        sipintar_counter->increment_in_out_from_path(get_path_keeper(id));
      }

      temp_frame_storage.erase(id);
      encounter_counter.erase(id);
      path_keeper.erase(id);
    }
  }
  frame_storage = temp_frame_storage;

  /// REGISTER NEW OBJECT ///
  for (size_t i_curr_feature=0; i_curr_feature < curr_features.size(); i_curr_feature++) {
    if (unique_matched_curr_feature_index.find(i_curr_feature) == unique_matched_curr_feature_index.end()) {
      register_object_state(curr_features[i_curr_feature]);
    }
  }

  /// UPDATE TRACKING PATH ///
  for (auto const& frame_storage_element : frame_storage) {
    auto frame_key = frame_storage_element.first;
    auto frame_value = frame_storage_element.second;

    if (path_keeper[frame_key].size() > 10) {
        path_keeper[frame_key].erase(path_keeper[frame_key].begin());
    }

    /// TODO: change this to feature and handle it better
    vector<float> centroid = frame_value.first;
    path_keeper[frame_key].push_back(make_pair(centroid[0], centroid[1]));
  }

  // /// UPDATE NEXT STATE ///
  // for (auto& frame_storage_element : frame_storage) {
  //   auto& frame_value = frame_storage_element.second;

  //   frame_value.first = frame_value.first;
  //   frame_value.second = frame_value.second;

  //   // TODO: to predict the next movement
  //   // auto predicted_feature_rnn_state = tracking_model.predict(
  //   //     frame_value.first.data(), frame_value.second.data());
  //   // frame_value.first = predicted_feature_rnn_state.first;
  //   // frame_value.second = predicted_feature_rnn_state.second;
  // }

  // VISUALIZEs
  Image3ub tracked_image(rows, cols);
  Mat tracked_image_cv = Mat(rows, cols, CV_8UC3, static_cast<void*>(tracked_image.data().pointer()));
  ori_image.copyTo(tracked_image_cv);
  auto objects = get_frame_storage();
  for (auto const& feature: curr_features) {
    rectangle(
        tracked_image_cv,
        Point(feature[2] * RES_WIDTH, feature[3] * RES_HEIGHT),
        Point(feature[4] * RES_WIDTH, feature[5] * RES_HEIGHT),
        Scalar(0, 255, 0));
  }

  for (auto const obj: objects) {
    unsigned red = (obj.first * 2 + 2) % 256;
    unsigned blue = (obj.first * 1013 - 11) % 256;
    unsigned green = (obj.first * 10131013 + 13) % 256;

    circle(tracked_image_cv, Point(obj.second.first, obj.second.second), 1, Scalar(blue, green, red), -1);
    string ID = to_string(obj.first);
    putText(tracked_image_cv, ID + "\'", Point(obj.second.first - 10, obj.second.second - 10),
                FONT_HERSHEY_COMPLEX, 0.2, Scalar(blue, green, red), 1);

    //drawing the path
    int k = 1;
    vector<pair<float, float>> path_of_object_id = get_path_keeper(obj.first);

    for (unsigned i = 1; i < path_of_object_id.size(); i++) {
      int thickness = int(sqrt(float(k + 1)) * 2);
      line(tracked_image_cv,
        Point(path_of_object_id[i - 1].first * RES_WIDTH, path_of_object_id[i - 1].second * RES_HEIGHT),
        Point(path_of_object_id[i].first * RES_WIDTH, path_of_object_id[i].second * RES_HEIGHT),
        Scalar(blue, green, red), thickness);
      k += 1;
    }

    putText(tracked_image_cv, ID,
      Point(path_of_object_id[k - 1].first * RES_WIDTH, path_of_object_id[k - 1].second * RES_HEIGHT),
      FONT_HERSHEY_COMPLEX, 0.2, Scalar(blue, green, red), 1);
  }

  ToProto(std::move(tracked_image), tx_tracked_image().initProto(), tx_tracked_image().buffers());
  tx_tracked_image().publish(rx_input_image().acqtime());

  // post the count in and out. Check per hour
  if (difftime(curr_publish_data_timestamp, time(nullptr)) >= 3600) {
    uint count_in = get_count_in();
    uint count_out = get_count_out();

    if (count_in == 0) {
      auto output_count_in = tx_count_in().initProto();
      output_count_in.setMessage(
        to_string(get_count_in())
      );
      tx_count_in().publish(rx_input_image().acqtime());
    }

    if (count_out == 0) {
      auto output_count_out = tx_count_out().initProto();
      output_count_out.setMessage(
        to_string(get_count_out())
      );
      tx_count_out().publish(rx_input_image().acqtime());
    }
    
    sipintar_counter->count_in = 0;
    sipintar_counter->count_out = 0;
    curr_publish_data_timestamp = time(nullptr);
  }
}

}
