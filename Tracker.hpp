
#pragma once

#include <ctime>

#include "engine/alice/alice_codelet.hpp"
#include "engine/core/tensor/tensor.hpp"
#include "engine/core/image/image.hpp"
#include "messages/image.capnp.h"
#include "messages/ping.capnp.h"
#include "messages/tensor.capnp.h"

#include "helpers/Hungarian.hpp"
#include "helpers/counter_helper.hpp"
#include "common_definitions.hpp"

namespace isaac {

class Tracker : public alice::Codelet {
private:
  int max_encounter_value = 0;
  int nextObjectID = 0;

  // array of <ID, count> ... to see how many times an object has been on frame
  std::map<int, int> encounter_counter;

  // map of <ID : feature, RNN state>
  std::map<int, std::pair<std::vector<float>, std::vector<float>>> frame_storage;

  // make buffer for path tracking <ID, vector of features>
  std::map<int, std::vector<std::pair<float, float>>> path_keeper;

  std::unique_ptr<SiPintarCounter> sipintar_counter = nullptr;
  HungarianAlgorithm HungAlgo;

  time_t curr_publish_data_timestamp;
protected:
  void register_object_state(std::vector<float> feature);
  std::vector<std::pair<float, float>> get_path_keeper(int obj_id);
  uint get_count_in();
  uint get_count_out();
  std::map<int, std::pair<int, int>> get_frame_storage();

public:
  void start() override;
  void tick() override;
  void stop() override;

  ISAAC_PROTO_RX(TensorProto, features);
  ISAAC_PROTO_RX(ImageProto, input_image);

  ISAAC_PROTO_TX(PingProto, count_in);
  ISAAC_PROTO_TX(PingProto, count_out);

  // Output track annotated image
  ISAAC_PROTO_TX(ImageProto, tracked_image);

  ISAAC_PARAM(int, intermediate_features_unit, 1024);
  ISAAC_PARAM(float, max_centroid_distance_ratio, 0.5);  /// range [0, inf]

  ISAAC_PARAM(int, max_encounter_value, 60);  // maximum of a bird's appearance in a frame counts before getting decremented (meaning it is gone)
  ISAAC_PARAM(float, in_out_angle_in, MATH_PI / 2.0);  // angle of the bird's direction of movement
  ISAAC_PARAM(float, in_out_angle_out, -MATH_PI / 2.0);  // angle of the bird's direction of movement
  ISAAC_PARAM(float, in_out_angle_threshold, 0.5);
  ISAAC_PARAM(float, in_out_distance_threshold, 0.2);
  ISAAC_PARAM(int, in_out_frame_before_to_check, 30); // check several frame before as the beginning of calculation

  ISAAC_PARAM(float, out_of_scope_distance, 0.4);
  ISAAC_PARAM(int, max_id, 1000);
};

}

ISAAC_ALICE_REGISTER_CODELET(isaac::Tracker);
