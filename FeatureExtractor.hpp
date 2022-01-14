#pragma once

#include <iostream>

#include "engine/alice/alice_codelet.hpp"
#include "engine/core/tensor/tensor.hpp"
#include "engine/core/image/image.hpp"
#include "messages/image.capnp.h"
#include "messages/ping.capnp.h"
#include "messages/tensor.capnp.h"


namespace isaac {

class FeatureExtractor : public alice::Codelet {
private:
  uint features_dim;
  std::vector<float> slice_for_feature;
public:
  void start() override;
  void tick() override;

  ISAAC_PROTO_RX(ImageProto, input_image);
  ISAAC_PROTO_RX(ImageProto, bgs_image);
  ISAAC_PROTO_RX(PingProto, beginning_of_frame_sequence);

  // Output features annotated image
  ISAAC_PROTO_TX(ImageProto, features_image);
  ISAAC_PROTO_TX(TensorProto, features);

  // Parameters
  ISAAC_PARAM(int, features_slices_n, 8);
  ISAAC_PARAM(double, br_min_area_ratio, 1e-3);
  ISAAC_PARAM(double, main_confidence_val, 0.9);
  ISAAC_PARAM(double, nms_threshold, 0.45);
  ISAAC_PARAM(double, confidence_threshold, 0.5);
};
  
}  // namespace isaac

ISAAC_ALICE_REGISTER_CODELET(isaac::FeatureExtractor);
