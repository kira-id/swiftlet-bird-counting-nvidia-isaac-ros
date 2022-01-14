/*
Copyright (c) 2018, NVIDIA CORPORATION. All rights reserved.

NVIDIA CORPORATION and its licensors retain all intellectual property
and proprietary rights in and to this software, related documentation
and any modifications thereto. Any use, reproduction, disclosure or
distribution of this software and related documentation without an express
license agreement from NVIDIA CORPORATION is strictly prohibited.
*/
#pragma once

#include "engine/alice/alice_codelet.hpp"
#include "engine/core/image/image.hpp"
#include "messages/image.capnp.h"
#include "messages/ping.capnp.h"

#include <opencv2/core/mat.hpp>
#include <opencv2/video/background_segm.hpp>

namespace isaac {

// This codelet computes the Sobel Gradient of an image using OpenCV
class EventMaker : public alice::Codelet {
private:
  cv::Ptr<cv::BackgroundSubtractorMOG2> pBackSub = nullptr;
  bool start_flag = true;

  int cur_bgs_history = 0;
  int cur_bgs_varthreshold = 0;
public:
  void start() override;
  void tick() override;

  // Input color image
  ISAAC_PROTO_RX(ImageProto, input_image);

  // Output background substraction image
  ISAAC_PROTO_TX(ImageProto, bgs_image);

  // Output beginning of the frame sequence
  ISAAC_PROTO_TX(PingProto, beginning_of_frame_sequence);

  // OpenCV kernel size for the Gaussian Blur, per OpenCV should be 1, 3, 5 or 7
  ISAAC_PARAM(int, blur_kernel_size, 5);
  ISAAC_PARAM(int, blur_iteration, 3);

  // Parameters for Background Subtraction
  ISAAC_PARAM(int, bgs_history, 300);
  ISAAC_PARAM(double, bgs_varthreshold, 30);

  // Give threshold to process the frame (the percentage of pixels that are considered foreground)
  ISAAC_PARAM(double, process_threshold, 1e-3);

};

}  // namespace isaac

ISAAC_ALICE_REGISTER_CODELET(isaac::EventMaker);
