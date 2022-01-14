/*
Copyright (c) 2018, NVIDIA CORPORATION. All rights reserved.

NVIDIA CORPORATION and its licensors retain all intellectual property
and proprietary rights in and to this software, related documentation
and any modifications thereto. Any use, reproduction, disclosure or
distribution of this software and related documentation without an express
license agreement from NVIDIA CORPORATION is strictly prohibited.
*/
#include "EventMaker.hpp"

#include <iostream>
#include <memory>
#include <utility>

#include "engine/core/assert.hpp"
#include "engine/gems/image/conversions.hpp"
#include "engine/gems/image/utils.hpp"
#include "messages/camera.hpp"
#include "messages/math.hpp"

#include "opencv2/highgui.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include <opencv2/video/background_segm.hpp>

using namespace std;
using namespace cv;

namespace isaac {

void EventMaker::start() {
  tickOnMessage(rx_input_image());
}

void EventMaker::tick() {
  const int bgs_history = get_bgs_history();
  const double bgs_varthreshold = get_bgs_varthreshold();

  if (bgs_history != cur_bgs_history || bgs_varthreshold != cur_bgs_varthreshold) {
    cur_bgs_history = bgs_history;
    cur_bgs_varthreshold = bgs_varthreshold;

    pBackSub.release();
    pBackSub = cv::createBackgroundSubtractorMOG2(bgs_history, bgs_varthreshold, false);
  }

  const int blur_kernel_size = get_blur_kernel_size();
  const double process_threshold = get_process_threshold();

  switch (blur_kernel_size) {
    case 1:
    case 3:
    case 5:
    case 7:
      break;
    default:
      LOG_ERROR("Invalid Kernel size for the Gaussian Blur, Must be 1, 3, 5 or 7. Aborting.");
      return;
  }

  ImageConstView3ub input_image;
  bool ok = FromProto(rx_input_image().getProto(), rx_input_image().buffers(), input_image);
  if (!ok) {
    reportFailure("Failed to deserialize the input image");
    return;
  }

  const size_t rows = input_image.rows();
  const size_t cols = input_image.cols();
  Image1ub output_bgs_image(rows, cols);
  Mat image =
      Mat(rows, cols, CV_8UC3,
              const_cast<void*>(static_cast<const void*>(input_image.data().pointer())));
  Mat output_bgs_image_cv = Mat(rows, cols, CV_8U, static_cast<void*>(output_bgs_image.data().pointer()));

  /// 1. Preprocess image
  Mat gray_image;
  cvtColor(image, gray_image, COLOR_BGR2GRAY);
  GaussianBlur(gray_image, gray_image, Size(blur_kernel_size, blur_kernel_size), 0, 0, BORDER_DEFAULT);

  /// 2. update the background model of BGS
  pBackSub->apply(gray_image, output_bgs_image_cv);

  /// 3. dilate the fgMask
  const int blur_iteration = get_blur_iteration();
  morphologyEx(output_bgs_image_cv, output_bgs_image_cv, MORPH_DILATE,
    getStructuringElement(MORPH_CROSS, Size(blur_kernel_size, blur_kernel_size), Point(1,1)),
    Point(-1,-1), blur_iteration);

  morphologyEx(output_bgs_image_cv, output_bgs_image_cv, MORPH_ERODE,
    getStructuringElement(MORPH_CROSS, Size(blur_kernel_size, blur_kernel_size), Point(1,1)),
    Point(-1,-1), blur_iteration);

  // 2.1 Only deploy the bgs image if the changes pass the threshold
  double total_changed_pixels = sum(output_bgs_image_cv)[0] / 255. / (output_bgs_image_cv.rows * output_bgs_image_cv.cols);
  
  if (total_changed_pixels >= process_threshold) {
    auto output_beginning_of_frame_sequence = tx_beginning_of_frame_sequence().initProto();
    output_beginning_of_frame_sequence.setMessage(
      start_flag ? "BEGINNING_OF_FRAME_SEQUENCE" : "CONTINUE_OF_FRAME_SEQUENCE"
    );

    tx_beginning_of_frame_sequence().publish(rx_input_image().acqtime());
  
    start_flag = false;
  } else {
    if (start_flag == false) {
      auto output_beginning_of_frame_sequence = tx_beginning_of_frame_sequence().initProto();
      output_beginning_of_frame_sequence.setMessage(
        "END_OF_FRAME_SEQUENCE"
      );
      tx_beginning_of_frame_sequence().publish(rx_input_image().acqtime());
    }

    start_flag = true;
  }

  ToProto(std::move(output_bgs_image), tx_bgs_image().initProto(), tx_bgs_image().buffers());
  tx_bgs_image().publish(rx_input_image().acqtime());
}

}  // namespace isaac
