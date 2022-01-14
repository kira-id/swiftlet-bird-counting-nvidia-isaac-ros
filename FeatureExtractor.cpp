#include "FeatureExtractor.hpp"

#include <iostream>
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
#include "opencv2/dnn.hpp"

#include "common_definitions.hpp"

using namespace cv;
using namespace std;

namespace isaac {

/*
 * The contour has to be in the coordinate of croppedImg
 */
int generate_feature(vector<Point> in_contour, Mat in_img, Rect xywh,
    vector<float>& out_feature, vector<float> slice_for_feature) {
  int slices_n = slice_for_feature.size();
  tuple<float, float, float> degree_x_y[slices_n];
  for (int i = 0; i < slices_n; i++) {
    degree_x_y[i] = make_tuple(numeric_limits<float>::infinity(),
      numeric_limits<float>::infinity(), numeric_limits<float>::infinity());
  }

  vector<Point> fgMask_contour(in_contour);
  for (unsigned i = 0; i < fgMask_contour.size(); i++) {
    fgMask_contour[i].x -= xywh.tl().x;
    fgMask_contour[i].y -= xywh.tl().y;
  }

  Mat croppedImg(in_img);

  for (unsigned j = 0; j < fgMask_contour.size(); j++) {
    float contour_point_x = fgMask_contour[j].x - xywh.width / 2;
    float contour_point_y = fgMask_contour[j].y - xywh.height / 2;

    /// FIND RADIUS BASED ON SLICE ///
    float degree = atan2(contour_point_y, contour_point_x);
    degree = (degree < 0) ? (2 * MATH_PI - degree) : degree;

    /// GET ONLY THE CLOSEST CONTOUR POINT TO THE REFERENCE ANGLE ///
    for (int i = 0; i < slices_n; i++) {
      float dist_ref = slice_for_feature[i];
      float cur_degree = get<0>(degree_x_y[i]);
      if ((cur_degree == numeric_limits<float>::infinity()) || (abs(dist_ref - degree) < abs(dist_ref - cur_degree))) {
        degree_x_y[i] = make_tuple(degree, fgMask_contour[j].x, fgMask_contour[j].y);
      }
    }
  }

  /// FILL FEATURE ARRAY ///
  out_feature.push_back(xywh.tl().x + xywh.width / 2.);  // X center
  out_feature.push_back(xywh.tl().y + xywh.height / 2.);  // Y center
  out_feature.push_back(xywh.tl().x);  // X tl
  out_feature.push_back(xywh.tl().y);  // Y tl
  out_feature.push_back(xywh.br().x);  // X br
  out_feature.push_back(xywh.br().y);  // Y br

  for (int i = 0; i < slices_n; i++) {
    out_feature.push_back(get<1>(degree_x_y[i]));  // X
    out_feature.push_back(get<2>(degree_x_y[i]));
  }

  /// NORMALIZE VALUE BY WIDTH OR HEIGHT ///
  for (int i = 0; i < 6 + slices_n * 2; i++) {
    if (i % 2) {
      out_feature[i] = out_feature[i] / RES_HEIGHT;
    } else {
      out_feature[i] = out_feature[i] / RES_WIDTH;
    }
  }

  return (0);
}



void FeatureExtractor::start() {
  const int features_slices_n = get_features_slices_n();
  features_dim = 1 * 2 + 2 * 2 + features_slices_n * 2;

  // init the degree to capture for the feature
  for (int i = 0.; i < features_slices_n; i++) {
    slice_for_feature.push_back(
      (float) i * 2 * MATH_PI / features_slices_n);
  }

  tickOnMessage(rx_bgs_image());
  synchronize(rx_bgs_image(), rx_input_image());
}

void FeatureExtractor::tick() {
  bool ok;
  ImageConstView1ub bgs_image_view;
  ok = FromProto(rx_bgs_image().getProto(), rx_bgs_image().buffers(), bgs_image_view);
  if (!ok) {
    reportFailure("Failed to deserialize the bgs image");
    return;
  }

  ImageConstView3ub ori_image_view;
  ok = FromProto(rx_input_image().getProto(), rx_input_image().buffers(), ori_image_view);
  if (!ok) {
    reportFailure("Failed to deserialize the input image");
    return;
  }

  const size_t rows = bgs_image_view.rows();
  const size_t cols = bgs_image_view.cols();
  Mat bgs_image = Mat(
    rows, cols, CV_8UC1, const_cast<void*>(static_cast<const void*>(bgs_image_view.data().pointer())));
  Mat ori_image = Mat(
    rows, cols, CV_8UC3, const_cast<void*>(static_cast<const void*>(ori_image_view.data().pointer())));
  Mat x = bgs_image.clone();

  // Start extracting features

  vector<vector<Point>> fgMask_contours;
  vector<Rect> filtered_brs;
  vector<vector<Point>> filtered_contours;
  vector<Mat> filtered_imgs;
  vector<float> filtered_confidences;
  vector<int> nms_indices;

  vector<vector<float>> filtered_features;
  
  /// 4. find contours to find the mask and bounding box
  findContours(x, fgMask_contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

  /// 5. find the bounding rect and generate feature from it
  const double br_min_area_ratio = get_br_min_area_ratio();
  const double main_confidence_val = get_main_confidence_val();
  const double nms_threshold = get_nms_threshold();
  const double confidence_threshold = get_confidence_threshold();
  for (size_t i = 0; i < fgMask_contours.size(); ++i) {
    vector<Point> fgMask_contour = fgMask_contours[i];
    Rect xywh = boundingRect(fgMask_contour);
    if (xywh.area() < br_min_area_ratio * RES_WIDTH * RES_HEIGHT) {
      continue;
    } else {
      Mat croppedImg = ori_image(xywh);

      // store original data
      filtered_brs.push_back(xywh);
      filtered_contours.push_back(fgMask_contour);
      filtered_imgs.push_back(croppedImg);
      filtered_confidences.push_back(main_confidence_val);
    }
  }

  /// NMS THE BOUNDING BOXES ///
  dnn::NMSBoxes(filtered_brs, filtered_confidences, (float) confidence_threshold, (float) nms_threshold, nms_indices);

  /// GENERATE FEATURES ///
  for (int i : nms_indices) {
    vector<float> out_feature;
    generate_feature(filtered_contours[i], filtered_imgs[i], filtered_brs[i], out_feature, slice_for_feature);
    filtered_features.push_back(out_feature);
  }

  Image3ub features_image(rows, cols);
  Mat feature_image_cv = Mat(rows, cols, CV_8UC3, static_cast<void*>(features_image.data().pointer()));
  ori_image.copyTo(feature_image_cv);
  for (auto const& feature: filtered_features) {
    rectangle(
      feature_image_cv,
      Point(feature[2] * RES_WIDTH, feature[3] * RES_HEIGHT),
      Point(feature[4] * RES_WIDTH, feature[5] * RES_HEIGHT),
      Scalar(0, 255, 0));
  }
  ToProto(std::move(features_image), tx_features_image().initProto(), tx_features_image().buffers());
  tx_features_image().publish(rx_input_image().acqtime());

  // Output the features
  if (filtered_features.size() != 0) {
    Tensor2f filtered_features_tensor(filtered_features.size(), features_dim);
    for (uint i = 0; i < filtered_features.size(); i++) {
      for (uint j = 0; j < features_dim; j++) {
        filtered_features_tensor(i, j) = filtered_features[i][j];
      }
    }

    ToProto(std::move(filtered_features_tensor), tx_features().initProto(), tx_features().buffers());
    tx_features().publish(rx_input_image().acqtime());
  }
}

}
