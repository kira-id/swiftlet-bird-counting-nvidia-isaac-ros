#include "ImageStorer.hpp"

#include <iostream>
#include <memory>
#include <utility>

#include "engine/core/assert.hpp"
#include "engine/gems/image/conversions.hpp"
#include "engine/gems/image/utils.hpp"
#include "messages/camera.hpp"
#include "messages/math.hpp"

#include <boost/filesystem.hpp>

#include "utils.hpp"
#include "common_definitions.hpp"

using namespace std;
using namespace cv;

namespace isaac {

void ImageStorer::start() {
  tickOnMessage(rx_beginning_of_frame_sequence());

  string storage_path = get_storage_path();

  // 1. Create the store dir if it doesn't exist
  if (boost::filesystem::create_directories(storage_path)) {
    LOG_INFO(("Created directory: " + storage_path).c_str());
  }
}

void ImageStorer::stop() {
  outputVideo_pointer->release();
  outputVideo_pointer.reset();
}

void ImageStorer::tick() {
  const string beginning_of_frame_sequence = rx_beginning_of_frame_sequence().getProto().getMessage();
  
  string storage_path = get_storage_path();
  double max_size_megabytes = get_max_size_megabytes();

  // 1. Check directory size if it is still possible to store images
  double directory_size = count_directory_size(storage_path);

  // cout << "Directory size: " << directory_size << endl;

  // create video file variable if this is the beginning
  if (beginning_of_frame_sequence == "BEGINNING_OF_FRAME_SEQUENCE" || outputVideo_pointer == nullptr) {
    // Delete folder if it is too big
    if (directory_size > max_size_megabytes) {
      LOG_INFO(("Deleting directory: " + storage_path).c_str());
      boost::filesystem::remove_all(storage_path);
      boost::filesystem::create_directories(storage_path);
    }

    // TODO: what if the directory is already full in the process of writing.

    boost::filesystem::path storage_path_dir (storage_path);
    boost::filesystem::path video_file_path (
      storage_path_dir / (
      "video_" + to_string(rx_beginning_of_frame_sequence().acqtime()) + ".avi"));
    
    outputVideo_pointer.reset();
    outputVideo_pointer = make_unique<VideoWriter>(
      video_file_path.string(), VideoWriter::fourcc('X','V','I','D'), 
      60, Size(RES_WIDTH, RES_HEIGHT));

  } else if (beginning_of_frame_sequence == "CONTINUE_OF_FRAME_SEQUENCE") {
    ImageConstView3ub input_image;

    FromProto(rx_input_image().getProto(), rx_input_image().buffers(), input_image);
    
    const size_t rows = input_image.rows();
    const size_t cols = input_image.cols();

    if (rows == 0 || cols == 0) {
      LOG_ERROR("ImageStorer: received empty image");
      return;
    }

    Mat input_image_cv = Mat(
      rows, cols, CV_8UC3, const_cast<void*>(static_cast<const void*>(input_image.data().pointer()))
    );

    cvtColor(input_image_cv, input_image_cv, COLOR_BGR2RGB);

    // cout << '\n' << "ImageStorer: received image of size " << rows << "x" << cols << '\n';

    // 2. Save the image to mp4
    outputVideo_pointer->write(input_image_cv);
  } else if (beginning_of_frame_sequence == "END_OF_FRAME_SEQUENCE") {
    // store the existing video writer first before allocating new one
    if (outputVideo_pointer) {
      outputVideo_pointer->release();
    }
  }
}

} // namespace isaac
