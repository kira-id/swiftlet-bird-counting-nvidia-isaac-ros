
/*
Menyimpan gampar di SD card jikala ada perubahan signifikan di tahap Background Substractor.
*/

#pragma once

#include "engine/alice/alice_codelet.hpp"
#include "engine/core/image/image.hpp"
#include "messages/image.capnp.h"
#include "messages/ping.capnp.h"

#include "opencv2/highgui.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"


namespace isaac {

class ImageStorer : public alice::Codelet {
private:
  std::unique_ptr<cv::VideoWriter> outputVideo_pointer = nullptr;
public:
  void start() override;
  void tick() override;
  void stop() override;

  // Inputs
  ISAAC_PROTO_RX(ImageProto, input_image);
  ISAAC_PROTO_RX(PingProto, beginning_of_frame_sequence);

  // Parameters
  ISAAC_PARAM(std::string, storage_path, "/home/waletadmin/walet/data/");
  ISAAC_PARAM(double, max_size_megabytes, 10000);
};

}  // namespace isaac

ISAAC_ALICE_REGISTER_CODELET(isaac::ImageStorer);
