// ROS 2 CDR messages: sensor_msgs/PointCloud2 and point_cloud_interfaces/CompressedPointCloud2.
#include <cstddef>
#include <cstdint>
#include <exception>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_lib/ros_msg_utils.hpp"

// Memory budget of one execution for the cloud the converters allocate from the declared size.
static constexpr uint64_t kMaxCloudBytes = 32ull << 20;

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  cloudini_ros::RosPointCloud2 pc;
  try {
    pc = cloudini_ros::getDeserializedPointCloudMessage(Cloudini::ConstBufferView(data, size));
  } catch (const std::exception&) {
    return -1;  // not a PointCloud2 message
  }
  const uint64_t declared = uint64_t{pc.width} * pc.height * pc.point_step;
  if (declared > kMaxCloudBytes) {
    return -1;
  }
  try {
    (void)cloudini_ros::toEncodingInfo(pc);
    std::vector<uint8_t> raw;
    cloudini_ros::convertCompressedCloudToPointCloud2(pc, raw);
  } catch (const std::exception&) {
  }
  try {
    // the other direction: compress what the message says it holds
    std::vector<uint8_t> compressed;
    cloudini_ros::convertPointCloud2ToCompressedCloud(pc, cloudini_ros::toEncodingInfo(pc), compressed);
  } catch (const std::exception&) {
  }
  return 0;
}
