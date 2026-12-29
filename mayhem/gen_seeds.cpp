// One-off generator of the committed seeds (not part of the build): small clouds written by the project's own
// encoder, for the decode / yaml / ros targets. Usage: gen_seeds <dds_message.bin> <outdir>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "cloudini_lib/ros_msg_utils.hpp"

using namespace Cloudini;

static void save(const std::string& path, const std::vector<uint8_t>& bytes) {
  std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
}

int main(int argc, char** argv) {
  if (argc < 3) return 1;
  const std::string out = argv[2];
  std::mt19937 rng(7);
  // XYZ + intensity (float32) + ring (uint16) + stamp (float64), 24 bytes, 16 x 24 organized scan
  EncodingInfo base;
  base.fields = {{"x", 0, FieldType::FLOAT32, 0.01f},     {"y", 4, FieldType::FLOAT32, 0.01f},
                 {"z", 8, FieldType::FLOAT32, 0.01f},     {"intensity", 12, FieldType::FLOAT32, 0.1f},
                 {"ring", 16, FieldType::UINT16, std::nullopt}, {"stamp", 18, FieldType::FLOAT64, std::nullopt}};
  base.point_step = 26;
  base.width = 24;
  base.height = 16;
  std::vector<uint8_t> cloud(size_t{base.width} * base.height * base.point_step);
  for (uint32_t i = 0; i < base.width * base.height; ++i) {
    uint8_t* p = cloud.data() + i * base.point_step;
    const float xyz[4] = {float(i % 24) * 0.5f, float(i / 24) * 0.25f, float(rng() % 100) * 0.01f, float(rng() % 255)};
    const uint16_t ring = i / 24;
    const double stamp = 1.0e9 + i * 1.0e-4;
    memcpy(p, xyz, 16);
    memcpy(p + 16, &ring, 2);
    memcpy(p + 18, &stamp, 8);
  }
  int n = 0;
  for (int version : {2, 3, 4, 5, 6, 7}) {
    for (auto comp : {CompressionOption::NONE, CompressionOption::LZ4, CompressionOption::ZSTD}) {
      for (auto opt : {EncodingOptions::LOSSY, EncodingOptions::LOSSLESS, EncodingOptions::NONE}) {
        if (opt != EncodingOptions::LOSSY && comp != CompressionOption::ZSTD) continue;
        EncodingInfo info = base;
        info.version = version;
        info.compression_opt = comp;
        info.encoding_opt = opt;
        info.use_threads = false;
        PointcloudEncoder enc(info);
        if (version == 7) enc.setLidarModel(1);
        std::vector<uint8_t> msg;
        enc.encode(ConstBufferView(cloud.data(), cloud.size()), msg);
        save(out + "/decode_v" + std::to_string(version) + "_" + std::to_string(n++) + ".bin", msg);
      }
    }
  }
  for (int version : {5, 6}) {
    EncodingInfo info = base;
    info.version = version;
    info.use_threads = false;
    std::vector<uint8_t> bin;
    EncodeHeader(info, bin, HeaderEncoding::BINARY);
    save(out + "/header_binary_v" + std::to_string(version) + ".bin", bin);
    save(out + "/yaml_v" + std::to_string(version) + ".txt", [&] {
      const std::string y = EncodingInfoToYAML(info);
      return std::vector<uint8_t>(y.begin(), y.end());
    }());
  }
  // ROS messages: the first points of the sample cloud, raw and compressed
  std::ifstream file(argv[1], std::ios::binary);
  const std::vector<uint8_t> dds{std::istreambuf_iterator<char>(file), {}};
  auto pc = cloudini_ros::getDeserializedPointCloudMessage(ConstBufferView(dds.data(), dds.size()));
  pc.width = 64;
  pc.height = 1;
  pc.row_step = pc.width * pc.point_step;
  pc.data = ConstBufferView(pc.data.data(), size_t{pc.width} * pc.point_step);
  std::vector<uint8_t> compressed;
  cloudini_ros::convertPointCloud2ToCompressedCloud(pc, cloudini_ros::toEncodingInfo(pc), compressed);
  save(out + "/ros_compressed.bin", compressed);
  auto cpc = cloudini_ros::getDeserializedPointCloudMessage(ConstBufferView(compressed.data(), compressed.size()));
  std::vector<uint8_t> raw;
  cloudini_ros::convertCompressedCloudToPointCloud2(cpc, raw);
  save(out + "/ros_pointcloud2.bin", raw);
  return 0;
}
