// Encoder -> decoder: the input picks the EncodingInfo (version 2-7, options, fields, lidar model) and supplies the
// point data; the clouds the encoder writes must always decode (every encoder version, threaded or not).
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "cloudini_lib/cloudini.hpp"

namespace {
constexpr const char* kNames[] = {"x", "y", "z", "intensity", "ring", "range", "t", "time"};
constexpr size_t kTypeSizes[] = {0, 1, 1, 2, 2, 4, 4, 4, 8, 8, 8};  // by FieldType
}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  constexpr size_t kControl = 8;
  if (size < kControl) {
    return -1;
  }
  Cloudini::EncodingInfo info;
  info.version = 2 + data[0] % 6;  // 2..7
  info.encoding_opt = static_cast<Cloudini::EncodingOptions>(data[1] % 3);
  info.compression_opt = static_cast<Cloudini::CompressionOption>(data[2] % 3);
  const int lidar_model = info.version >= 6 ? data[3] % 3 : 0;  // setLidarModel needs version 6 (cloudini.hpp)
  const size_t num_fields = 1 + data[4] % 8;
  info.use_threads = (data[5] & 1) != 0;
  info.width = 1 + data[6] % 64;
  info.height = 1 + data[7] % 8;
  size_t pos = kControl;
  uint32_t offset = 0;
  for (size_t i = 0; i < num_fields; ++i) {
    const uint8_t type_byte = pos < size ? data[pos++] : 0;
    const uint8_t res_byte = pos < size ? data[pos++] : 0;
    Cloudini::PointField field;
    field.name = kNames[i];
    field.type = static_cast<Cloudini::FieldType>(1 + type_byte % 10);
    field.offset = offset;
    if (res_byte != 0) {
      field.resolution = res_byte / 1000.0f;
    }
    offset += kTypeSizes[static_cast<size_t>(field.type)];
    info.fields.push_back(field);
  }
  info.point_step = offset;
  // the point data is the rest of the input, repeated to fill the cloud
  std::vector<uint8_t> cloud(size_t{info.width} * info.height * info.point_step);
  const size_t have = size - std::min(pos, size);
  for (size_t i = 0; i < cloud.size(); ++i) {
    cloud[i] = have ? data[pos + i % have] : 0;
  }

  Cloudini::PointcloudEncoder encoder(info);
  if (lidar_model != 0) {
    encoder.setLidarModel(lidar_model);
  }
  std::vector<uint8_t> compressed;
  encoder.encode(Cloudini::ConstBufferView(cloud.data(), cloud.size()), compressed);

  Cloudini::ConstBufferView view(compressed.data(), compressed.size());
  const Cloudini::EncodingInfo decoded_info = Cloudini::DecodeHeader(view);
  if (decoded_info.width != info.width || decoded_info.height != info.height ||
      decoded_info.point_step != info.point_step) {
    abort();  // the header does not say what was encoded
  }
  std::vector<uint8_t> decoded;
  Cloudini::PointcloudDecoder decoder;
  decoder.decode(decoded_info, view, decoded);
  if (decoded.size() != cloud.size()) {
    abort();
  }
  return 0;
}
