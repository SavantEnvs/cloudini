// Compressed point cloud as the decoders read it: header (YAML or binary) followed by the V2-V7 chunk streams.
#include <cstddef>
#include <cstdint>
#include <exception>
#include <vector>

#include "cloudini_lib/cloudini.hpp"

// Memory budget of one execution for the output the caller allocates (decode() writes into a caller-sized buffer).
static constexpr uint64_t kMaxOutputBytes = 16ull << 20;

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  Cloudini::ConstBufferView view(data, size);
  Cloudini::EncodingInfo info;
  try {
    info = Cloudini::DecodeHeader(view);
  } catch (const std::exception&) {
    return -1;  // not a Cloudini header
  }
  const uint64_t total = uint64_t{info.width} * info.height * info.point_step;
  if (total > kMaxOutputBytes) {
    return -1;
  }
  std::vector<uint8_t> output(total);
  Cloudini::BufferView output_view(output.data(), output.size());
  try {
    Cloudini::PointcloudDecoder decoder;
    decoder.decode(info, view, output_view);
  } catch (const std::exception&) {
    // corrupted payload: the decoder reports it by throwing
  }
  return 0;
}
