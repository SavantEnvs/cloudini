// The YAML header of a compressed cloud, parsed on its own (EncodingInfoFromYAML) and round-tripped.
#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>
#include <string_view>

#include "cloudini_lib/cloudini.hpp"

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  Cloudini::EncodingInfo info;
  try {
    info = Cloudini::EncodingInfoFromYAML(std::string_view(reinterpret_cast<const char*>(data), size));
  } catch (const std::exception&) {
    return -1;
  }
  try {
    const std::string yaml = Cloudini::EncodingInfoToYAML(info);
    (void)Cloudini::EncodingInfoFromYAML(yaml);
  } catch (const std::exception&) {
  }
  return 0;
}
