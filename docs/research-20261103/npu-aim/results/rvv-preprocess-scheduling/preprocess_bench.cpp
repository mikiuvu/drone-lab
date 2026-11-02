#include "npu_armor_decode.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::uint64_t HashBytes(const std::uint8_t *data, std::size_t bytes) {
  std::uint64_t hash = 1469598103934665603ULL;
  for (std::size_t index = 0; index < bytes; ++index) {
    hash ^= data[index];
    hash *= 1099511628211ULL;
  }
  return hash;
}

int ParseInt(const char *text, int minimum, int maximum, const char *name) {
  char *end = nullptr;
  const long value = std::strtol(text, &end, 10);
  if (text[0] == '\0' || end == nullptr || *end != '\0' || value < minimum ||
      value > maximum) {
    throw std::invalid_argument(std::string("invalid ") + name);
  }
  return static_cast<int>(value);
}

}  // namespace

int main(int argc, char **argv) {
  try {
    std::string label;
    int iterations = 500;
    int warmup = 20;
    for (int index = 1; index < argc; ++index) {
      const std::string argument = argv[index];
      if (argument == "--label" && index + 1 < argc) {
        label = argv[++index];
      } else if (argument == "--iterations" && index + 1 < argc) {
        iterations = ParseInt(argv[++index], 1, 10000, "iterations");
      } else if (argument == "--warmup" && index + 1 < argc) {
        warmup = ParseInt(argv[++index], 0, 1000, "warmup");
      } else {
        std::cerr << "usage: " << argv[0]
                  << " --label NAME [--iterations N] [--warmup N]\n";
        return 2;
      }
    }
    if (label.empty()) {
      std::cerr << "--label is required\n";
      return 2;
    }

    constexpr int kWidth = 640;
    constexpr int kHeight = 480;
    const std::size_t pixels =
        static_cast<std::size_t>(kWidth) * kHeight;
    std::vector<std::uint8_t> rgb(pixels * 3U);
    std::uint64_t state = 0x9E3779B97F4A7C15ULL;
    for (std::size_t index = 0; index < rgb.size(); ++index) {
      state ^= state >> 12;
      state ^= state << 25;
      state ^= state >> 27;
      rgb[index] = static_cast<std::uint8_t>((state * 2685821657736338717ULL) >>
                                             56);
    }
    for (std::size_t value = 0; value < 256; ++value) {
      rgb[value * 3U] = static_cast<std::uint8_t>(value);
      rgb[value * 3U + 1U] = static_cast<std::uint8_t>(255U - value);
      rgb[value * 3U + 2U] =
          static_cast<std::uint8_t>((value * 197U) & 0xFFU);
    }

    const drone_sim::research::ArmorImage image{
        rgb.data(), kWidth, kHeight};
    const auto box =
        drone_sim::research::armorLetterbox(image, kWidth, kHeight);
    std::vector<std::uint16_t> output(pixels * 3U);
    std::uint64_t sink = 0;
    const auto invoke = [&] {
      if (!drone_sim::research::writeArmorInputRgbBf16To(
              image, box, output.data(), output.size())) {
        throw std::runtime_error("writeArmorInputRgbBf16To failed");
      }
      sink ^= output[static_cast<std::size_t>(sink) % output.size()];
    };

    for (int index = 0; index < warmup; ++index)
      invoke();

    std::vector<double> samples_ms;
    samples_ms.reserve(static_cast<std::size_t>(iterations));
    for (int index = 0; index < iterations; ++index) {
      const auto begin = std::chrono::steady_clock::now();
      invoke();
      const auto end = std::chrono::steady_clock::now();
      samples_ms.push_back(
          std::chrono::duration<double, std::milli>(end - begin).count());
    }

    std::sort(samples_ms.begin(), samples_ms.end());
    double sum = 0.0;
    for (double sample : samples_ms)
      sum += sample;
    const auto percentile = [&](double fraction) {
      return samples_ms[static_cast<std::size_t>(
          fraction * static_cast<double>(samples_ms.size() - 1U))];
    };
    const auto *output_bytes =
        reinterpret_cast<const std::uint8_t *>(output.data());
    std::cout << "label=" << label << '\n'
              << "iterations=" << iterations << '\n'
              << "warmup=" << warmup << '\n'
              << "mean_ms=" << (sum / samples_ms.size()) << '\n'
              << "p50_ms=" << percentile(0.50) << '\n'
              << "p95_ms=" << percentile(0.95) << '\n'
              << "p99_ms=" << percentile(0.99) << '\n'
              << "max_ms=" << samples_ms.back() << '\n'
              << "output_fnv1a=" << HashBytes(output_bytes, output.size() * 2U)
              << '\n'
              << "sink=" << sink << '\n';
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "error: " << error.what() << '\n';
    return 1;
  }
}
