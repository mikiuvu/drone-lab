/** @brief 对同一批真实 PPM 对比旧门限与倾斜靶板门限。 */
#include "companion/vision.hpp"
#include <filesystem>
#include <iostream>
#include <map>
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  companion::CameraConfig camera;
  camera.fx_px = camera.fy_px = 320;
  camera.cx_px = 319.5; camera.cy_px = 179.5;
  camera.strip_center_separation_m = .116;
  companion::ArmorDetectionConfig old_config;
  old_config.enemy_color = companion::ArmorColor::Blue;
  auto corrected = old_config; corrected.max_pair_aspect = 6;
  unsigned frames=0, old_hits=0, hits=0, recovered=0;
  std::map<std::string, unsigned> reasons;
  for (const auto& file : std::filesystem::directory_iterator(argv[1])) {
    if (file.path().extension() != ".ppm") continue;
    auto image = companion::readPpm(file.path().string());
    if (!image) continue;
    const auto before = companion::detectArmorStrips(*image, camera, old_config);
    const auto after = companion::detectArmorStrips(*image, camera, corrected);
    ++frames; old_hits += before.valid; hits += after.valid;
    ++reasons[after.rejection_reason];
    if (!before.valid && after.valid) {
      ++recovered;
      std::cout << "recovered " << file.path().filename() << " aspect="
                << before.max_observed_pair_aspect << " strips=" << before.accepted_strips << std::endl;
    }
  }
  std::cout << "frames=" << frames << " old_hits=" << old_hits << " hits=" << hits
            << " recovered=" << recovered << std::endl;
  for (const auto& [reason, count] : reasons) std::cout << reason << '=' << count << std::endl;
  return frames ? 0 : 1;
}
