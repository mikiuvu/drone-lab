/**
 * @file terrain_index.hpp
 * @brief 预建地形索引的路径解析与启动期完整性校验。
 *
 * 地图 JSON 用 terrain_index_file 声明预建索引（RMTMAP1 紧凑地形）。取值相对
 * terrain_triangles_file 的父目录，绝对路径按原值使用。索引旁必须有
 * <索引文件名>.manifest.json，记录源与索引的字节数和 FNV-1a 64 指纹。
 * 校验只读 manifest 与这两个文件，不读工具源码，也不在运行时重建。FNV-1a 64 是非密码学
 * 指纹，只用于一致性核对，不构成安全承诺；工具依赖的 SHA-256 由离线构建脚本负责。
 */
#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <nlohmann/json.hpp>

namespace companion {
namespace terrain_index {

// FNV-1a 64：offset basis 14695981039346656037，prime 1099511628211。
constexpr uint64_t kFnvOffsetBasis = 14695981039346656037ull;
constexpr uint64_t kFnvPrime = 1099511628211ull;
constexpr int kManifestSchema = 1;
constexpr const char* kBuilderId = "simulation/build_terrain_index.py";
constexpr const char* kManifestSuffix = ".manifest.json";

/**
 * @brief 一个文件的字节数与流式 FNV-1a 64 指纹。
 */
struct Fingerprint {
  uint64_t bytes{0};
  uint64_t fnv1a64{kFnvOffsetBasis};
};

/**
 * @brief 把指纹写成 manifest 使用的固定 16 位小写十六进制。
 */
inline std::string Hex64(uint64_t _value) {
  char buffer[17];
  std::snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(_value));
  return std::string(buffer);
}

/**
 * @brief 解析 manifest 里的 16 位小写十六进制指纹；位数或字符不合规时抛异常。
 */
inline uint64_t ParseHex64(const std::string& _text) {
  if (_text.size() != 16)
    throw std::runtime_error("terrain index manifest fingerprint must be 16 hex digits");
  uint64_t value = 0;
  for (const char character : _text) {
    uint64_t digit = 0;
    if (character >= '0' && character <= '9')
      digit = static_cast<uint64_t>(character - '0');
    else if (character >= 'a' && character <= 'f')
      digit = static_cast<uint64_t>(character - 'a' + 10);
    else
      throw std::runtime_error("terrain index manifest fingerprint must be lowercase hex");
    value = value * 16 + digit;
  }
  return value;
}

/**
 * @brief 流式读取文件并计算字节数与 FNV-1a 64，不整图载入。
 * @param _path 目标文件。
 * @return 字节数与指纹。
 * @note 文件不存在、不是普通文件或读取中断时抛异常。
 */
inline Fingerprint FingerprintFile(const std::filesystem::path& _path) {
  std::error_code error;
  if (!std::filesystem::is_regular_file(_path, error) || error)
    throw std::runtime_error("terrain index input is not a readable file: " + _path.string());
  std::ifstream file(_path, std::ios::binary);
  if (!file) throw std::runtime_error("cannot read terrain index input: " + _path.string());
  uint64_t hash = kFnvOffsetBasis;
  uint64_t bytes = 0;
  std::array<char, 1 << 16> buffer{};
  while (file) {
    file.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const std::streamsize count = file.gcount();
    for (std::streamsize index = 0; index < count; ++index) {
      hash ^= static_cast<unsigned char>(buffer[static_cast<size_t>(index)]);
      hash *= kFnvPrime;
    }
    bytes += static_cast<uint64_t>(count);
  }
  if (!file.eof()) throw std::runtime_error("terrain index input read failed: " + _path.string());
  return Fingerprint{bytes, hash};
}

/**
 * @brief 解析索引取值：相对 terrain_triangles_file 的父目录，绝对路径原样使用。
 * @param _raw 已解析的原始网格路径。
 * @param _value 地图 JSON 里的 terrain_index_file 取值。
 */
inline std::filesystem::path ResolveIndexPath(const std::filesystem::path& _raw,
                                              const std::string& _value) {
  const std::filesystem::path value(_value);
  if (value.empty()) throw std::runtime_error("terrain_index_file is empty");
  return value.is_absolute() ? value : _raw.parent_path() / value;
}

/**
 * @brief manifest 路径：索引文件同目录的 <索引文件名>.manifest.json。
 */
inline std::filesystem::path ManifestPath(const std::filesystem::path& _index) {
  return _index.parent_path() / (_index.filename().string() + kManifestSuffix);
}

/**
 * @brief 核对 manifest 中一条记录的字节数与 FNV-1a 64 指纹。
 */
inline void VerifyRecord(const nlohmann::json& _record, const std::string& _key,
                         const std::filesystem::path& _path, const std::string& _manifest,
                         const std::string& _hint) {
  if (!_record.contains("name") || !_record.at("name").is_string() ||
      _record.at("name").get<std::string>() != _path.filename().string())
    throw std::runtime_error("terrain index manifest " + _key + " name mismatch: " + _manifest + _hint);
  if (!_record.contains("bytes") || !_record.at("bytes").is_number_unsigned())
    throw std::runtime_error("terrain index manifest " + _key + " bytes missing: " + _manifest + _hint);
  if (!_record.contains("fnv1a64") || !_record.at("fnv1a64").is_string())
    throw std::runtime_error("terrain index manifest " + _key + " fingerprint missing: " + _manifest + _hint);
  const uint64_t expected_bytes = _record.at("bytes").get<uint64_t>();
  uint64_t expected_hash = 0;
  try {
    expected_hash = ParseHex64(_record.at("fnv1a64").get<std::string>());
  } catch (const std::exception& error) {
    throw std::runtime_error(std::string(error.what()) + ": " + _manifest + _hint);
  }
  const Fingerprint actual = FingerprintFile(_path);
  if (actual.bytes != expected_bytes)
    throw std::runtime_error("terrain " + _key + " size mismatch: " + _path.string() + _hint);
  if (actual.fnv1a64 != expected_hash)
    throw std::runtime_error("terrain " + _key + " fingerprint mismatch: " + _path.string() + _hint);
}

/**
 * @brief 校验源、索引与 manifest 一致，返回可加载的索引路径。
 * @param _raw 已解析的原始网格路径。
 * @param _index 已解析的索引路径。
 * @param _build_hint 失败信息附带的离线构建命令。
 * @return 通过校验的索引路径。
 * @note 只读 manifest 与这两个文件；任何缺失、版本不符或指纹不一致都抛异常，
 *       调用方不得回退原始网格。
 */
inline std::filesystem::path VerifiedIndexPath(const std::filesystem::path& _raw,
                                               const std::filesystem::path& _index,
                                               const std::string& _build_hint) {
  const std::string hint = " (rebuild with: " + _build_hint + ")";
  const std::filesystem::path manifest_path = ManifestPath(_index);
  if (!std::filesystem::is_regular_file(_index))
    throw std::runtime_error("terrain index missing: " + _index.string() + hint);
  if (!std::filesystem::is_regular_file(manifest_path))
    throw std::runtime_error("terrain index manifest missing: " + manifest_path.string() + hint);
  nlohmann::json manifest;
  {
    std::ifstream file(manifest_path);
    if (!file)
      throw std::runtime_error("cannot read terrain index manifest: " + manifest_path.string() + hint);
    try {
      file >> manifest;
    } catch (const std::exception&) {
      throw std::runtime_error("terrain index manifest is not valid JSON: " + manifest_path.string() + hint);
    }
  }
  if (!manifest.is_object())
    throw std::runtime_error("terrain index manifest must be an object: " + manifest_path.string() + hint);
  // 直接比较 JSON 数字，不先窄化成 int：超范围取值不能截断成受支持的版本号。
  if (!manifest.contains("schema") || !manifest.at("schema").is_number_integer() ||
      manifest.at("schema") != kManifestSchema)
    throw std::runtime_error("terrain index manifest schema unsupported: " + manifest_path.string() + hint);
  if (!manifest.contains("builder") || !manifest.at("builder").is_string() ||
      manifest.at("builder").get<std::string>() != kBuilderId)
    throw std::runtime_error("terrain index manifest builder mismatch: " + manifest_path.string() + hint);
  for (const auto& entry : {std::pair<std::string, std::filesystem::path>{"source", _raw},
                            std::pair<std::string, std::filesystem::path>{"index", _index}}) {
    if (!manifest.contains(entry.first) || !manifest.at(entry.first).is_object())
      throw std::runtime_error("terrain index manifest lacks " + entry.first + " record: " +
                               manifest_path.string() + hint);
    VerifyRecord(manifest.at(entry.first), entry.first, entry.second, manifest_path.string(), hint);
  }
  return _index;
}

}  // namespace terrain_index
}  // namespace companion
