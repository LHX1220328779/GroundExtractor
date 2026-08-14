#include "groundextractor/io/point_cloud_io.hpp"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>

#include <algorithm>
#include <array>
#include <bitset>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace groundextractor {
namespace {

void ensureParent(const fs::path& path) {
  std::error_code error;
  if (!path.parent_path().empty()) fs::create_directories(path.parent_path(), error);
  if (error) throw std::runtime_error("无法创建输出目录: " + path.parent_path().string());
}

template <typename T>
void appendLittleEndian(std::vector<std::uint8_t>* output, T value) {
  static_assert(std::is_integral_v<T>);
  using Unsigned = std::make_unsigned_t<T>;
  Unsigned unsignedValue = static_cast<Unsigned>(value);
  for (std::size_t index = 0; index < sizeof(T); ++index) {
    output->push_back(static_cast<std::uint8_t>((unsignedValue >> (index * 8U)) & 0xFFU));
  }
}

std::vector<std::uint8_t> lzfEncode(const std::vector<std::uint8_t>& input) {
  std::vector<std::uint8_t> output;
  output.reserve(input.size() + input.size() / 32U + 1U);
  std::vector<std::int64_t> last(1U << 16U, -1);
  const auto hashAt = [&](std::size_t position) {
    const std::uint32_t value = (static_cast<std::uint32_t>(input[position]) << 16U) |
                                (static_cast<std::uint32_t>(input[position + 1U]) << 8U) |
                                input[position + 2U];
    return static_cast<std::size_t>((value * 2654435761U) >> 16U);
  };
  const auto appendLiterals = [&](std::size_t begin, std::size_t end) {
    while (begin < end) {
      const std::size_t count = std::min<std::size_t>(32U, end - begin);
      output.push_back(static_cast<std::uint8_t>(count - 1U));
      output.insert(output.end(), input.begin() + static_cast<std::ptrdiff_t>(begin),
                    input.begin() + static_cast<std::ptrdiff_t>(begin + count));
      begin += count;
    }
  };
  std::size_t position = 0U;
  std::size_t literalBegin = 0U;
  while (position + 2U < input.size()) {
    const std::size_t hash = hashAt(position);
    const std::int64_t candidateSigned = last[hash];
    last[hash] = static_cast<std::int64_t>(position);
    if (candidateSigned < 0) {
      ++position;
      continue;
    }
    const std::size_t candidate = static_cast<std::size_t>(candidateSigned);
    const std::size_t distance = position - candidate;
    if (distance == 0U || distance > 8192U ||
        input[candidate] != input[position] ||
        input[candidate + 1U] != input[position + 1U] ||
        input[candidate + 2U] != input[position + 2U]) {
      ++position;
      continue;
    }
    std::size_t length = 3U;
    const std::size_t maximum = std::min<std::size_t>(264U, input.size() - position);
    while (length < maximum && input[candidate + length] == input[position + length])
      ++length;
    appendLiterals(literalBegin, position);
    const std::size_t offset = distance - 1U;
    const std::size_t encodedLength = length - 2U;
    if (encodedLength < 7U) {
      output.push_back(static_cast<std::uint8_t>((encodedLength << 5U) | (offset >> 8U)));
    } else {
      output.push_back(static_cast<std::uint8_t>((7U << 5U) | (offset >> 8U)));
      output.push_back(static_cast<std::uint8_t>(encodedLength - 7U));
    }
    output.push_back(static_cast<std::uint8_t>(offset & 0xFFU));
    const std::size_t matchEnd = position + length;
    ++position;
    while (position < matchEnd) {
      if (position + 2U < input.size()) last[hashAt(position)] = position;
      ++position;
    }
    literalBegin = position;
  }
  appendLiterals(literalBegin, input.size());
  return output;
}

std::vector<std::uint8_t> lzfLiteralEncode(const std::vector<std::uint8_t>& input) {
  std::vector<std::uint8_t> output;
  output.reserve(input.size() + input.size() / 32U + 1U);
  for (std::size_t offset = 0U; offset < input.size();) {
    const std::size_t count = std::min<std::size_t>(32U, input.size() - offset);
    output.push_back(static_cast<std::uint8_t>(count - 1U));
    output.insert(output.end(), input.begin() + static_cast<std::ptrdiff_t>(offset),
                  input.begin() + static_cast<std::ptrdiff_t>(offset + count));
    offset += count;
  }
  return output;
}

std::vector<std::uint8_t> lzfDecode(const std::vector<std::uint8_t>& input,
                                    std::size_t expectedSize) {
  std::vector<std::uint8_t> output;
  output.reserve(expectedSize);
  std::size_t cursor = 0U;
  while (cursor < input.size() && output.size() < expectedSize) {
    const std::uint8_t control = input[cursor++];
    if (control < 32U) {
      const std::size_t count = static_cast<std::size_t>(control) + 1U;
      if (cursor + count > input.size()) throw std::runtime_error("PCD LZF 字面量越界");
      output.insert(output.end(), input.begin() + static_cast<std::ptrdiff_t>(cursor),
                    input.begin() + static_cast<std::ptrdiff_t>(cursor + count));
      cursor += count;
      continue;
    }
    std::size_t length = control >> 5U;
    std::size_t referenceOffset = static_cast<std::size_t>(control & 0x1FU) << 8U;
    if (length == 7U) {
      if (cursor >= input.size()) throw std::runtime_error("PCD LZF 长度越界");
      length += input[cursor++];
    }
    if (cursor >= input.size()) throw std::runtime_error("PCD LZF 偏移越界");
    referenceOffset += input[cursor++];
    length += 2U;
    if (referenceOffset + 1U > output.size()) throw std::runtime_error("PCD LZF 回溯越界");
    std::size_t reference = output.size() - referenceOffset - 1U;
    for (std::size_t index = 0U; index < length; ++index)
      output.push_back(output[reference + index]);
  }
  if (output.size() != expectedSize) throw std::runtime_error("PCD LZF 解压尺寸不一致");
  return output;
}

std::uint32_t readUint32LittleEndian(const std::uint8_t* data) {
  return static_cast<std::uint32_t>(data[0]) |
         (static_cast<std::uint32_t>(data[1]) << 8U) |
         (static_cast<std::uint32_t>(data[2]) << 16U) |
         (static_cast<std::uint32_t>(data[3]) << 24U);
}

std::uint32_t crc32(const std::uint8_t* data, std::size_t size) {
  static const std::array<std::uint32_t, 256> table = [] {
    std::array<std::uint32_t, 256> result{};
    for (std::uint32_t value = 0; value < result.size(); ++value) {
      std::uint32_t crc = value;
      for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
      result[value] = crc;
    }
    return result;
  }();
  std::uint32_t crc = 0xFFFFFFFFU;
  for (std::size_t index = 0; index < size; ++index) crc = table[(crc ^ data[index]) & 0xFFU] ^ (crc >> 8U);
  return crc ^ 0xFFFFFFFFU;
}



}  // namespace

int PcdCloud::fieldIndex(const std::string& name) const noexcept {
  const auto iterator = std::find_if(fields.begin(), fields.end(), [&](const PcdField& field) {
    return field.name == name;
  });
  return iterator == fields.end() ? -1 : static_cast<int>(std::distance(fields.begin(), iterator));
}

RawPointCloud PointCloudIO::readBin(const fs::path& path, int preferredDimensions) {
  std::ifstream input(path, std::ios::binary | std::ios::ate);
  if (!input) throw std::runtime_error("无法打开 BIN 点云: " + path.string());
  const std::streamsize byteCount = input.tellg();
  if (byteCount < 0 || byteCount % static_cast<std::streamsize>(sizeof(float)) != 0) {
    throw std::runtime_error("BIN 字节数不是 float32 的整数倍: " + path.string());
  }
  input.seekg(0);
  RawPointCloud cloud;
  cloud.sourcePath = path;
  cloud.values.resize(static_cast<std::size_t>(byteCount) / sizeof(float));
  if (!cloud.values.empty()) input.read(reinterpret_cast<char*>(cloud.values.data()), byteCount);
  if (!input && byteCount > 0) throw std::runtime_error("BIN 点云读取不完整: " + path.string());

  std::vector<int> candidates{preferredDimensions, 6, 7, 5, 4};
  candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [](int value) { return value <= 0; }), candidates.end());
  candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
  for (const int dimensions : candidates) {
    if (cloud.values.size() % static_cast<std::size_t>(dimensions) == 0U) {
      cloud.dimensions = dimensions;
      return cloud;
    }
  }
  throw std::runtime_error("无法用 4/5/6/7 或指定维数解析 BIN: " + path.string());
}

bool PointCloudIO::writeBin(const fs::path& path, const RawPointCloud& cloud, QString* error) {
  try {
    ensureParent(path);
    QSaveFile output(QString::fromStdString(path.string()));
    if (!output.open(QIODevice::WriteOnly)) throw std::runtime_error(output.errorString().toStdString());
    const qint64 bytes = static_cast<qint64>(cloud.values.size() * sizeof(float));
    if (output.write(reinterpret_cast<const char*>(cloud.values.data()), bytes) != bytes || !output.commit()) {
      throw std::runtime_error(output.errorString().toStdString());
    }
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}

PcdCloud PointCloudIO::readPcd(
    const fs::path& path,
    std::vector<std::array<double, 3>>* preciseXyz,
    std::size_t maximumPoints) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("无法打开 PCD: " + path.string());

  PcdCloud cloud;
  cloud.sourcePath = path;
  std::vector<std::string> names;
  std::vector<int> sizes;
  std::vector<char> types;
  std::vector<int> counts;
  std::string dataMode;
  std::string line;
  while (std::getline(input, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line.front() == '#') continue;
    std::istringstream stream(line);
    std::string key;
    stream >> key;
    if (key == "FIELDS" || key == "FIELD") {
      for (std::string value; stream >> value;) names.push_back(value);
    } else if (key == "SIZE") {
      for (int value; stream >> value;) sizes.push_back(value);
    } else if (key == "TYPE") {
      for (char value; stream >> value;) types.push_back(value);
    } else if (key == "COUNT") {
      for (int value; stream >> value;) counts.push_back(value);
    } else if (key == "WIDTH") {
      stream >> cloud.width;
    } else if (key == "HEIGHT") {
      stream >> cloud.height;
    } else if (key == "DATA") {
      stream >> dataMode;
      break;
    }
  }
  if (names.empty() || dataMode.empty()) throw std::runtime_error("PCD 头缺少 FIELDS 或 DATA: " + path.string());
  if (sizes.empty()) sizes.assign(names.size(), 4);
  if (types.empty()) types.assign(names.size(), 'F');
  if (counts.empty()) counts.assign(names.size(), 1);
  if (sizes.size() != names.size() || types.size() != names.size() || counts.size() != names.size()) {
    throw std::runtime_error("PCD 字段元数据数量不一致: " + path.string());
  }
  for (std::size_t index = 0; index < names.size(); ++index) {
    if (counts[index] != 1) throw std::runtime_error("当前仅支持 PCD COUNT=1: " + path.string());
    cloud.fields.push_back({names[index], sizes[index], types[index], counts[index]});
  }

  const std::size_t expectedPoints = cloud.width * cloud.height;
  const std::size_t sampleLimit =
      maximumPoints == 0U ? expectedPoints : std::max<std::size_t>(maximumPoints, 1U);
  const std::size_t readStride =
      expectedPoints == 0U || maximumPoints == 0U || expectedPoints <= sampleLimit
          ? 1U
          : (expectedPoints - 1U) / sampleLimit + 1U;
  const std::size_t expectedReadPoints =
      expectedPoints == 0U ? 0U : (expectedPoints - 1U) / readStride + 1U;

  if (dataMode == "ascii") {
    cloud.values.reserve(expectedReadPoints * names.size());
    const int coordinateX = cloud.fieldIndex("x");
    const int coordinateY = cloud.fieldIndex("y");
    const int coordinateZ = cloud.fieldIndex("z");
    if (preciseXyz) {
      if (coordinateX < 0 || coordinateY < 0 || coordinateZ < 0)
        throw std::runtime_error("精确坐标读取要求 x/y/z 字段: " + path.string());
      preciseXyz->clear();
      preciseXyz->reserve(expectedReadPoints);
    }
    std::array<double, 3> coordinate{};
    std::vector<float> sampledRow(readStride > 1U ? names.size() : 0U);
    std::size_t column = 0U;
    std::size_t sourcePointIndex = 0U;
    std::string dataLine;
    while (std::getline(input, dataLine)) {
      const char* cursor = dataLine.c_str();
      const char* lineEnd = cursor + dataLine.size();
      while (cursor < lineEnd) {
        while (cursor < lineEnd &&
               std::isspace(static_cast<unsigned char>(*cursor))) ++cursor;
        if (cursor >= lineEnd || *cursor == '#') break;
        char* parsedEnd = nullptr;
        const double value = std::strtod(cursor, &parsedEnd);
        if (parsedEnd == cursor)
          throw std::runtime_error("PCD 浮点格式错误: " + path.string());
        if (readStride == 1U) cloud.values.push_back(static_cast<float>(value));
        else sampledRow[column] = static_cast<float>(value);
        if (preciseXyz) {
          if (column == static_cast<std::size_t>(coordinateX)) coordinate[0] = value;
          if (column == static_cast<std::size_t>(coordinateY)) coordinate[1] = value;
          if (column == static_cast<std::size_t>(coordinateZ)) coordinate[2] = value;
        }
        if (++column == names.size()) {
          const bool keep = sourcePointIndex % readStride == 0U;
          if (keep && readStride > 1U)
            cloud.values.insert(cloud.values.end(), sampledRow.begin(), sampledRow.end());
          if (keep && preciseXyz) preciseXyz->push_back(coordinate);
          ++sourcePointIndex;
          column = 0U;
        }
        cursor = parsedEnd;
      }
    }
    if (column != 0U || (expectedPoints != 0U && sourcePointIndex != expectedPoints))
      throw std::runtime_error("PCD POINTS 与实际 ASCII 数据行数不一致: " + path.string());
  } else if (dataMode == "binary" || dataMode == "binary_compressed") {
    const std::size_t binaryStride = [&] {
      std::size_t result = 0;
      for (const PcdField& field : cloud.fields) result += static_cast<std::size_t>(field.size);
      return result;
    }();
    std::vector<std::uint8_t> bytes;
    if (dataMode == "binary") {
      bytes.resize(expectedPoints * binaryStride);
      input.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
      if (static_cast<std::size_t>(input.gcount()) != bytes.size())
        throw std::runtime_error("PCD binary 数据不完整: " + path.string());
    } else {
      std::array<std::uint8_t, 8> sizesBytes{};
      input.read(reinterpret_cast<char*>(sizesBytes.data()), 8);
      if (input.gcount() != 8) throw std::runtime_error("PCD binary_compressed 缺少尺寸头");
      const std::uint32_t compressedSize = readUint32LittleEndian(sizesBytes.data());
      const std::uint32_t uncompressedSize = readUint32LittleEndian(sizesBytes.data() + 4U);
      if (uncompressedSize != expectedPoints * binaryStride)
        throw std::runtime_error("PCD binary_compressed 原始尺寸与 POINTS 不一致");
      std::vector<std::uint8_t> compressed(compressedSize);
      input.read(reinterpret_cast<char*>(compressed.data()), compressedSize);
      if (static_cast<std::size_t>(input.gcount()) != compressed.size())
        throw std::runtime_error("PCD binary_compressed 数据不完整");
      const std::vector<std::uint8_t> fieldMajor = lzfDecode(compressed, uncompressedSize);
      bytes.resize(uncompressedSize);
      std::size_t fieldBlockOffset = 0U;
      std::size_t pointFieldOffset = 0U;
      for (const PcdField& field : cloud.fields) {
        const std::size_t fieldBytes = static_cast<std::size_t>(field.size);
        for (std::size_t pointIndex = 0U; pointIndex < expectedPoints; ++pointIndex)
          std::memcpy(bytes.data() + pointIndex * binaryStride + pointFieldOffset,
                      fieldMajor.data() + fieldBlockOffset + pointIndex * fieldBytes,
                      fieldBytes);
        fieldBlockOffset += expectedPoints * fieldBytes;
        pointFieldOffset += fieldBytes;
      }
    }
    cloud.values.resize(expectedReadPoints * cloud.fields.size());
    std::size_t targetIndex = 0U;
    for (std::size_t sourceIndex = 0U; sourceIndex < expectedPoints;
         sourceIndex += readStride, ++targetIndex) {
      std::size_t offset = sourceIndex * binaryStride;
      for (std::size_t fieldIndex = 0; fieldIndex < cloud.fields.size(); ++fieldIndex) {
        const PcdField& field = cloud.fields[fieldIndex];
        float value = 0.0F;
        if (field.type == 'F' && field.size == 4) {
          std::memcpy(&value, bytes.data() + offset, 4);
        } else if (field.type == 'U' && field.size == 1) {
          value = static_cast<float>(bytes[offset]);
        } else if (field.type == 'I' && field.size == 4) {
          std::int32_t integer{};
          std::memcpy(&integer, bytes.data() + offset, 4);
          value = static_cast<float>(integer);
        } else if (field.type == 'U' && field.size == 4) {
          std::uint32_t integer{};
          std::memcpy(&integer, bytes.data() + offset, 4);
          value = static_cast<float>(integer);
        } else {
          throw std::runtime_error("不支持的 PCD binary 字段类型: " + field.name);
        }
        cloud.values[targetIndex * cloud.fields.size() + fieldIndex] = value;
        offset += static_cast<std::size_t>(field.size);
      }
    }
  } else {
    throw std::runtime_error("不支持 PCD DATA " + dataMode + ": " + path.string());
  }
  if (cloud.values.size() % cloud.fields.size() != 0U) throw std::runtime_error("PCD 数据列数与 FIELDS 不匹配: " + path.string());
  const std::size_t actualPoints = cloud.pointCount();
  if (preciseXyz && (dataMode == "binary" || dataMode == "binary_compressed")) {
    const int coordinateX = cloud.fieldIndex("x");
    const int coordinateY = cloud.fieldIndex("y");
    const int coordinateZ = cloud.fieldIndex("z");
    if (coordinateX < 0 || coordinateY < 0 || coordinateZ < 0)
      throw std::runtime_error("精确坐标读取要求 x/y/z 字段: " + path.string());
    preciseXyz->clear();
    preciseXyz->reserve(actualPoints);
    for (std::size_t index = 0; index < actualPoints; ++index) {
      const float* point = cloud.point(index);
      preciseXyz->push_back({point[coordinateX], point[coordinateY], point[coordinateZ]});
    }
  }
  if (expectedReadPoints != 0U && actualPoints != expectedReadPoints)
    throw std::runtime_error("PCD 采样点数不一致: " + path.string());
  cloud.width = actualPoints;
  cloud.height = 1;
  return cloud;
}

bool PointCloudIO::writePcdAscii(const fs::path& path, const PcdCloud& cloud, QString* error,
                                 int xyzPrecision,
                                 const std::vector<std::array<double, 3>>* preciseXyz) {
  try {
    ensureParent(path);
    QSaveFile output(QString::fromStdString(path.string()));
    if (!output.open(QIODevice::WriteOnly | QIODevice::Text))
      throw std::runtime_error(output.errorString().toStdString());

    QByteArray buffer;
    buffer.reserve(4 * 1024 * 1024);
    const auto flush = [&] {
      if (buffer.isEmpty()) return;
      if (output.write(buffer) != buffer.size())
        throw std::runtime_error(output.errorString().toStdString());
      buffer.clear();
    };
    const auto append = [&](const char* data, int size) {
      if (buffer.size() + size > 4 * 1024 * 1024) flush();
      buffer.append(data, size);
    };
    const auto appendText = [&](const std::string& text) {
      append(text.data(), static_cast<int>(text.size()));
    };
    const auto appendCString = [&](const char* text) {
      append(text, static_cast<int>(std::strlen(text)));
    };
    const auto appendInteger = [&](long long value) {
      char number[32];
      const int size = std::snprintf(number, sizeof(number), "%lld", value);
      append(number, size);
    };
    const auto appendFixed = [&](double value, int precision) {
      char number[96];
      const int size = std::snprintf(number, sizeof(number), "%.*f", precision, value);
      append(number, size);
    };
    const auto appendScientific = [&](double value) {
      char number[96];
      const int size = std::snprintf(number, sizeof(number), "%.8e", value);
      append(number, size);
    };

    appendCString("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS");
    for (const PcdField& field : cloud.fields) {
      appendCString(" ");
      appendText(field.name);
    }
    appendCString("\nSIZE");
    for (const PcdField& field : cloud.fields) {
      appendCString(" ");
      appendInteger(field.size);
    }
    appendCString("\nTYPE");
    for (const PcdField& field : cloud.fields) {
      appendCString(" ");
      append(&field.type, 1);
    }
    appendCString("\nCOUNT");
    for (const PcdField& field : cloud.fields) {
      appendCString(" ");
      appendInteger(field.count);
    }
    appendCString("\nWIDTH ");
    appendInteger(static_cast<long long>(cloud.pointCount()));
    appendCString("\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS ");
    appendInteger(static_cast<long long>(cloud.pointCount()));
    appendCString("\nDATA ascii\n");

    for (std::size_t pointIndex = 0; pointIndex < cloud.pointCount(); ++pointIndex) {
      const float* row = cloud.point(pointIndex);
      for (std::size_t fieldIndex = 0; fieldIndex < cloud.fields.size(); ++fieldIndex) {
        if (fieldIndex > 0) appendCString(" ");
        const PcdField& field = cloud.fields[fieldIndex];
        int xyzAxis = -1;
        if (field.name == "x") xyzAxis = 0;
        else if (field.name == "y") xyzAxis = 1;
        else if (field.name == "z") xyzAxis = 2;
        if (preciseXyz != nullptr && preciseXyz->size() == cloud.pointCount() && xyzAxis >= 0) {
          appendFixed(preciseXyz->at(pointIndex)[static_cast<std::size_t>(xyzAxis)], xyzPrecision);
        } else if (field.type == 'U' || field.type == 'I' || field.name == "r" ||
                   field.name == "g" || field.name == "b" || field.name == "label") {
          appendInteger(static_cast<long long>(std::llround(row[fieldIndex])));
        } else if (field.name == "rgb") {
          appendScientific(row[fieldIndex]);
        } else {
          appendFixed(row[fieldIndex], field.name == "intensity" ? 6 : xyzPrecision);
        }
      }
      appendCString("\n");
    }
    flush();
    if (!output.commit()) throw std::runtime_error(output.errorString().toStdString());
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}

bool PointCloudIO::writePcdBinaryCompressed(
    const fs::path& path, const PcdCloud& cloud, QString* error,
    const std::vector<std::array<double, 3>>* preciseXyz) {
  try {
    if (cloud.fields.empty() || cloud.values.size() % cloud.fields.size() != 0U)
      throw std::runtime_error("PCD 数据列数与 FIELDS 不匹配");
    std::size_t bytesPerPoint = 0U;
    for (const PcdField& field : cloud.fields) {
      if (field.count != 1) throw std::runtime_error("binary_compressed 仅支持 COUNT=1");
      const bool supported = (field.type == 'F' && field.size == 4) ||
                             (field.type == 'U' && (field.size == 1 || field.size == 4)) ||
                             (field.type == 'I' && field.size == 4);
      if (!supported)
        throw std::runtime_error("binary_compressed 不支持字段类型: " + field.name);
      bytesPerPoint += static_cast<std::size_t>(field.size);
    }
    if (cloud.pointCount() > std::numeric_limits<std::uint32_t>::max() /
                                 std::max<std::size_t>(bytesPerPoint, 1U))
      throw std::runtime_error("binary_compressed PCD 数据超过 4GiB 格式上限");

    std::vector<std::uint8_t> fieldMajor(cloud.pointCount() * bytesPerPoint);
    std::size_t blockOffset = 0U;
    for (std::size_t fieldIndex = 0U; fieldIndex < cloud.fields.size(); ++fieldIndex) {
      const PcdField& field = cloud.fields[fieldIndex];
      const std::size_t fieldBytes = static_cast<std::size_t>(field.size);
      for (std::size_t pointIndex = 0U; pointIndex < cloud.pointCount(); ++pointIndex) {
        float value = cloud.point(pointIndex)[fieldIndex];
        if (preciseXyz != nullptr && preciseXyz->size() == cloud.pointCount()) {
          if (field.name == "x") value = static_cast<float>(preciseXyz->at(pointIndex)[0]);
          else if (field.name == "y") value = static_cast<float>(preciseXyz->at(pointIndex)[1]);
          else if (field.name == "z") value = static_cast<float>(preciseXyz->at(pointIndex)[2]);
        }
        std::uint8_t* destination = fieldMajor.data() + blockOffset + pointIndex * fieldBytes;
        if (field.type == 'F') {
          std::memcpy(destination, &value, 4);
        } else if (field.type == 'U' && field.size == 1) {
          destination[0] = static_cast<std::uint8_t>(std::llround(value));
        } else if (field.type == 'U') {
          const std::uint32_t integer = static_cast<std::uint32_t>(std::llround(value));
          std::memcpy(destination, &integer, 4);
        } else {
          const std::int32_t integer = static_cast<std::int32_t>(std::llround(value));
          std::memcpy(destination, &integer, 4);
        }
      }
      blockOffset += cloud.pointCount() * fieldBytes;
    }
    std::vector<std::uint8_t> compressed = lzfEncode(fieldMajor);
    if (compressed.empty() && !fieldMajor.empty()) compressed = lzfLiteralEncode(fieldMajor);
    if (compressed.size() > std::numeric_limits<std::uint32_t>::max())
      throw std::runtime_error("binary_compressed PCD 压缩数据超过格式上限");

    ensureParent(path);
    QSaveFile output(QString::fromStdString(path.string()));
    if (!output.open(QIODevice::WriteOnly))
      throw std::runtime_error(output.errorString().toStdString());
    QByteArray header("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS");
    for (const PcdField& field : cloud.fields)
      header += " " + QByteArray::fromStdString(field.name);
    header += "\nSIZE";
    for (const PcdField& field : cloud.fields) header += " " + QByteArray::number(field.size);
    header += "\nTYPE";
    for (const PcdField& field : cloud.fields) header += " " + QByteArray(1, field.type);
    header += "\nCOUNT";
    for (const PcdField& field : cloud.fields) header += " " + QByteArray::number(field.count);
    header += "\nWIDTH " + QByteArray::number(static_cast<qulonglong>(cloud.pointCount())) +
              "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " +
              QByteArray::number(static_cast<qulonglong>(cloud.pointCount())) +
              "\nDATA binary_compressed\n";
    if (output.write(header) != header.size())
      throw std::runtime_error(output.errorString().toStdString());
    std::vector<std::uint8_t> sizes;
    appendLittleEndian<std::uint32_t>(&sizes, static_cast<std::uint32_t>(compressed.size()));
    appendLittleEndian<std::uint32_t>(&sizes, static_cast<std::uint32_t>(fieldMajor.size()));
    if (output.write(reinterpret_cast<const char*>(sizes.data()), sizes.size()) !=
            static_cast<qint64>(sizes.size()) ||
        output.write(reinterpret_cast<const char*>(compressed.data()), compressed.size()) !=
            static_cast<qint64>(compressed.size()) ||
        !output.commit())
      throw std::runtime_error(output.errorString().toStdString());
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}

bool PointCloudIO::mergePcdFiles(const std::vector<fs::path>& inputs,
                                 const fs::path& output, QString* error,
                                 std::size_t* mergedPoints) {
  try {
    if (inputs.size() < 2U)
      throw std::runtime_error("请至少选择两个 PCD 文件");
    if (output.empty()) throw std::runtime_error("请选择合并后的 PCD 保存路径");
    if (output.extension() != ".pcd" && output.extension() != ".PCD")
      throw std::runtime_error("合并输出文件必须使用 .pcd 扩展名");

    std::error_code pathError;
    const fs::path normalizedOutput = fs::weakly_canonical(
        output.parent_path(), pathError) / output.filename();
    for (const fs::path& inputPath : inputs) {
      pathError.clear();
      const fs::path normalizedInput = fs::weakly_canonical(inputPath, pathError);
      if (!pathError && normalizedInput == normalizedOutput)
        throw std::runtime_error("输出文件不能与任一输入 PCD 相同");
    }

    PcdCloud merged;
    merged.sourcePath = output;
    for (const fs::path& path : inputs) {
      PcdCloud cloud = readPcd(path);
      if (merged.fields.empty()) merged.fields = cloud.fields;
      else if (cloud.fields.size() != merged.fields.size() ||
               !std::equal(cloud.fields.begin(), cloud.fields.end(), merged.fields.begin(),
                           [](const PcdField& left, const PcdField& right) {
                             return left.name == right.name && left.size == right.size &&
                                    left.type == right.type && left.count == right.count;
                           }))
        throw std::runtime_error(
            "PCD 字段名称、类型、大小或 COUNT 不一致，无法无损合并: " + path.string());
      merged.values.insert(merged.values.end(), cloud.values.begin(), cloud.values.end());
    }
    merged.width = merged.pointCount();
    merged.height = 1U;
    QString writeError;
    if (!writePcdBinaryCompressed(output, merged, &writeError))
      throw std::runtime_error(writeError.toStdString());
    if (mergedPoints) *mergedPoints = merged.pointCount();
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}


std::vector<DetectionBox> PointCloudIO::readDetections(const fs::path& path) {
  QFile file(QString::fromStdString(path.string()));
  if (!file.open(QIODevice::ReadOnly)) return {};
  const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
  std::vector<DetectionBox> boxes;
  for (const QJsonValue& value : document.object().value(QStringLiteral("objects")).toArray()) {
    const QJsonObject object = value.toObject();
    const QJsonArray translation = object.value(QStringLiteral("translation")).toArray();
    const QJsonArray size = object.value(QStringLiteral("size")).toArray();
    if (translation.size() != 3 || size.size() != 3) continue;
    DetectionBox box;
    bool valid = true;
    for (int index = 0; index < 3; ++index) {
      box.bottomCenter[index] = static_cast<float>(translation.at(index).toDouble());
      box.size[index] = static_cast<float>(size.at(index).toDouble());
      valid = valid && std::isfinite(box.bottomCenter[index]) && std::isfinite(box.size[index]) && box.size[index] > 0.0F;
    }
    box.yaw = static_cast<float>(object.value(QStringLiteral("yaw")).toDouble());
    box.score = static_cast<float>(object.value(QStringLiteral("score")).toDouble(-1.0));
    box.category = object.value(QStringLiteral("category")).toString().toStdString();
    if (valid && std::isfinite(box.yaw)) boxes.push_back(box);
  }
  return boxes;
}

bool PointCloudIO::writeDetections(const fs::path& path, const std::vector<DetectionBox>& boxes,
                                   const QString& token, QString* error) {
  try {
    QJsonArray objects;
    for (const DetectionBox& box : boxes) {
      QJsonObject object;
      object.insert(QStringLiteral("TrackID"), token);
      object.insert(QStringLiteral("category"), QString::fromStdString(box.category));
      object.insert(QStringLiteral("score"), box.score);
      object.insert(QStringLiteral("size"), QJsonArray{box.size[0], box.size[1], box.size[2]});
      object.insert(QStringLiteral("translation"), QJsonArray{box.bottomCenter[0], box.bottomCenter[1], box.bottomCenter[2]});
      object.insert(QStringLiteral("yaw"), box.yaw);
      objects.append(object);
    }
    ensureParent(path);
    QSaveFile output(QString::fromStdString(path.string()));
    if (!output.open(QIODevice::WriteOnly)) throw std::runtime_error(output.errorString().toStdString());
    output.write(QJsonDocument(QJsonObject{{QStringLiteral("objects"), objects}}).toJson(QJsonDocument::Indented));
    if (!output.commit()) throw std::runtime_error(output.errorString().toStdString());
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}

std::vector<std::uint8_t> PointCloudIO::makeNpy(const NpyArrayView& array) {
  std::ostringstream shape;
  shape << '(';
  for (std::size_t index = 0; index < array.shape.size(); ++index) {
    if (index > 0) shape << ", ";
    shape << array.shape[index];
  }
  if (array.shape.size() == 1U) shape << ',';
  shape << ')';
  std::string header = "{'descr': '" + array.descriptor + "', 'fortran_order': False, 'shape': " + shape.str() + ", }";
  const std::size_t prefixLength = 10U;
  const std::size_t padding = (16U - ((prefixLength + header.size() + 1U) % 16U)) % 16U;
  header.append(padding, ' ');
  header.push_back('\n');
  if (header.size() > std::numeric_limits<std::uint16_t>::max()) throw std::runtime_error("NPY 头过大");
  std::vector<std::uint8_t> output{0x93U, 'N', 'U', 'M', 'P', 'Y', 1U, 0U};
  appendLittleEndian<std::uint16_t>(&output, static_cast<std::uint16_t>(header.size()));
  output.insert(output.end(), header.begin(), header.end());
  if (array.byteCount > 0U) {
    if (array.data == nullptr) throw std::runtime_error("NPY 非空数组的数据指针为空");
    const auto* bytes = static_cast<const std::uint8_t*>(array.data);
    output.insert(output.end(), bytes, bytes + array.byteCount);
  }
  return output;
}

bool PointCloudIO::writeNpz(const fs::path& path, const std::vector<NpyArrayView>& arrays, QString* error) {
  struct Entry { std::string name; std::uint32_t crc; std::uint32_t size; std::uint32_t offset; };
  try {
    ensureParent(path);
    std::vector<std::uint8_t> zip;
    std::vector<Entry> entries;
    for (const NpyArrayView& array : arrays) {
      std::vector<std::uint8_t> payload = makeNpy(array);
      const std::string name = array.name + ".npy";
      Entry entry{name, crc32(payload.data(), payload.size()), static_cast<std::uint32_t>(payload.size()), static_cast<std::uint32_t>(zip.size())};
      appendLittleEndian<std::uint32_t>(&zip, 0x04034B50U);
      appendLittleEndian<std::uint16_t>(&zip, 20); appendLittleEndian<std::uint16_t>(&zip, 0);
      appendLittleEndian<std::uint16_t>(&zip, 0); appendLittleEndian<std::uint16_t>(&zip, 0);
      appendLittleEndian<std::uint16_t>(&zip, 0); appendLittleEndian<std::uint32_t>(&zip, entry.crc);
      appendLittleEndian<std::uint32_t>(&zip, entry.size); appendLittleEndian<std::uint32_t>(&zip, entry.size);
      appendLittleEndian<std::uint16_t>(&zip, static_cast<std::uint16_t>(name.size()));
      appendLittleEndian<std::uint16_t>(&zip, 0);
      zip.insert(zip.end(), name.begin(), name.end());
      zip.insert(zip.end(), payload.begin(), payload.end());
      entries.push_back(entry);
    }
    const std::uint32_t centralOffset = static_cast<std::uint32_t>(zip.size());
    for (const Entry& entry : entries) {
      appendLittleEndian<std::uint32_t>(&zip, 0x02014B50U);
      appendLittleEndian<std::uint16_t>(&zip, 20); appendLittleEndian<std::uint16_t>(&zip, 20);
      appendLittleEndian<std::uint16_t>(&zip, 0); appendLittleEndian<std::uint16_t>(&zip, 0);
      appendLittleEndian<std::uint16_t>(&zip, 0); appendLittleEndian<std::uint16_t>(&zip, 0);
      appendLittleEndian<std::uint32_t>(&zip, entry.crc); appendLittleEndian<std::uint32_t>(&zip, entry.size);
      appendLittleEndian<std::uint32_t>(&zip, entry.size); appendLittleEndian<std::uint16_t>(&zip, static_cast<std::uint16_t>(entry.name.size()));
      appendLittleEndian<std::uint16_t>(&zip, 0); appendLittleEndian<std::uint16_t>(&zip, 0);
      appendLittleEndian<std::uint16_t>(&zip, 0); appendLittleEndian<std::uint16_t>(&zip, 0);
      appendLittleEndian<std::uint32_t>(&zip, 0); appendLittleEndian<std::uint32_t>(&zip, entry.offset);
      zip.insert(zip.end(), entry.name.begin(), entry.name.end());
    }
    const std::uint32_t centralSize = static_cast<std::uint32_t>(zip.size()) - centralOffset;
    appendLittleEndian<std::uint32_t>(&zip, 0x06054B50U);
    appendLittleEndian<std::uint16_t>(&zip, 0); appendLittleEndian<std::uint16_t>(&zip, 0);
    appendLittleEndian<std::uint16_t>(&zip, static_cast<std::uint16_t>(entries.size()));
    appendLittleEndian<std::uint16_t>(&zip, static_cast<std::uint16_t>(entries.size()));
    appendLittleEndian<std::uint32_t>(&zip, centralSize); appendLittleEndian<std::uint32_t>(&zip, centralOffset);
    appendLittleEndian<std::uint16_t>(&zip, 0);

    QSaveFile output(QString::fromStdString(path.string()));
    if (!output.open(QIODevice::WriteOnly)) throw std::runtime_error(output.errorString().toStdString());
    if (output.write(reinterpret_cast<const char*>(zip.data()), static_cast<qint64>(zip.size())) != static_cast<qint64>(zip.size()) || !output.commit()) {
      throw std::runtime_error(output.errorString().toStdString());
    }
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}

}  // namespace groundextractor
