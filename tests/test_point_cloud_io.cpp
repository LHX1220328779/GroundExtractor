#include "groundextractor/io/point_cloud_io.hpp"

#include <QFile>
#include <QTemporaryDir>

#include <filesystem>
#include <cmath>
#include <stdexcept>

void testPointCloudIoMerge() {
  QTemporaryDir directory;
  if (!directory.isValid()) throw std::runtime_error("pcd merge temporary directory");
  const std::filesystem::path root = directory.path().toStdString();
  const std::filesystem::path first = root / "first.pcd";
  const std::filesystem::path second = root / "second.pcd";
  const std::filesystem::path output = root / "merged.pcd";
  const QByteArray headerTemplate(
      "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity label\n"
      "SIZE 4 4 4 4 4\nTYPE F F F F I\nCOUNT 1 1 1 1 1\n"
      "WIDTH %1\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %1\nDATA ascii\n");
  const QByteArray firstData("1.123456789 -2.5 3 0.000001 6\n");
  const QByteArray secondData("9.87654321 8 7 -12.345678 4\n");
  QByteArray firstHeader = headerTemplate;
  QByteArray secondHeader = headerTemplate;
  firstHeader.replace("%1", "1");
  secondHeader.replace("%1", "1");
  for (const auto& fixture :
       std::vector<std::pair<std::filesystem::path, QByteArray>>{
           {first, firstHeader + firstData},
           {second, secondHeader + secondData}}) {
    QFile file(QString::fromStdString(fixture.first.string()));
    if (!file.open(QIODevice::WriteOnly) || file.write(fixture.second) != fixture.second.size())
      throw std::runtime_error("pcd merge fixture write");
  }

  QString error;
  std::size_t points = 0U;
  if (!groundextractor::PointCloudIO::mergePcdFiles(
          {first, second}, output, &error, &points))
    throw std::runtime_error(error.toStdString());
  QFile merged(QString::fromStdString(output.string()));
  if (!merged.open(QIODevice::ReadOnly)) throw std::runtime_error("merged pcd read");
  const QByteArray bytes = merged.readAll();
  const groundextractor::PcdCloud mergedCloud =
      groundextractor::PointCloudIO::readPcd(output);
  if (points != 2U || !bytes.contains("WIDTH 2\n") || !bytes.contains("POINTS 2\n") ||
      !bytes.contains("DATA binary_compressed\n") || mergedCloud.pointCount() != 2U ||
      std::abs(mergedCloud.point(0)[0] - 1.123456789F) > 1e-7F ||
      std::abs(mergedCloud.point(1)[3] + 12.345678F) > 1e-6F ||
      static_cast<int>(std::lround(mergedCloud.point(0)[4])) != 6 ||
      static_cast<int>(std::lround(mergedCloud.point(1)[4])) != 4)
    throw std::runtime_error(
        "multi-PCD merge must preserve properties and output binary_compressed");

  const std::filesystem::path incompatible = root / "incompatible.pcd";
  QFile incompatibleFile(QString::fromStdString(incompatible.string()));
  if (!incompatibleFile.open(QIODevice::WriteOnly))
    throw std::runtime_error("incompatible pcd fixture write");
  incompatibleFile.write(
      "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
      "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n0 0 0\n");
  incompatibleFile.close();
  if (groundextractor::PointCloudIO::mergePcdFiles(
          {first, incompatible}, root / "must_not_exist.pcd", &error))
    throw std::runtime_error("PCD merge must reject incompatible property layouts");
}
