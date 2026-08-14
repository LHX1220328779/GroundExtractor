#include "groundextractor/postprocess/manual_box_editor.hpp"

#include <QTemporaryDir>

#include <cmath>
#include <stdexcept>

void testManualBoxEditor() {
  QTemporaryDir directory;
  if (!directory.isValid()) throw std::runtime_error("manual editor temporary directory");
  groundextractor::PcdCloud cloud;
  cloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                  {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
  // 地面平面 z=0.1x+0.2y+1，另放两个非地面目标点。
  for (int x = 0; x < 3; ++x) for (int y = 0; y < 3; ++y) {
    cloud.values.insert(cloud.values.end(), {static_cast<float>(x), static_cast<float>(y),
        0.1F * x + 0.2F * y + 1.0F, 80.F, 220.F, 80.F, 1.F});
  }
  cloud.values.insert(cloud.values.end(), {0.5F,0.5F,4.F,255.F,0.F,0.F,6.F});
  cloud.values.insert(cloud.values.end(), {1.5F,1.5F,3.F,255.F,210.F,0.F,4.F});
  cloud.width = cloud.pointCount();
  const std::filesystem::path path = directory.path().toStdString() + "/manual.pcd";
  QString error;
  if (!groundextractor::PointCloudIO::writePcdAscii(path, cloud, &error))
    throw std::runtime_error(error.toStdString());


  groundextractor::ManualBoxEditor rotatedEditor;
  rotatedEditor.load(path);
  groundextractor::SelectionPolygon diamond;
  diamond.corners = {{{{0.75, -0.35}}, {{1.85, 0.75}}, {{0.75, 1.85}}, {{-0.35, 0.75}}}};
  const std::vector<groundextractor::SelectionPolygon> rotatedSelection{diamond};
  if (rotatedEditor.selectedPointCount(rotatedSelection) != 1U)
    throw std::runtime_error("manual editor rotated projection selected count");
  const auto rotatedResult = rotatedEditor.apply(rotatedSelection);
  if (rotatedResult.flattenedPoints != 1U || rotatedResult.successfulRectangles != 1U)
    throw std::runtime_error("manual editor rotated projection selection");

  groundextractor::ManualBoxEditor editor;
  editor.load(path);
  if (editor.selectedPointCount({{-0.1, 2.1, -0.1, 2.1}}) != 2U)
    throw std::runtime_error("manual editor selected count");
  const auto result = editor.apply({{-0.1, 2.1, -0.1, 2.1}});
  if (result.flattenedPoints != 2U || result.successfulRectangles != 1U) {
    throw std::runtime_error("manual editor selection");
  }
  const int label = editor.cloud().fieldIndex("label");
  const int z = editor.cloud().fieldIndex("z");
  if (static_cast<int>(editor.cloud().point(9)[label]) != 1 ||
      std::abs(editor.cloud().point(9)[z] - 1.15F) > 1e-4F ||
      static_cast<int>(editor.cloud().point(10)[label]) != 1) {
    throw std::runtime_error("manual editor projection");
  }
  if (!editor.undo() || static_cast<int>(editor.cloud().point(9)[label]) != 6 ||
      !editor.redo() || static_cast<int>(editor.cloud().point(9)[label]) != 1) {
    throw std::runtime_error("manual editor undo redo");
  }
  if (!editor.save(&error)) throw std::runtime_error(error.toStdString());
  const groundextractor::PcdCloud saved = groundextractor::PointCloudIO::readPcd(path);
  if (static_cast<int>(saved.point(10)[label]) != 1) throw std::runtime_error("manual editor save");

  groundextractor::DetectionBox box;
  box.bottomCenter = {0.5F, 0.5F, 0.0F};
  box.size = {1.0F, 1.0F, 1.0F};
  box.category = "cone";
  if (!editor.save({box}, true, &error)) throw std::runtime_error(error.toStdString());
  const groundextractor::PcdCloud savedWithBox = groundextractor::PointCloudIO::readPcd(path);
  const int savedLabel = savedWithBox.fieldIndex("label");
  std::size_t label101 = 0U;
  for (std::size_t index = 0U; index < savedWithBox.pointCount(); ++index)
    if (static_cast<int>(savedWithBox.point(index)[savedLabel]) == 101) ++label101;
  if (label101 == 0U || savedWithBox.pointCount() <= editor.cloud().pointCount())
    throw std::runtime_error("manual editor must embed retained detection box lines when enabled");
  groundextractor::ManualBoxEditor stripped;
  stripped.load(path);
  if (stripped.strippedDetectionBoxLinePoints() != label101 ||
      stripped.cloud().pointCount() != editor.cloud().pointCount())
    throw std::runtime_error("manual editor must strip embedded box lines before editing");
  if (!stripped.save({}, false, &error) ||
      groundextractor::PointCloudIO::readPcd(path).pointCount() != editor.cloud().pointCount())
    throw std::runtime_error("manual editor must omit box lines when save toggle is disabled");

  groundextractor::PcdCloud intensityCloud;
  intensityCloud.fields = {
      {"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"rgb",4,'F',1},
      {"r",1,'U',1},{"g",1,'U',1},{"b",1,'U',1},
      {"intensity",4,'F',1},{"label",4,'I',1}};
  intensityCloud.values = {
      0.F,0.F,0.F,0.F,80.F,220.F,80.F,12.F,1.F,
      1.F,0.F,0.F,0.F,255.F,0.F,0.F,14.F,6.F,
      2.F,0.F,0.F,0.F,255.F,210.F,0.F,8.F,4.F};
  intensityCloud.width = intensityCloud.pointCount();
  const std::filesystem::path intensityPath =
      directory.path().toStdString() + "/intensity.pcd";
  if (!groundextractor::PointCloudIO::writePcdAscii(
          intensityPath, intensityCloud, &error))
    throw std::runtime_error(error.toStdString());
  groundextractor::ManualBoxEditor intensityEditor;
  intensityEditor.load(intensityPath);
  if (!intensityEditor.save(
          {box}, true, groundextractor::GlobalPointCloudSaveMode::Intensity,
          &error))
    throw std::runtime_error(error.toStdString());
  const groundextractor::PcdCloud intensitySaved =
      groundextractor::PointCloudIO::readPcd(intensityPath);
  const int intensityField = intensitySaved.fieldIndex("intensity");
  const int intensityLabel = intensitySaved.fieldIndex("label");
  if (std::abs(intensitySaved.point(0)[intensityField]) > 1e-6F ||
      std::abs(intensitySaved.point(1)[intensityField] - 255.0F) > 1e-6F ||
      std::abs(intensitySaved.point(2)[intensityField] - 255.0F) > 1e-6F)
    throw std::runtime_error(
        "intensity save must encode label=1 as 0 and every other label as 255");
  for (std::size_t index = 3U; index < intensitySaved.pointCount(); ++index) {
    if (static_cast<int>(intensitySaved.point(index)[intensityLabel]) == 101 &&
        std::abs(intensitySaved.point(index)[intensityField] - 255.0F) > 1e-6F)
      throw std::runtime_error(
          "embedded detection box labels must also save as intensity 255");
  }

  const std::filesystem::path rgbPath =
      directory.path().toStdString() + "/rgb.pcd";
  if (!groundextractor::PointCloudIO::writePcdAscii(
          rgbPath, intensityCloud, &error))
    throw std::runtime_error(error.toStdString());
  groundextractor::ManualBoxEditor rgbEditor;
  rgbEditor.load(rgbPath);
  if (!rgbEditor.save(
          {}, false, groundextractor::GlobalPointCloudSaveMode::Rgb, &error))
    throw std::runtime_error(error.toStdString());
  const groundextractor::PcdCloud rgbSaved =
      groundextractor::PointCloudIO::readPcd(rgbPath);
  const int rgbIntensity = rgbSaved.fieldIndex("intensity");
  if (std::abs(rgbSaved.point(0)[rgbIntensity] - 12.0F) > 1e-6F ||
      std::abs(rgbSaved.point(1)[rgbIntensity] - 14.0F) > 1e-6F ||
      std::abs(rgbSaved.point(2)[rgbIntensity] - 8.0F) > 1e-6F)
    throw std::runtime_error("RGB save mode must keep original intensity values");
}
