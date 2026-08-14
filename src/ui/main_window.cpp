#include "groundextractor/ui/main_window.hpp"

#include "groundextractor/inference/onnx_session.hpp"
#include "groundextractor/core/preview_colors.hpp"
#include "groundextractor/io/input_catalog.hpp"
#include "groundextractor/io/point_cloud_io.hpp"
#include "groundextractor/calibration/lidar_imu_calibration.hpp"
#include "groundextractor/dataset/hb_dataset_processor.hpp"

#include <QButtonGroup>
#include <QApplication>
#include <QAbstractSpinBox>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QCompleter>
#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QDialogButtonBox>
#include <QFile>
#include <QFileDialog>
#include <QFileSystemModel>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QIntValidator>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QListView>
#include <QMessageBox>
#include <QRadioButton>
#include <QScrollArea>
#include <QSaveFile>
#include <QSettings>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardItemModel>
#include <QStackedWidget>
#include <QStyleOptionSpinBox>
#include <QTabWidget>
#include <QTimeZone>
#include <QTimer>
#include <QToolButton>
#include <QTreeView>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QtConcurrent/QtConcurrentRun>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <future>
#include <limits>
#include <optional>
#include <thread>
#include <unordered_map>
#include <unordered_set>

#include <Eigen/Geometry>

namespace groundextractor {
namespace {

template <typename SpinBox>
class ButtonWheelSpinBox final : public SpinBox {
 protected:
  void wheelEvent(QWheelEvent* event) override {
    QStyleOptionSpinBox option;
    this->initStyleOption(&option);
    const QRect up = this->style()->subControlRect(
        QStyle::CC_SpinBox, &option, QStyle::SC_SpinBoxUp, this);
    const QRect down = this->style()->subControlRect(
        QStyle::CC_SpinBox, &option, QStyle::SC_SpinBoxDown, this);
    if (up.contains(event->position().toPoint()) || down.contains(event->position().toPoint())) {
      SpinBox::wheelEvent(event);
      return;
    }
    event->ignore();
  }
};

class FrameSelector final : public QComboBox {
 protected:
  void showPopup() override {
    QComboBox::showPopup();
    if (view() != nullptr && currentIndex() >= 0) {
      view()->scrollTo(model()->index(currentIndex(), 0),
                       QAbstractItemView::PositionAtCenter);
    }
  }
};

QLabel* sectionTitle(const QString& text) {
  auto* label = new QLabel(text);
  label->setObjectName(QStringLiteral("sectionTitle"));
  return label;
}

void reserveReadableControlSizes(QWidget* root) {
  if (root == nullptr) return;
  for (QPushButton* button : root->findChildren<QPushButton*>()) {
    button->ensurePolished();
    button->setMinimumHeight(std::max(40, button->sizeHint().height()));
    button->setMinimumWidth(std::max(button->minimumWidth(), button->sizeHint().width()));
  }
  for (QToolButton* button : root->findChildren<QToolButton*>()) {
    button->ensurePolished();
    button->setMinimumHeight(std::max(36, button->sizeHint().height()));
    button->setMinimumWidth(std::max(button->minimumWidth(), button->sizeHint().width()));
  }
  for (QAbstractSpinBox* spin : root->findChildren<QAbstractSpinBox*>()) {
    spin->ensurePolished();
    spin->setMinimumHeight(std::max(36, spin->sizeHint().height()));
    spin->setMinimumWidth(std::max(124, spin->sizeHint().width()));
    spin->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  }
  for (QComboBox* combo : root->findChildren<QComboBox*>()) {
    combo->ensurePolished();
    combo->setMinimumHeight(std::max(36, combo->sizeHint().height()));
    combo->setMinimumWidth(std::max(150, combo->sizeHint().width()));
  }
  if (QListWidget* pcdList =
          root->findChild<QListWidget*>(QStringLiteral("pcdMergeInputList"))) {
    const int fiveRows = pcdList->frameWidth() * 2 +
                         (pcdList->fontMetrics().height() + 8) * 5;
    pcdList->setFixedHeight(fiveRows);
  }
}

QSpinBox* integerParameter(QFormLayout* form, const QString& label, int value, int minimum,
                           int maximum, const QString& tip, const std::function<void(int)>& setter) {
  auto* widget = new ButtonWheelSpinBox<QSpinBox>;
  widget->setMinimumSize(124, 34);
  widget->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  widget->setRange(minimum, maximum);
  widget->setValue(value);
  widget->setToolTip(tip);
  QObject::connect(widget, qOverload<int>(&QSpinBox::valueChanged), setter);
  form->addRow(label, widget);
  return widget;
}

QDoubleSpinBox* doubleParameter(QFormLayout* form, const QString& label, double value,
                                double minimum, double maximum, double step, int decimals,
                                const QString& tip, const std::function<void(double)>& setter) {
  auto* widget = new ButtonWheelSpinBox<QDoubleSpinBox>;
  widget->setMinimumSize(124, 34);
  widget->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  widget->setRange(minimum, maximum);
  widget->setDecimals(decimals);
  widget->setSingleStep(step);
  widget->setValue(value);
  widget->setToolTip(tip);
  QObject::connect(widget, qOverload<double>(&QDoubleSpinBox::valueChanged), setter);
  form->addRow(label, widget);
  return widget;
}

QCheckBox* boolParameter(QFormLayout* form, const QString& label, bool value, const QString& tip,
                         const std::function<void(bool)>& setter) {
  auto* widget = new QCheckBox;
  widget->setChecked(value);
  widget->setToolTip(tip);
  QObject::connect(widget, &QCheckBox::toggled, setter);
  auto* field = new QWidget;
  auto* layout = new QHBoxLayout(field);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(0);
  layout->addWidget(widget, 0, Qt::AlignVCenter);
  layout->addStretch(1);
  form->addRow(label, field);
  return widget;
}

QComboBox* enumParameter(QFormLayout* form, const QString& label, const QString& value,
                         const QStringList& values, const QString& tip,
                         const std::function<void(const QString&)>& setter) {
  auto* widget = new QComboBox;
  widget->setMinimumSize(150, 34);
  widget->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  widget->addItems(values);
  widget->setCurrentText(value);
  widget->setToolTip(tip);
  QObject::connect(widget, &QComboBox::currentTextChanged, setter);
  form->addRow(label, widget);
  return widget;
}

QWidget* formPage(QFormLayout** form) {
  auto* page = new QWidget;
  *form = new QFormLayout(page);
  (*form)->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
  (*form)->setRowWrapPolicy(QFormLayout::WrapLongRows);
  (*form)->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  (*form)->setContentsMargins(10, 12, 10, 12);
  (*form)->setVerticalSpacing(9);
  return page;
}

QCheckBox* parameterGroup(QFormLayout* form, const QString& title, const QString& description,
                          bool checked, const std::function<void(bool)>& setter) {
  auto* row = new QWidget;
  row->setObjectName(QStringLiteral("parameterGroupRow"));
  row->setToolTip(description);
  auto* layout = new QHBoxLayout(row);
  layout->setContentsMargins(8, 8, 8, 8);
  layout->setSpacing(0);
  auto* enabled = new QCheckBox(title);
  enabled->setObjectName(QStringLiteral("parameterGroup"));
  enabled->setChecked(checked);
  enabled->setToolTip(description);
  QObject::connect(enabled, &QCheckBox::toggled, setter);
  layout->addWidget(enabled, 1, Qt::AlignVCenter);
  form->addRow(row);
  return enabled;
}

QString stageName(PipelineStage stage) {
  switch (stage) {
    case PipelineStage::RtfToClip: return QStringLiteral("rtfbag->clip");
    case PipelineStage::Dataset: return QStringLiteral("数据合并");
    case PipelineStage::Inference: return QStringLiteral("OCC推理");
    case PipelineStage::Refine: return QStringLiteral("逐帧精修");
    case PipelineStage::Merge: return QStringLiteral("合并地图");
  }
  return QStringLiteral("处理中");
}

QSettings pathHistorySettings() {
  return QSettings(QStringLiteral("Perception Engineering"), QStringLiteral("GroundExtractor"));
}

QStringList recentPaths() {
  QSettings settings = pathHistorySettings();
  return settings.value(QStringLiteral("paths/recent")).toStringList();
}

void rememberPaths(const QStringList& paths) {
  QStringList recent = recentPaths();
  for (const QString& path : paths) {
    const QString clean = QDir::cleanPath(path);
    recent.removeAll(clean);
    recent.prepend(clean);
  }
  while (recent.size() > 12) recent.removeLast();
  QSettings settings = pathHistorySettings();
  settings.setValue(QStringLiteral("paths/recent"), recent);
}

std::vector<SelectionPolygon> toSelectionPolygons(
    const std::vector<std::array<QPointF, 4>>& polygons) {
  std::vector<SelectionPolygon> selections;
  selections.reserve(polygons.size());
  for (const auto& polygon : polygons) {
    SelectionPolygon selection;
    for (std::size_t index = 0U; index < polygon.size(); ++index) {
      selection.corners[index] = {polygon[index].x(), polygon[index].y()};
    }
    selections.push_back(selection);
  }
  return selections;
}

void configurePathDialog(QFileDialog* dialog) {
  dialog->setOption(QFileDialog::DontUseNativeDialog, true);
  dialog->setViewMode(QFileDialog::Detail);
  dialog->resize(900, 600);
  QList<QUrl> sidebar = dialog->sidebarUrls();
  for (const QString& path : recentPaths()) {
    fs::path item(path.toStdString());
    const fs::path directory = fs::is_directory(item) ? item : item.parent_path();
    const QUrl url = QUrl::fromLocalFile(QString::fromStdString(directory.string()));
    if (!directory.empty() && !sidebar.contains(url)) sidebar.push_back(url);
  }
  dialog->setSidebarUrls(sidebar);

  auto* recent = new QComboBox(dialog);
  recent->setObjectName(QStringLiteral("recentPathCombo"));
  recent->addItem(QStringLiteral("最近使用的文件或路径…"), QString());
  for (const QString& path : recentPaths()) recent->addItem(path, path);
  QObject::connect(recent, qOverload<int>(&QComboBox::activated), dialog,
                   [dialog, recent](int index) {
    const QString path = recent->itemData(index).toString();
    if (path.isEmpty()) return;
    const fs::path selected(path.toStdString());
    if (fs::is_directory(selected)) {
      dialog->setDirectory(path);
    } else {
      dialog->setDirectory(QString::fromStdString(selected.parent_path().string()));
      dialog->selectFile(path);
    }
  });
  dialog->layout()->addWidget(recent);
}

class MixedPathDialog final : public QFileDialog {
 public:
  MixedPathDialog(QWidget* parent, const QString& caption, const QString& initial)
      : QFileDialog(parent, caption, initial) {
    setFileMode(QFileDialog::ExistingFiles);
    setNameFilter(QStringLiteral("所有文件和文件夹 (*)"));
    configurePathDialog(this);
    for (QAbstractItemView* view : fileSystemViews())
      view->setSelectionMode(QAbstractItemView::ExtendedSelection);
  }

  [[nodiscard]] QStringList selectedPaths() const { return selectedPaths_; }

 protected:
  void accept() override {
    selectedPaths_.clear();
    const auto collect = [this](QAbstractItemView* view) {
      if (view->selectionModel() == nullptr) return;
      for (const QModelIndex& index : view->selectionModel()->selectedRows(0)) {
        const QString path = index.data(QFileSystemModel::FilePathRole).toString();
        if (!path.isEmpty() && QFileInfo::exists(path)) selectedPaths_.push_back(path);
      }
    };
    // QFileDialog 内还包含“位置/最近路径”等 QListView。旧实现遍历所有
    // view，可能把快捷栏当前项（通常正是上一个矿山）一并加入输入。
    // 这里只读取由 QFileSystemModel 驱动的文件主视图。
    for (QAbstractItemView* view : fileSystemViews()) collect(view);
    if (selectedPaths_.isEmpty()) selectedPaths_ = selectedFiles();
    selectedPaths_.removeDuplicates();
    if (selectedPaths_.isEmpty()) return;
    QDialog::accept();
  }

 private:
  [[nodiscard]] QList<QAbstractItemView*> fileSystemViews() const {
    QList<QAbstractItemView*> result;
    const auto append = [&result](QAbstractItemView* view) {
      if (view != nullptr && qobject_cast<QFileSystemModel*>(view->model()) != nullptr)
        result.push_back(view);
    };
    for (QListView* view : findChildren<QListView*>()) append(view);
    for (QTreeView* view : findChildren<QTreeView*>()) append(view);
    return result;
  }

  QStringList selectedPaths_;
};

QStringList selectFilesAndFolders(QWidget* parent, const QString& caption, const QString& initial) {
  MixedPathDialog dialog(parent, caption, initial);
  if (dialog.exec() != QDialog::Accepted) return {};
  const QStringList result = dialog.selectedPaths();
  rememberPaths(result);
  return result;
}

QString selectPath(QWidget* parent, const QString& caption, const QString& initial,
                   QFileDialog::FileMode mode, const QString& filter = {}) {
  QFileDialog dialog(parent, caption, initial, filter);
  dialog.setFileMode(mode);
  configurePathDialog(&dialog);
  if (dialog.exec() != QDialog::Accepted || dialog.selectedFiles().isEmpty()) return {};
  const QString result = dialog.selectedFiles().front();
  rememberPaths({result});
  return result;
}

InputItem inputItem(const fs::path& path) {
  std::error_code error;
  const fs::path canonical = fs::weakly_canonical(path, error);
  const fs::path normalized = error ? path.lexically_normal() : canonical;
  return {normalized, normalized.filename(), fs::is_directory(normalized)};
}

fs::path rtfProjectBase(const fs::path& selectedPath) {
  fs::path cursor = fs::is_directory(selectedPath)
      ? selectedPath : selectedPath.parent_path();
  for (fs::path candidate = cursor; !candidate.empty();
       candidate = candidate.parent_path()) {
    if (candidate.filename() == "rtfbag") return candidate.parent_path();
    if (candidate == candidate.parent_path()) break;
  }
  return fs::is_directory(selectedPath)
      ? selectedPath.parent_path() : selectedPath.parent_path().parent_path();
}

std::vector<fs::path> recursivePcdFiles(const fs::path& root) {
  std::vector<fs::path> files;
  if (fs::is_regular_file(root) && root.extension() == ".pcd") return {root};
  if (!fs::is_directory(root)) return files;
  std::error_code error;
  for (fs::recursive_directory_iterator iterator(root, fs::directory_options::skip_permission_denied, error), end;
       iterator != end; iterator.increment(error)) {
    if (error) { error.clear(); continue; }
    if (iterator->is_regular_file() && iterator->path().extension() == ".pcd") files.push_back(iterator->path());
  }
  std::sort(files.begin(), files.end());
  return files;
}


struct PoseMatrix {
  std::int64_t timestamp{};
  std::array<std::array<double, 4>, 4> matrix{};
};

PoseMatrix multiplyPose(const PoseMatrix& left, const PoseMatrix& right) {
  PoseMatrix result;
  result.timestamp = left.timestamp;
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      result.matrix[row][column] = 0.0;
      for (int inner = 0; inner < 4; ++inner)
        result.matrix[row][column] += left.matrix[row][inner] * right.matrix[inner][column];
    }
  }
  return result;
}

PoseMatrix identityPose() {
  PoseMatrix pose;
  pose.matrix = {{{1.0, 0.0, 0.0, 0.0},
                  {0.0, 1.0, 0.0, 0.0},
                  {0.0, 0.0, 1.0, 0.0},
                  {0.0, 0.0, 0.0, 1.0}}};
  return pose;
}

PoseMatrix invertRigidPose(const PoseMatrix& pose) {
  PoseMatrix inverse;
  inverse.timestamp = pose.timestamp;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      inverse.matrix[row][column] = pose.matrix[column][row];
    }
    inverse.matrix[row][3] = -(inverse.matrix[row][0] * pose.matrix[0][3] +
                               inverse.matrix[row][1] * pose.matrix[1][3] +
                               inverse.matrix[row][2] * pose.matrix[2][3]);
  }
  inverse.matrix[3] = {0.0, 0.0, 0.0, 1.0};
  return inverse;
}

std::string timestampFromName(const fs::path& path) {
  const std::string stem = path.stem().string();
  return stem.rfind("LIDAR_", 0) == 0U ? stem.substr(6U) : stem;
}

std::int64_t timestampValue(const fs::path& path) {
  const std::string text = timestampFromName(path);
  std::int64_t value{};
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  return error == std::errc{} && end == text.data() + text.size() ? value : 0;
}

std::vector<PoseMatrix> readPoseMatrices(const fs::path& path, const MergeSettings& settings) {
  QFile file(QString::fromStdString(path.string()));
  if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error(file.errorString().toStdString());
  const QJsonObject root = QJsonDocument::fromJson(file.readAll()).object();
  std::vector<PoseMatrix> poses;
  for (auto iterator = root.begin(); iterator != root.end(); ++iterator) {
    if (iterator.key() == QStringLiteral("globe_pose")) continue;
    bool ok = false;
    const std::int64_t timestamp = iterator.key().toLongLong(&ok);
    const QJsonObject object = iterator.value().toObject();
    const QJsonArray rotation = object.value(QStringLiteral("rotation")).toArray();
    const QJsonArray translation = object.value(QStringLiteral("translation")).toArray();
    if (!ok || rotation.size() != 4 || translation.size() != 3) continue;
    double x, y, z, w;
    if (settings.quaternionOrder == QStringLiteral("wxyz")) {
      w = rotation[0].toDouble(); x = rotation[1].toDouble();
      y = rotation[2].toDouble(); z = rotation[3].toDouble();
    } else {
      x = rotation[0].toDouble(); y = rotation[1].toDouble();
      z = rotation[2].toDouble(); w = rotation[3].toDouble();
    }
    const double norm = std::sqrt(w * w + x * x + y * y + z * z);
    if (norm <= 0.0) throw std::runtime_error("pose.json 包含零四元数");
    w /= norm; x /= norm; y /= norm; z /= norm;
    PoseMatrix pose;
    pose.timestamp = timestamp;
    pose.matrix = {{{1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
                     2.0 * (x * z + y * w), translation[0].toDouble()},
                    {2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
                     2.0 * (y * z - x * w), translation[1].toDouble()},
                    {2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
                     1.0 - 2.0 * (x * x + y * y), translation[2].toDouble()},
                    {0.0, 0.0, 0.0, 1.0}}};
    if (settings.poseDirection == QStringLiteral("world_to_pose")) pose = invertRigidPose(pose);
    poses.push_back(pose);
  }
  std::sort(poses.begin(), poses.end(), [](const PoseMatrix& left, const PoseMatrix& right) {
    return left.timestamp < right.timestamp;
  });
  if (poses.empty()) throw std::runtime_error("pose.json 中没有有效位姿: " + path.string());
  return poses;
}

const PoseMatrix& nearestPoseMatrix(const std::vector<PoseMatrix>& poses,
                                    std::int64_t timestamp,
                                    std::int64_t tolerance) {
  const auto position = std::lower_bound(
      poses.begin(), poses.end(), timestamp,
      [](const PoseMatrix& pose, std::int64_t value) { return pose.timestamp < value; });
  const PoseMatrix* best = nullptr;
  if (position == poses.begin()) best = &*position;
  else if (position == poses.end()) best = &poses.back();
  else best = timestamp - (position - 1)->timestamp <= position->timestamp - timestamp
                  ? &*(position - 1) : &*position;
  if (std::llabs(best->timestamp - timestamp) > tolerance)
    throw std::runtime_error("检测框时间戳找不到容差内位姿: " + std::to_string(timestamp));
  return *best;
}

fs::path poseForGlobalScene(const fs::path& root, const std::string& scene) {
  const fs::path exact = root / scene / "pose.json";
  if (fs::is_regular_file(exact)) return exact;
  if (root.filename() == scene && fs::is_regular_file(root / "pose.json")) return root / "pose.json";
  if (fs::is_directory(root)) {
    std::vector<fs::path> candidates;
    for (const fs::directory_entry& entry : fs::directory_iterator(root)) {
      if (entry.is_directory() && entry.path().filename().string().rfind(scene, 0) == 0U &&
          fs::is_regular_file(entry.path() / "pose.json")) {
        candidates.push_back(entry.path() / "pose.json");
      }
    }
    if (candidates.size() == 1U) return candidates.front();
  }
  throw std::runtime_error("全局检测框过滤找不到 pose.json: " + scene);
}

fs::path lidarImuCalibrationForGlobalScene(const fs::path& calibrationRoot,
                                           const fs::path& datasetRoot,
                                           const std::string& scene) {
  if (calibrationRoot.empty()) return {};
  // 文件路径表示操作者当前明确打开/保存的标定版本。该文件在读取时会先
  // 手动文件用于修正四路雷达到后轴的外参；合图继续直接使用后轴轨迹。
  if (fs::is_regular_file(calibrationRoot)) return calibrationRoot;
  std::string truck;
  QFile meta(QString::fromStdString((datasetRoot / scene / "meta.json").string()));
  if (meta.open(QIODevice::ReadOnly)) {
    truck = QJsonDocument::fromJson(meta.readAll()).object()
                .value(QStringLiteral("vehicle")).toString().toStdString();
  }
  return LidarImuCalibration::findGeneratedFileForTruck(truck, calibrationRoot);
}

PoseMatrix bodyToImuForGlobalScene(const fs::path& poseJson,
                                   const fs::path& calibrationFile) {
  if (!calibrationFile.empty() && fs::is_regular_file(calibrationFile)) {
    const Eigen::Matrix4d matrix = LidarImuCalibration::readBodyToImu(calibrationFile);
    PoseMatrix pose = identityPose();
    for (int row = 0; row < 4; ++row)
      for (int column = 0; column < 4; ++column)
        pose.matrix[row][column] = matrix(row, column);
    return pose;
  }
  const Eigen::Matrix4d matrix = LidarImuCalibration::readSceneBodyToImu(
      poseJson.parent_path() / "calib.json");
  PoseMatrix pose = identityPose();
  for (int row = 0; row < 4; ++row)
    for (int column = 0; column < 4; ++column)
      pose.matrix[row][column] = matrix(row, column);
  return pose;
}

DetectionBox transformDetectionBoxToWorld(DetectionBox box, const PoseMatrix& pose) {
  const auto& m = pose.matrix;
  const std::array<double, 3> p{box.bottomCenter[0], box.bottomCenter[1], box.bottomCenter[2]};
  box.bottomCenter[0] = static_cast<float>(p[0] * m[0][0] + p[1] * m[0][1] + p[2] * m[0][2] + m[0][3]);
  box.bottomCenter[1] = static_cast<float>(p[0] * m[1][0] + p[1] * m[1][1] + p[2] * m[1][2] + m[1][3]);
  box.bottomCenter[2] = static_cast<float>(p[0] * m[2][0] + p[1] * m[2][1] + p[2] * m[2][2] + m[2][3]);
  const double localX = std::cos(box.yaw);
  const double localY = std::sin(box.yaw);
  const double worldX = localX * m[0][0] + localY * m[0][1];
  const double worldY = localX * m[1][0] + localY * m[1][1];
  box.yaw = static_cast<float>(std::atan2(worldY, worldX));
  return box;
}

std::array<std::array<float, 3>, 8> detectionBoxCornersForCrop(const DetectionBox& box) {
  std::array<std::array<float, 3>, 8> result{};
  const float cosine = std::cos(box.yaw);
  const float sine = std::sin(box.yaw);
  constexpr std::array<std::array<float, 3>, 8> offsets{{
      {{-0.5F,-0.5F,0.0F}},{{-0.5F,-0.5F,1.0F}},{{-0.5F,0.5F,1.0F}},{{-0.5F,0.5F,0.0F}},
      {{0.5F,-0.5F,0.0F}},{{0.5F,-0.5F,1.0F}},{{0.5F,0.5F,1.0F}},{{0.5F,0.5F,0.0F}}}};
  for (std::size_t index = 0; index < offsets.size(); ++index) {
    const float localX = offsets[index][0] * box.size[0];
    const float localY = offsets[index][1] * box.size[1];
    result[index] = {localX * cosine - localY * sine + box.bottomCenter[0],
                     localX * sine + localY * cosine + box.bottomCenter[1],
                     offsets[index][2] * box.size[2] + box.bottomCenter[2]};
  }
  return result;
}

double pointSegmentDistance(const QPointF& point, const QPointF& start,
                            const QPointF& end) {
  const double dx = end.x() - start.x();
  const double dy = end.y() - start.y();
  const double lengthSquared = dx * dx + dy * dy;
  if (lengthSquared <= 1e-9) {
    const double px = point.x() - start.x();
    const double py = point.y() - start.y();
    return std::sqrt(px * px + py * py);
  }
  const double t = std::clamp(((point.x() - start.x()) * dx +
                               (point.y() - start.y()) * dy) / lengthSquared,
                              0.0, 1.0);
  const QPointF projection(start.x() + dx * t, start.y() + dy * t);
  const double px = point.x() - projection.x();
  const double py = point.y() - projection.y();
  return std::sqrt(px * px + py * py);
}

std::optional<std::size_t> pickDetectionBoxAt(const PointCloudView* view,
                                              const std::vector<DetectionBox>& boxes,
                                              const QPoint& position) {
  if (view == nullptr) return std::nullopt;
  constexpr std::array<std::array<int, 2>, 12> edges{{
      {{0, 3}}, {{3, 7}}, {{7, 4}}, {{4, 0}},
      {{1, 2}}, {{2, 6}}, {{6, 5}}, {{5, 1}},
      {{0, 1}}, {{3, 2}}, {{7, 6}}, {{4, 5}}}};
  const QPointF click(position);
  double bestDistance = 14.0;
  std::optional<std::size_t> bestIndex;
  for (std::size_t index = 0U; index < boxes.size(); ++index) {
    const auto corners = detectionBoxCornersForCrop(boxes[index]);
    std::array<std::optional<QPointF>, 8> projected{};
    for (std::size_t corner = 0U; corner < corners.size(); ++corner) {
      projected[corner] = view->worldToScreen(QVector3D(corners[corner][0],
                                                        corners[corner][1],
                                                        corners[corner][2]));
    }
    for (const auto& edge : edges) {
      if (!projected[static_cast<std::size_t>(edge[0])] ||
          !projected[static_cast<std::size_t>(edge[1])]) {
        continue;
      }
      const double distance = pointSegmentDistance(
          click, *projected[static_cast<std::size_t>(edge[0])],
          *projected[static_cast<std::size_t>(edge[1])]);
      if (distance < bestDistance) {
        bestDistance = distance;
        bestIndex = index;
      }
    }
  }
  return bestIndex;
}

bool detectionBoxFullyInsideRefineCrop(const DetectionBox& box,
                                       const RefineSettings& refineSettings) {
  if (!refineSettings.outputFilterGroupEnabled || !refineSettings.cropEnabled) return true;
  const float halfWidth = refineSettings.cropWidth * 0.5F;
  for (const auto& corner : detectionBoxCornersForCrop(box)) {
    if (!std::isfinite(corner[0]) || !std::isfinite(corner[1]) ||
        corner[0] < -halfWidth || corner[0] > halfWidth ||
        corner[1] < -refineSettings.cropBackward || corner[1] > refineSettings.cropForward) {
      return false;
    }
  }
  return true;
}

bool retainedDetectionCategory(const std::string& category) {
  return category == "cone" || category == "warning_signs" || category == "stone";
}

struct GlobalDetectionSource {
  std::vector<DetectionBox> boxes;
  QString signature;
  bool available{false};
};

fs::path sceneMetaForGlobalDetection(const fs::path& datasetRoot,
                                     const std::string& scene) {
  const fs::path exact = datasetRoot / scene / "meta.json";
  if (fs::is_regular_file(exact)) return exact;
  if (datasetRoot.filename() == scene &&
      fs::is_regular_file(datasetRoot / "meta.json")) {
    return datasetRoot / "meta.json";
  }
  if (!fs::is_directory(datasetRoot)) return {};
  std::vector<fs::path> candidates;
  for (const fs::directory_entry& entry : fs::directory_iterator(datasetRoot)) {
    if (entry.is_directory() &&
        entry.path().filename().string().rfind(scene, 0U) == 0U &&
        fs::is_regular_file(entry.path() / "meta.json")) {
      candidates.push_back(entry.path() / "meta.json");
    }
  }
  return candidates.size() == 1U ? candidates.front() : fs::path{};
}

std::unordered_set<std::string> currentLidarFrameManifest(
    const fs::path& datasetRoot, const std::string& scene,
    QCryptographicHash* signatureHash) {
  const fs::path metaPath = sceneMetaForGlobalDetection(datasetRoot, scene);
  if (metaPath.empty()) return {};
  QFile file(QString::fromStdString(metaPath.string()));
  if (!file.open(QIODevice::ReadOnly))
    throw std::runtime_error("无法读取当前数据集 meta.json: " + metaPath.string());
  const QByteArray bytes = file.readAll();
  const QJsonDocument document = QJsonDocument::fromJson(bytes);
  if (!document.isObject())
    throw std::runtime_error("当前数据集 meta.json 格式错误: " + metaPath.string());
  if (signatureHash != nullptr) {
    signatureHash->addData(QByteArray::fromStdString(metaPath.string()));
    signatureHash->addData(bytes);
  }
  const QJsonArray frames = document.object().value(QStringLiteral("key_frame"))
                                .toObject().value(QStringLiteral("LIDAR_TOP"))
                                .toArray();
  std::unordered_set<std::string> stems;
  stems.reserve(static_cast<std::size_t>(frames.size()));
  for (const QJsonValue& value : frames) {
    if (value.isString())
      stems.insert(fs::path(value.toString().toStdString()).stem().string());
  }
  return stems;
}

GlobalDetectionSource loadGlobalDetectionBoxes(
    const fs::path& inferenceRoot, const fs::path& poseRoot,
    const fs::path& lidarImuCalibrationRoot, const fs::path& datasetRoot,
    const MergeSettings& mergeSettings, bool applyLidarImu,
    const RefineSettings* fallbackCropSettings = nullptr) {
  GlobalDetectionSource result;
  if (!fs::is_directory(inferenceRoot)) return result;
  result.available = true;
  std::unordered_map<std::string, std::vector<PoseMatrix>> posesByScene;
  std::unordered_map<std::string, PoseMatrix> bodyToImuByScene;
  std::unordered_map<std::string, std::unordered_set<std::string>> manifestsByScene;
  std::unordered_set<std::string> loadedManifestScenes;
  std::vector<fs::path> detectionFiles;
  std::error_code error;
  for (fs::recursive_directory_iterator iterator(inferenceRoot, fs::directory_options::skip_permission_denied, error), end;
       iterator != end; iterator.increment(error)) {
    if (error) { error.clear(); continue; }
    if (!iterator->is_regular_file() || iterator->path().extension() != ".json" ||
        iterator->path().parent_path().filename() != "det") {
      continue;
    }
    detectionFiles.push_back(iterator->path());
  }
  std::sort(detectionFiles.begin(), detectionFiles.end());
  QCryptographicHash hash(QCryptographicHash::Sha256);
  hash.addData(applyLidarImu ? "world_lidar_imu" : "world_lidar_car");
  hash.addData(mergeSettings.quaternionOrder.toUtf8());
  hash.addData(mergeSettings.poseDirection.toUtf8());
  for (const fs::path& detectionFile : detectionFiles) {
    const std::string scene = detectionFile.parent_path().parent_path().filename().string();
    if (loadedManifestScenes.insert(scene).second) {
      manifestsByScene.emplace(
          scene, currentLidarFrameManifest(datasetRoot, scene, &hash));
    }
    const auto& manifest = manifestsByScene.at(scene);
    // 与合并地图使用同一 meta.key_frame.LIDAR_TOP 清单。抽帧步长变化后
    // refined/by_onnx 中可能残留旧帧；这些帧没有当前 pose，既不能投影，
    // 也绝不能通过放宽容差混入当前全局地图。
    if (!manifest.empty() && manifest.count(detectionFile.stem().string()) == 0U)
      continue;
    QFile sourceFile(QString::fromStdString(detectionFile.string()));
    if (sourceFile.open(QIODevice::ReadOnly)) {
      hash.addData(QByteArray::fromStdString(detectionFile.string()));
      hash.addData(sourceFile.readAll());
    }
    auto& poses = posesByScene[scene];
    if (poses.empty()) {
      const fs::path posePath = poseForGlobalScene(poseRoot, scene);
      poses = readPoseMatrices(posePath, mergeSettings);
      QFile poseFile(QString::fromStdString(posePath.string()));
      if (poseFile.open(QIODevice::ReadOnly)) hash.addData(poseFile.readAll());
      if (applyLidarImu) {
        const fs::path calibrationFile = lidarImuCalibrationForGlobalScene(
            lidarImuCalibrationRoot, datasetRoot, scene);
        bodyToImuByScene.emplace(
            scene, bodyToImuForGlobalScene(posePath, calibrationFile));
        const PoseMatrix& bodyToImu = bodyToImuByScene.at(scene);
        hash.addData(reinterpret_cast<const char*>(bodyToImu.matrix.data()),
                     static_cast<int>(sizeof(bodyToImu.matrix)));
      }
    }
    const PoseMatrix& worldFromImu = nearestPoseMatrix(
        poses, timestampValue(detectionFile), mergeSettings.maxPoseDifferenceNs);
    const PoseMatrix worldFromBody = applyLidarImu
        ? multiplyPose(worldFromImu, bodyToImuByScene.at(scene))
        : worldFromImu;
    for (DetectionBox box : PointCloudIO::readDetections(detectionFile)) {
      if (!retainedDetectionCategory(box.category)) continue;
      if (fallbackCropSettings != nullptr &&
          !detectionBoxFullyInsideRefineCrop(box, *fallbackCropSettings)) {
        continue;
      }
      result.boxes.push_back(transformDetectionBoxToWorld(std::move(box), worldFromBody));
    }
  }
  result.signature = QString::fromLatin1(hash.result().toHex());
  return result;
}

std::size_t detectionJsonFileCount(const fs::path& root) {
  if (!fs::is_directory(root)) return 0U;
  std::size_t count = 0U;
  std::error_code error;
  for (fs::recursive_directory_iterator iterator(root, fs::directory_options::skip_permission_denied, error), end;
       iterator != end; iterator.increment(error)) {
    if (error) { error.clear(); continue; }
    if (iterator->is_regular_file() && iterator->path().extension() == ".json" &&
        iterator->path().parent_path().filename() == "det") {
      ++count;
    }
  }
  return count;
}

struct GlobalDetectionBoxRecord {
  DetectionBox box;
  QString state{QStringLiteral("keep")};
};

bool globalDetectionBoxDeleted(const QString& state) {
  return state.compare(QStringLiteral("delete"), Qt::CaseInsensitive) == 0 ||
         state.compare(QStringLiteral("deleted"), Qt::CaseInsensitive) == 0;
}

fs::path globalDetectionRegistryPath(const fs::path& globalMapOutput) {
  if (globalMapOutput.empty()) return {};
  const fs::path root = globalMapOutput.filename() == "data_output"
      ? globalMapOutput
      : globalMapOutput.parent_path();
  return (root.empty() ? globalMapOutput : root) / "global_detection_boxes_lidar-后轴中心.json";
}

fs::path originalGlobalDetectionRegistryPath(const fs::path& calibratedRegistryPath) {
  return calibratedRegistryPath.parent_path() / "global_detection_boxes.json";
}

std::optional<DetectionBox> detectionBoxFromJson(const QJsonObject& object) {
  const QJsonArray translation = object.value(QStringLiteral("translation")).toArray();
  const QJsonArray size = object.value(QStringLiteral("size")).toArray();
  if (translation.size() != 3 || size.size() != 3) return std::nullopt;
  DetectionBox box;
  bool valid = true;
  for (int index = 0; index < 3; ++index) {
    box.bottomCenter[static_cast<std::size_t>(index)] =
        static_cast<float>(translation.at(index).toDouble());
    box.size[static_cast<std::size_t>(index)] =
        static_cast<float>(size.at(index).toDouble());
    valid = valid && std::isfinite(box.bottomCenter[static_cast<std::size_t>(index)]) &&
            std::isfinite(box.size[static_cast<std::size_t>(index)]) &&
            box.size[static_cast<std::size_t>(index)] > 0.0F;
  }
  box.yaw = static_cast<float>(object.value(QStringLiteral("yaw")).toDouble());
  box.score = static_cast<float>(object.value(QStringLiteral("score")).toDouble(-1.0));
  box.category = object.value(QStringLiteral("category")).toString().toStdString();
  box.label = object.value(QStringLiteral("label")).toInt(box.label);
  if (!valid || !std::isfinite(box.yaw)) return std::nullopt;
  return box;
}

QJsonObject detectionBoxToJson(const DetectionBox& box, const QString& state) {
  QJsonObject object;
  object.insert(QStringLiteral("TrackID"), QStringLiteral("global"));
  object.insert(QStringLiteral("state"), state.isEmpty() ? QStringLiteral("keep") : state);
  object.insert(QStringLiteral("category"), QString::fromStdString(box.category));
  object.insert(QStringLiteral("label"), box.label);
  object.insert(QStringLiteral("score"), box.score);
  object.insert(QStringLiteral("size"), QJsonArray{box.size[0], box.size[1], box.size[2]});
  object.insert(QStringLiteral("translation"),
                QJsonArray{box.bottomCenter[0], box.bottomCenter[1], box.bottomCenter[2]});
  object.insert(QStringLiteral("yaw"), box.yaw);
  return object;
}

std::vector<GlobalDetectionBoxRecord> readGlobalDetectionRegistry(const fs::path& path) {
  QFile file(QString::fromStdString(path.string()));
  if (!file.open(QIODevice::ReadOnly)) return {};
  const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
  std::vector<GlobalDetectionBoxRecord> records;
  for (const QJsonValue& value : document.object().value(QStringLiteral("objects")).toArray()) {
    const QJsonObject object = value.toObject();
    const std::optional<DetectionBox> box = detectionBoxFromJson(object);
    if (!box) continue;
    GlobalDetectionBoxRecord record;
    record.box = *box;
    record.state = object.value(QStringLiteral("state")).toString(QStringLiteral("keep"));
    if (record.state.isEmpty()) record.state = QStringLiteral("keep");
    records.push_back(std::move(record));
  }
  return records;
}

bool writeGlobalDetectionRegistry(const fs::path& path,
                                  const std::vector<GlobalDetectionBoxRecord>& records,
                                  QString* error = nullptr,
                                  const QString& sourceSignature = QString()) {
  try {
    if (path.empty()) throw std::runtime_error("全局检测框 JSON 路径为空");
    std::error_code fsError;
    fs::create_directories(path.parent_path(), fsError);
    if (fsError) throw std::runtime_error(fsError.message());
    QJsonArray objects;
    for (const GlobalDetectionBoxRecord& record : records)
      objects.append(detectionBoxToJson(record.box, record.state));
    QJsonObject root;
    QString signature = sourceSignature;
    if (signature.isEmpty() && fs::is_regular_file(path)) {
      QFile existing(QString::fromStdString(path.string()));
      if (existing.open(QIODevice::ReadOnly))
        signature = QJsonDocument::fromJson(existing.readAll()).object()
                        .value(QStringLiteral("source_signature")).toString();
    }
    root.insert(QStringLiteral("version"), path.filename() == "global_detection_boxes_lidar-后轴中心.json" ? 2 : 1);
    if (path.filename() == "global_detection_boxes_lidar-后轴中心.json") {
      root.insert(QStringLiteral("coordinate_frame"), QStringLiteral("world_lidar_imu"));
      root.insert(QStringLiteral("source_signature"), signature);
    }
    root.insert(QStringLiteral("objects"), objects);
    QSaveFile output(QString::fromStdString(path.string()));
    if (!output.open(QIODevice::WriteOnly)) throw std::runtime_error(output.errorString().toStdString());
    output.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    if (!output.commit()) throw std::runtime_error(output.errorString().toStdString());
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}

std::vector<GlobalDetectionBoxRecord> recordsFromBoxes(const std::vector<DetectionBox>& boxes) {
  std::vector<GlobalDetectionBoxRecord> records;
  records.reserve(boxes.size());
  for (const DetectionBox& box : boxes) records.push_back({box, QStringLiteral("keep")});
  return records;
}

std::vector<GlobalDetectionBoxRecord> loadOrCreateGlobalDetectionRegistry(
    const fs::path& registryPath, const GlobalDetectionSource& originalSource,
    const GlobalDetectionSource& calibratedSource,
    bool* created = nullptr) {
  if (created) *created = false;
  if (registryPath.empty()) return recordsFromBoxes(calibratedSource.boxes);
  const fs::path originalPath = originalGlobalDetectionRegistryPath(registryPath);
  if (!fs::is_regular_file(originalPath) && originalSource.available) {
    QString originalError;
    if (!writeGlobalDetectionRegistry(originalPath, recordsFromBoxes(originalSource.boxes),
                                      &originalError))
      throw std::runtime_error(originalError.toStdString());
  }
  std::vector<GlobalDetectionBoxRecord> previous;
  QString previousSignature;
  if (fs::is_regular_file(registryPath)) {
    previous = readGlobalDetectionRegistry(registryPath);
    QFile file(QString::fromStdString(registryPath.string()));
    if (file.open(QIODevice::ReadOnly))
      previousSignature = QJsonDocument::fromJson(file.readAll()).object()
                              .value(QStringLiteral("source_signature")).toString();
    if (!calibratedSource.available) return previous;
    if (!calibratedSource.signature.isEmpty() &&
        previousSignature == calibratedSource.signature) return previous;
  }
  if (!calibratedSource.available) return {};
  std::vector<GlobalDetectionBoxRecord> records = recordsFromBoxes(calibratedSource.boxes);
  const std::vector<GlobalDetectionBoxRecord> original = readGlobalDetectionRegistry(originalPath);
  const auto& states = previous.size() == records.size() ? previous : original;
  if (states.size() == records.size()) {
    for (std::size_t index = 0U; index < records.size(); ++index)
      records[index].state = states[index].state;
  }
  {
    QString error;
    if (!writeGlobalDetectionRegistry(registryPath, records, &error,
                                      calibratedSource.signature))
      throw std::runtime_error(error.toStdString());
    if (created) *created = true;
  }
  return records;
}

std::vector<DetectionBox> keptDetectionBoxes(
    const std::vector<GlobalDetectionBoxRecord>& records,
    std::vector<std::size_t>* recordIndices = nullptr) {
  std::vector<DetectionBox> boxes;
  boxes.reserve(records.size());
  if (recordIndices) recordIndices->clear();
  for (std::size_t index = 0U; index < records.size(); ++index) {
    if (globalDetectionBoxDeleted(records[index].state)) continue;
    boxes.push_back(records[index].box);
    if (recordIndices) recordIndices->push_back(index);
  }
  return boxes;
}

std::size_t markGlobalDetectionBoxesDeleted(
    const fs::path& registryPath, const std::vector<std::size_t>& recordIndicesForBoxes,
    const std::vector<std::size_t>& deletedBoxIndices, QString* error = nullptr) {
  std::vector<GlobalDetectionBoxRecord> records = readGlobalDetectionRegistry(registryPath);
  if (records.empty() || deletedBoxIndices.empty()) return 0U;
  std::size_t changed = 0U;
  for (const std::size_t localBoxIndex : deletedBoxIndices) {
    if (localBoxIndex >= recordIndicesForBoxes.size()) continue;
    const std::size_t recordIndex = recordIndicesForBoxes[localBoxIndex];
    if (recordIndex >= records.size()) continue;
    if (globalDetectionBoxDeleted(records[recordIndex].state)) continue;
    records[recordIndex].state = QStringLiteral("delete");
    ++changed;
  }
  if (changed > 0U && !writeGlobalDetectionRegistry(registryPath, records, error)) return 0U;
  return changed;
}

void appendDetectionBoxPreviewLines(std::vector<PreviewPoint>* points,
                                    const std::vector<DetectionBox>& boxes) {
  if (points == nullptr || boxes.empty()) return;
  constexpr std::array<std::array<int, 2>, 12> edges{{
      {{0, 1}}, {{1, 2}}, {{2, 3}}, {{3, 0}}, {{4, 5}}, {{5, 6}},
      {{6, 7}}, {{7, 4}}, {{0, 4}}, {{1, 5}}, {{2, 6}}, {{3, 7}}}};
  for (const DetectionBox& box : boxes) {
    const auto corners = detectionBoxCornersForCrop(box);
    for (const auto& edge : edges) {
      const auto& start = corners[static_cast<std::size_t>(edge[0])];
      const auto& end = corners[static_cast<std::size_t>(edge[1])];
      const float dx = end[0] - start[0];
      const float dy = end[1] - start[1];
      const float dz = end[2] - start[2];
      const float length = std::sqrt(dx * dx + dy * dy + dz * dz);
      const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.04F)));
      for (int step = 0; step <= steps; ++step) {
        const float ratio = static_cast<float>(step) / static_cast<float>(steps);
        points->push_back({QVector3D(start[0] + ratio * dx,
                                     start[1] + ratio * dy,
                                     start[2] + ratio * dz),
                           qRgb(255, 255, 255)});
      }
    }
  }
}

std::size_t previewStride(std::size_t pointCount, std::size_t maximumPoints) {
  if (maximumPoints == 0U) return 1U;
  const std::size_t limit = std::max<std::size_t>(maximumPoints, 1U);
  return std::max<std::size_t>(1U, (pointCount + limit - 1U) / limit);
}

std::vector<PreviewPoint> sampledPcdPreview(const PcdCloud& cloud,
                                            std::size_t maximumPoints,
                                            bool skipDetectionBoxLines = false) {
  const int x = cloud.fieldIndex("x"), y = cloud.fieldIndex("y");
  const int z = cloud.fieldIndex("z"), r = cloud.fieldIndex("r");
  const int g = cloud.fieldIndex("g"), b = cloud.fieldIndex("b");
  const int label = cloud.fieldIndex("label");
  if (x < 0 || y < 0 || z < 0) return {};

  const std::size_t stride = previewStride(cloud.pointCount(), maximumPoints);
  const std::size_t samples =
      (cloud.pointCount() + stride - 1U) / stride;
  const unsigned int hardware = std::max(1U, std::thread::hardware_concurrency());
  const std::size_t workers = samples < 200'000U
      ? 1U
      : std::min<std::size_t>(8U, std::max<std::size_t>(2U, hardware / 2U));
  const auto convert = [&](std::size_t begin, std::size_t end) {
    std::vector<PreviewPoint> points;
    points.reserve(end - begin);
    for (std::size_t sample = begin; sample < end; ++sample) {
      const float* point = cloud.point(sample * stride);
      if ((skipDetectionBoxLines && label >= 0 && static_cast<int>(point[label]) == 101) ||
          !std::isfinite(point[x]) || !std::isfinite(point[y]) ||
          !std::isfinite(point[z])) continue;
      points.push_back({QVector3D(point[x], point[y], point[z]),
                        qRgb(r >= 0 ? std::clamp(static_cast<int>(point[r]), 0, 255) : 180,
                             g >= 0 ? std::clamp(static_cast<int>(point[g]), 0, 255) : 180,
                             b >= 0 ? std::clamp(static_cast<int>(point[b]), 0, 255) : 180)});
    }
    return points;
  };
  if (workers == 1U) return convert(0U, samples);

  std::vector<std::future<std::vector<PreviewPoint>>> tasks;
  tasks.reserve(workers);
  for (std::size_t worker = 0U; worker < workers; ++worker) {
    const std::size_t begin = samples * worker / workers;
    const std::size_t end = samples * (worker + 1U) / workers;
    tasks.push_back(std::async(std::launch::async, convert, begin, end));
  }
  std::vector<PreviewPoint> points;
  points.reserve(samples);
  for (auto& task : tasks) {
    std::vector<PreviewPoint> partial = task.get();
    points.insert(points.end(), std::make_move_iterator(partial.begin()),
                  std::make_move_iterator(partial.end()));
  }
  return points;
}

std::vector<PreviewPoint> previewPoints(const fs::path& path, int loadDim,
                                        std::size_t maximumPoints = 500'000U) {
  std::vector<PreviewPoint> points;
  if (!fs::is_regular_file(path)) return points;
  if (path.extension() == ".bin") {
    const RawPointCloud cloud = PointCloudIO::readBin(path, loadDim);
    const auto [minimumIntensity, maximumIntensity] = intensityMinMaxRange(cloud);
    const std::size_t stride = previewStride(cloud.pointCount(), maximumPoints);
    points.reserve(maximumPoints == 0U ? cloud.pointCount() :
                   std::min(cloud.pointCount(), std::max<std::size_t>(maximumPoints, 1U)));
    for (std::size_t index = 0; index < cloud.pointCount(); index += stride) {
      const float* point = cloud.point(index);
      if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2])) continue;
      const QRgb color = cloud.dimensions > 3
                            ? intensityRedYellowColor(point[3], minimumIntensity, maximumIntensity)
                            : qRgb(170, 170, 170);
      points.push_back({QVector3D(point[0], point[1], point[2]), color});
    }
    return points;
  }
  return sampledPcdPreview(
      PointCloudIO::readPcd(path, nullptr, maximumPoints), maximumPoints);
}

std::vector<PreviewPoint> previewPoints(
    const PcdCloud& cloud, std::size_t maximumPoints = 500'000U) {
  return sampledPcdPreview(cloud, maximumPoints);
}

std::vector<PreviewPoint> globalMapPreviewPoints(const fs::path& path) {
  if (!fs::is_regular_file(path)) return {};
  return sampledPcdPreview(PointCloudIO::readPcd(path, nullptr, 0U), 0U, true);
}

}  // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent), settings_(SettingsCodec::defaults()) {
  qRegisterMetaType<PipelineRequest>();
  qRegisterMetaType<PreviewRefreshRequest>();
  qRegisterMetaType<PipelineSettings>();
  qRegisterMetaType<StageProgress>();
  qRegisterMetaType<FramePreview>();
  setWindowTitle(QStringLiteral("GroundExtractor · 矿区点云处理平台"));
  resize(1680, 980);
  setMinimumSize(1180, 760);

  auto* splitter = new QSplitter(Qt::Horizontal);
  splitter->addWidget(buildControlPanel());
  splitter->addWidget(buildVisualizationPanel());
  splitter->setStretchFactor(0, 0);
  splitter->setStretchFactor(1, 1);
  splitter->setSizes({540, 1140});
  setCentralWidget(splitter);
  beforeView_->setPointSize(settings_.globalRefine.displayPointSize);
  afterView_->setPointSize(settings_.globalRefine.displayPointSize);
  globalView_->setPointSize(settings_.globalRefine.displayPointSize);

  setStyleSheet(QStringLiteral(R"(
    QMainWindow, QWidget { background: #101722; color: #dce6f2; font-size: 13px; }
    QScrollArea { border: none; }
    QGroupBox { border: 1px solid #263548; border-radius: 8px; margin-top: 14px; padding-top: 10px; font-weight: 600; }
    QGroupBox::title { subcontrol-origin: margin; left: 12px; color: #8ec5ff;
                        padding: 0 5px; background: transparent; border: none; }
    #sectionTitle { font-size: 17px; font-weight: 700; color: #f0f6ff; padding: 8px 2px; }
    #parameterGroupRow { background:transparent; border-left:3px solid #39a9ff; border-radius:0px;
                         margin-top:8px; }
    QCheckBox#parameterGroup { color:#d8ebff; font-weight:700; padding:0; margin:0; spacing:8px; background:transparent; }
    QCheckBox#parameterGroup:unchecked { color:#a8bad0; }
    QCheckBox#parameterGroup::indicator { width:13px; height:13px; border:1px solid #69c8ff;
                                          border-radius:3px; background:transparent; image:none; }
    QCheckBox#parameterGroup::indicator:hover { border-color:#9cddff; background:#183149; }
    QCheckBox#parameterGroup::indicator:checked { border-color:#9cddff; background:#1687d8; image:none; }
    QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox, QListWidget, QTextEdit {
      background: #172231; border: 1px solid #2c4057; border-radius: 5px; padding: 5px; selection-background-color: #2d82d8;
    }
    QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox { min-height: 22px; }
    QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #4ba3f2; }
    QComboBox QAbstractItemView { selection-background-color:#2d82d8; selection-color:white; }
    QPushButton, QToolButton { background: #24364a; border: 1px solid #38516d; border-radius: 5px; padding: 7px 12px; min-height: 20px; }
    QPushButton:hover, QToolButton:hover { background: #2c4662; }
    QPushButton#primary { background: #1677c8; border-color: #3d9ced; font-weight: 700; }
    QPushButton#primary:hover { background: #2395e8; border-color: #78c4ff; }
    QPushButton#primary:pressed { background: #0e5f9f; padding-top: 8px; }
    QPushButton#danger { background: #6e3038; border-color: #a34854; }
    QPushButton:checked, QToolButton:checked { background: #1677c8; border-color: #69baf5; color: white; font-weight: 700; }
    QPushButton:disabled { color: #657486; background: #18212c; border-color: #26323f; }
    QCheckBox { spacing:7px; }
    QCheckBox::indicator { width:11px; height:11px; border:1px solid #39a9ff; border-radius:2px;
                           background:transparent; }
    QCheckBox::indicator:hover { border-color:#8bd2ff; background:#183149; }
    QCheckBox::indicator:checked { border-color:#78caff; background:#1687d8; image:none; }
    QTabWidget::pane { border: 1px solid #263548; border-radius: 6px; }
    QTabBar::tab { background: #182433; padding: 8px 11px; margin-right: 2px; border-radius: 4px; }
    QTabBar::tab:selected { background: #24537b; color: white; }
    QProgressBar { border: 1px solid #31465d; border-radius: 5px; text-align: center; background: #172231; }
    QProgressBar::chunk { background: #2f9be7; border-radius: 4px; }
    QSplitter::handle { background: #233245; width: 2px; height: 2px; }
  )"));
  reserveReadableControlSizes(this);

  controller_ = new PipelineController;
  controller_->moveToThread(&workerThread_);
  connect(&workerThread_, &QThread::finished, controller_, &QObject::deleteLater);
  connect(this, &MainWindow::startRequested, controller_, &PipelineController::start, Qt::QueuedConnection);
  // start() 会占用工作线程事件循环；控制命令必须直接进入线程安全方法，否则只能等任务结束后才执行。
  connect(this, &MainWindow::cancelRequested, controller_, &PipelineController::cancel, Qt::DirectConnection);
  connect(this, &MainWindow::pauseRequested, controller_, &PipelineController::setPaused, Qt::DirectConnection);
  connect(this, &MainWindow::settingsChanged, controller_, &PipelineController::updateSettings, Qt::DirectConnection);
  connect(this, &MainWindow::visualizationChanged, controller_, &PipelineController::setVisualizationOptions,
          Qt::DirectConnection);
  connect(this, &MainWindow::refreshPreviewRequested, controller_, &PipelineController::refreshPreview,
          Qt::QueuedConnection);
  connect(controller_, &PipelineController::logMessage, this, &MainWindow::appendLog);
  connect(controller_, &PipelineController::progressChanged, this, &MainWindow::onProgress);
  connect(controller_, &PipelineController::previewReady, this, &MainWindow::onPreview);
  connect(controller_, &PipelineController::completed, this, &MainWindow::onCompleted);
  connect(controller_, &PipelineController::runningChanged, this, &MainWindow::setRunning);
  workerThread_.start();
  previewRefreshTimer_ = new QTimer(this);
  previewRefreshTimer_->setSingleShot(true);
  previewRefreshTimer_->setInterval(220);
  connect(previewRefreshTimer_, &QTimer::timeout, this, &MainWindow::refreshCurrentPreview);
  globalFilterWatcher_ = new QFutureWatcher<GlobalFilterTaskResult>(this);
  connect(globalFilterWatcher_, &QFutureWatcher<GlobalFilterTaskResult>::finished, this, [this] {
    globalFilterRunning_ = false;
    const GlobalFilterTaskResult result = globalFilterWatcher_->result();
    if (!result.error.isEmpty()) {
      appendLog(QStringLiteral("全局噪点过滤失败：%1").arg(result.error));
      QMessageBox::critical(this, QStringLiteral("全局噪点过滤失败"), result.error);
      updateGlobalEditControls();
      return;
    }
    if (!manualEditor_) return;
    QString registryError;
    const std::size_t hiddenDetectionBoxes = markGlobalDetectionBoxesDeleted(
        result.detectionRegistryPath, result.registryIndicesForBoxes,
        result.plan.removedDetectionBoxIndices, &registryError);
    if (!registryError.isEmpty()) {
      appendLog(QStringLiteral("全局检测框 JSON 更新失败：%1").arg(registryError));
      QMessageBox::warning(this, QStringLiteral("检测框 JSON 更新失败"), registryError);
    } else if (result.detectionRegistryCreated) {
      appendLog(QStringLiteral("已创建全局检测框 JSON：%1")
                    .arg(QString::fromStdString(result.detectionRegistryPath.string())));
    }
    manualEditor_->applyNoisePlan(result.plan);
    showManualCloud();
    const auto& s = result.plan.statistics;
    const std::size_t removedGreenTotal = s.removedGreenByRed + s.removedGreenPoints;
    manualStatusLabel_->setText(QStringLiteral(
        "内存过滤完成：删除红/黄/绿/框内点 %1/%2/%3/%4，隐藏检测框 %5（误检框 %6）；点云尚未写入磁盘。")
        .arg(s.removedRedPoints).arg(s.removedYellowPoints).arg(removedGreenTotal)
        .arg(s.removedDetectionPoints).arg(hiddenDetectionBoxes)
        .arg(s.falsePositiveBoxesActivated));
    appendLog(QStringLiteral(
        "全局噪点过滤已生成内存快照：红簇 %1，保留/删除簇 %2/%3，删除红点 %4，红区格 %5，删除红区绿点 %6；检测框候选/低置信生效/误检簇/误检框 %7/%8/%9/%10，删除框内点 %11，JSON 隐藏框 %12；黄簇 %13，删除黄簇/点 %14/%15；删除绿浮点 %16。")
        .arg(s.redClusters).arg(s.redKeptClusters).arg(s.removedRedClusters)
        .arg(s.removedRedPoints).arg(s.redRegionCells).arg(s.removedGreenByRed)
        .arg(s.detectionBoxes).arg(s.detectionBoxesActivated)
        .arg(s.falsePositiveBoxClusters).arg(s.falsePositiveBoxesActivated)
        .arg(s.removedDetectionPoints).arg(hiddenDetectionBoxes)
        .arg(s.yellowClusters).arg(s.removedYellowClusters).arg(s.removedYellowPoints)
        .arg(s.removedGreenPoints));
    updateGlobalEditControls();
  });
  calibrationPreviewWatcher_ =
      new QFutureWatcher<CalibrationPreviewTaskResult>(this);
  connect(calibrationPreviewWatcher_,
          &QFutureWatcher<CalibrationPreviewTaskResult>::finished,
          this, [this] {
    const CalibrationPreviewTaskResult result =
        calibrationPreviewWatcher_->result();
    if (result.generation == calibrationPreviewGeneration_) {
      if (!result.error.isEmpty()) {
        if (calibrationCloudStatusLabel_)
          calibrationCloudStatusLabel_->setText(
              QStringLiteral("点云加载失败：%1").arg(result.error));
        appendLog(QStringLiteral("front_lidar 标定预览失败：%1")
                      .arg(result.error));
      } else {
        calibrationCloudView_->setPoints(
            result.preview.points, calibrationResetCloudView_);
        calibrationResetCloudView_ = false;
        if (calibrationCloudStatusLabel_) {
          calibrationCloudStatusLabel_->setText(
              QStringLiteral(
                  "选中轨迹 %1 点 · 匹配 %2 帧 · 运动筛选后加载 %3 帧 · "
                  "显示 %4 点%5")
                  .arg(result.preview.selectedTrajectoryPoints)
                  .arg(result.preview.matchedLidarFrames)
                  .arg(result.preview.loadedLidarFrames)
                  .arg(result.preview.points.size())
                  .arg(result.preview.frameLimitApplied
                           ? QStringLiteral("（已均匀限帧）")
                           : QString()));
        }
      }
    }
    if (calibrationPreviewPending_) {
      calibrationPreviewPending_ = false;
      QTimer::singleShot(
          0, this, &MainWindow::refreshLidarImuCalibrationPreview);
    }
  });
  appendLog(QStringLiteral("系统就绪。默认推理设备：CPU。"));
}

MainWindow::~MainWindow() {
  Q_EMIT cancelRequested();
  if (globalFilterWatcher_ && globalFilterWatcher_->isRunning()) {
    globalFilterWatcher_->waitForFinished();
  }
  if (calibrationPreviewWatcher_ && calibrationPreviewWatcher_->isRunning()) {
    calibrationPreviewWatcher_->waitForFinished();
  }
  workerThread_.quit();
  workerThread_.wait();
}

QWidget* MainWindow::buildControlPanel() {
  auto* container = new QWidget;
  container->setMinimumWidth(430);
  container->setMaximumWidth(680);
  auto* layout = new QVBoxLayout(container);
  layout->setContentsMargins(12, 12, 12, 12);
  layout->addWidget(sectionTitle(QStringLiteral("任务控制台")));
  auto* tabs = new QTabWidget;
  tabs->addTab(buildPathPanel(), QStringLiteral("运行"));
  tabs->addTab(buildParameterPanel(), QStringLiteral("参数"));
  tabs->addTab(buildCalibrationControlPanel(), QStringLiteral("标定"));
  connect(tabs, &QTabWidget::currentChanged, this, [this](int index) {
    if (index == 2) {
      // 每次从运行页进入标定页都重新绑定当前输入。即使路径是通过
      // QFileDialog::setText 等程序化方式更新、漏掉 textEdited 信号，
      // 也绝不继续展示上一个矿山留在内存中的轨迹和点云。
      resetLidarImuCalibration();
    }
  });
  layout->addWidget(tabs, 1);

  auto* buttonLayout = new QHBoxLayout;
  startButton_ = new QPushButton(QStringLiteral("一键运行"));
  startButton_->setObjectName(QStringLiteral("primary"));
  pauseButton_ = new QPushButton(QStringLiteral("暂停"));
  pauseButton_->setObjectName(QStringLiteral("pauseButton"));
  cancelButton_ = new QPushButton(QStringLiteral("取消"));
  cancelButton_->setObjectName(QStringLiteral("danger"));
  pauseButton_->setEnabled(false); cancelButton_->setEnabled(false);
  connect(startButton_, &QPushButton::clicked, this, [this] { startPipeline(); });
  connect(pauseButton_, &QPushButton::clicked, this, &MainWindow::togglePause);
  connect(cancelButton_, &QPushButton::clicked, this, [this] {
    cancelButton_->setEnabled(false);
    statusLabel_->setText(QStringLiteral("● 正在取消"));
    appendLog(QStringLiteral("已提交取消请求；当前 ONNX 单帧完成后将立即停止。"));
    Q_EMIT cancelRequested();
  });
  buttonLayout->addWidget(startButton_, 2); buttonLayout->addWidget(pauseButton_); buttonLayout->addWidget(cancelButton_);
  layout->addLayout(buttonLayout);
  return container;
}

QWidget* MainWindow::buildPathPanel() {
  auto* page = new QWidget;
  auto* pageLayout = new QVBoxLayout(page);
  pageLayout->setContentsMargins(8, 8, 8, 8);
  auto* inputGroup = new QGroupBox(QStringLiteral("路径配置"));
  auto* inputLayout = new QVBoxLayout(inputGroup);
  inputLayout->addWidget(new QLabel(QStringLiteral("rtfbag目录")));
  rtfInputList_ = new QListWidget;
  rtfInputList_->setObjectName(QStringLiteral("rtfInputList"));
  rtfInputList_->setSelectionMode(QAbstractItemView::ExtendedSelection);
  rtfInputList_->setMinimumHeight(82);
  inputLayout->addWidget(rtfInputList_);
  auto* rtfRow = new QHBoxLayout;  // 水平布局容纳列表和按钮
  rtfRow->addWidget(rtfInputList_, 1);  // 列表占据剩余空间
  auto* rtfButtons = new QVBoxLayout;
  auto* rtfAddButton = new QPushButton(QStringLiteral("添加路径"));
  auto* rtfClearButton = new QPushButton(QStringLiteral("清空"));
  rtfAddButton->setObjectName(QStringLiteral("rtfAddPathButton"));
  connect(rtfAddButton, &QPushButton::clicked, this, &MainWindow::addRtfPaths);
  connect(rtfClearButton, &QPushButton::clicked, this, &MainWindow::clearRtfInputs);
  rtfButtons->addWidget(rtfAddButton);
  rtfButtons->addWidget(rtfClearButton);
  rtfButtons->addStretch();
  // inputLayout->addLayout(rtfButtons);
  rtfRow->addLayout(rtfButtons);  // 按钮放在右侧
  inputLayout->addLayout(rtfRow);  // 替换原来的 addWidget(rtfInputList_) 和 addLayout(rtfButtons)

  inputLayout->addWidget(new QLabel(QStringLiteral("data_clip目录")));
  inputList_ = new QListWidget;
  inputList_->setObjectName(QStringLiteral("dataClipInputList"));
  inputList_->setSelectionMode(QAbstractItemView::ExtendedSelection);
  inputList_->setMinimumHeight(82);
  inputLayout->addWidget(inputList_);
  auto* clipRow = new QHBoxLayout;  // 水平布局容纳列表和按钮
  clipRow->addWidget(inputList_, 1);  // 列表占据剩余空间
  auto* inputButtons = new QVBoxLayout;
  auto* addButton = new QPushButton(QStringLiteral("添加路径"));
  auto* clearButton = new QPushButton(QStringLiteral("清空"));
  addButton->setObjectName(QStringLiteral("dataClipAddPathButton"));
  connect(addButton, &QPushButton::clicked, this, &MainWindow::addDataClipPaths);
  connect(clearButton, &QPushButton::clicked, this, &MainWindow::clearDataClipInputs);
  inputButtons->addWidget(addButton);
  inputButtons->addWidget(clearButton);
  inputButtons->addStretch();
  // inputLayout->addLayout(inputButtons);
  clipRow->addLayout(inputButtons);  // 按钮放在右侧
  inputLayout->addLayout(clipRow);  // 替换原来的 addWidget(rtfInputList_) 和 addLayout(rtfButtons)

  // auto* pathSection = new QLabel(QStringLiteral("输出目录与依赖"));
  // pathSection->setObjectName(QStringLiteral("pathSectionTitle"));
  // pathSection->setStyleSheet(QStringLiteral("color:#8ec5ff;font-weight:700;padding-top:8px;"));
  // inputLayout->addWidget(pathSection);
  auto* form = new QFormLayout;
  dataClipOutputEdit_ = pathRow(form, QStringLiteral("data_clip输出"), QString());
  ros2BagOutputEdit_ =
      pathRow(form, QStringLiteral("ROS2 MCAP输出"), QString());
  datasetOutputEdit_ = pathRow(form, QStringLiteral("data_merged输出"), QString());
  inferenceOutputEdit_ = pathRow(form, QStringLiteral("推理输出"), QString());
  refineOutputEdit_ = pathRow(form, QStringLiteral("逐帧精修输出"), QString());
  globalMapOutputEdit_ = pathRow(form, QStringLiteral("全局地图输出"), QString());
  globalDetectionBoxesEdit_ = pathRow(form, QStringLiteral("lidar-后轴中心全局检测框JSON"), QString(),
                                      true, QStringLiteral("JSON (*.json)"),
                                      QStringLiteral("选择全局检测框 JSON"));
  poseRootEdit_ = pathRow(form, QStringLiteral("位姿根目录"), QString());
  const QString projectRoot = QDir::cleanPath(QCoreApplication::applicationDirPath() + QStringLiteral("/.."));
  calibrationEdit_ = pathRow(form, QStringLiteral("标定目录"), projectRoot + QStringLiteral("/data/calibration"));
  lidarImuCalibrationEdit_ = pathRow(
      form, QStringLiteral("雷达-后轴标定目录"),
      projectRoot + QStringLiteral("/data/calibration"));
  lidarImuCalibrationEdit_->setToolTip(
      QStringLiteral("保存目标由命中的源文件确定：<标定包>/sensor-imu_calibration/<原文件名>（兼容既有目录名）；只有点击“保存外参”才创建。"));
  modelEdit_ = pathRow(form, QStringLiteral("ONNX 模型"), projectRoot + QStringLiteral("/onnx/sanet_point_occ_pc.onnx")),
  dataClipOutputEdit_->setObjectName(QStringLiteral("dataClipOutputEdit"));
  ros2BagOutputEdit_->setObjectName(QStringLiteral("ros2BagOutputEdit"));
  ros2BagOutputEdit_->setToolTip(
      QStringLiteral("启用“保存为ROS2 bag”后，每个输入 rtfbag 在此目录生成一个标准 MCAP bag 目录。"));
  datasetOutputEdit_->setObjectName(QStringLiteral("datasetOutputEdit"));
  inferenceOutputEdit_->setObjectName(QStringLiteral("inferenceOutputEdit"));
  refineOutputEdit_->setObjectName(QStringLiteral("refineOutputEdit"));
  globalMapOutputEdit_->setObjectName(QStringLiteral("globalMapOutputEdit"));
  globalDetectionBoxesEdit_->setObjectName(QStringLiteral("globalDetectionBoxesEdit"));
  globalDetectionBoxesEdit_->setProperty("autoManaged", true);
  connect(globalMapOutputEdit_, &QLineEdit::textChanged, this, [this] {
    updateGlobalDetectionBoxesDefaultPath(false);
  });
  connect(globalDetectionBoxesEdit_, &QLineEdit::textEdited, this, [this] {
    globalDetectionBoxesEdit_->setProperty("autoManaged", false);
  });
  poseRootEdit_->setObjectName(QStringLiteral("poseRootEdit"));
  calibrationEdit_->setObjectName(QStringLiteral("calibrationEdit"));
  lidarImuCalibrationEdit_->setObjectName(QStringLiteral("lidarImuCalibrationEdit"));
  modelEdit_->setObjectName(QStringLiteral("modelEdit"));
  connect(dataClipOutputEdit_, &QLineEdit::textChanged, this, [this] {
    invalidateCalibrationWorkspace(QStringLiteral("data_clip 输出路径已改变，请重新打开标定工程。"));
  });
  connect(calibrationEdit_, &QLineEdit::textChanged, this, [this] {
    invalidateCalibrationWorkspace(QStringLiteral("原始标定目录已改变，请重新打开标定工程。"));
  });
  inputLayout->addLayout(form);
  pageLayout->addWidget(inputGroup);

  auto* stageGroup = new QGroupBox(QStringLiteral("2 · 处理阶段"));
  auto* stageForm = new QFormLayout(stageGroup);
  const auto stageRow = [this, stageForm](const QString& label, bool checked, const QString& tip,
                                          const std::function<void(bool)>& setter,
                                          QPushButton** runButton, const std::function<void()>& runner,
                                          QPushButton** visualButton = nullptr,
                                          const std::function<void(bool)>& visualSetter = {}) {
    auto* row = new QWidget;
    auto* layout = new QHBoxLayout(row);
    layout->setContentsMargins(0, 0, 0, 0);
    auto* enabled = new QCheckBox;
    if (label == QStringLiteral("原始数据合并")) enabled->setObjectName(QStringLiteral("datasetStageInclude"));
    else if (label == QStringLiteral("OCC推理")) enabled->setObjectName(QStringLiteral("inferenceStageInclude"));
    else if (label == QStringLiteral("逐帧精修")) enabled->setObjectName(QStringLiteral("refineStageInclude"));
    else if (label == QStringLiteral("合并地图")) enabled->setObjectName(QStringLiteral("mergeStageInclude"));
    enabled->setChecked(checked);
    enabled->setToolTip(tip);
    connect(enabled, &QCheckBox::toggled, this, setter);
    *runButton = new QPushButton(QStringLiteral("运行"));
    (*runButton)->setToolTip(QStringLiteral("仅运行此阶段；会优先读取已选择数据，未选择时读取对应路径。"));
    connect(*runButton, &QPushButton::clicked, this, runner);
    layout->addWidget(enabled, 0, Qt::AlignVCenter);
    layout->addStretch(1);
    layout->addWidget(*runButton);
    if (visualButton != nullptr) {
      *visualButton = new QPushButton(QStringLiteral("可视化"));
      (*visualButton)->setCheckable(true);
      (*visualButton)->setChecked(false);
      (*visualButton)->setToolTip(QStringLiteral("默认关闭以减少点云读取和 UI 传输开销；按下后常亮。"));
      connect(*visualButton, &QPushButton::toggled, this, visualSetter);
      layout->addWidget(*visualButton);
    }
    stageForm->addRow(label, row);
  };
  stageRow(QStringLiteral("rtfbag->clip"), runRtfStageInBatch_,
           QStringLiteral("调用项目内 rtf2ros.sh，将所选 rtfbag 转换为 data_clip。"),
           [this](bool value) { runRtfStageInBatch_ = value; },
           &rtfRunButton_, [this] { runRtfStage(); });
  stageRow(QStringLiteral("原始数据合并"), settings_.runDatasetStage,
           QStringLiteral("处理 .bag、四雷达、相机和组合导航后轴数据。"),
           [this](bool value) { settings_.runDatasetStage = value; notifySettingsChanged(); },
           &datasetRunButton_, [this] { runDatasetStage(); });
  stageRow(QStringLiteral("OCC推理"), settings_.runInferenceStage,
           QStringLiteral("纯 C++ 体素化、ONNX 和 CenterPoint 后处理。"),
           [this](bool value) { settings_.runInferenceStage = value; notifySettingsChanged(); },
           &inferenceRunButton_, [this] { runInferenceStage(); }, &inferenceVisualButton_,
           [this](bool enabled) { toggleInferenceVisualization(enabled); });
  stageRow(QStringLiteral("逐帧精修"), settings_.runRefineStage,
           QStringLiteral("执行红区修正、裁剪和统计；检测框过滤已迁移到全局精修。"),
           [this](bool value) { settings_.runRefineStage = value; notifySettingsChanged(); },
           &refineRunButton_, [this] { runRefineStage(); }, &refineVisualButton_,
           [this](bool enabled) { toggleRefineVisualization(enabled); });
  stageRow(QStringLiteral("合并地图"), settings_.merge.enabled,
           QStringLiteral("将 refined_frames 按 pose.json 与 lidar-后轴中心 外参直接合成为全局地图。"),
           [this](bool value) { settings_.merge.enabled = value; notifySettingsChanged(); },
           &mergeRunButton_, [this] { runMergeStage(); }, &mergeVisualButton_,
           [this](bool enabled) { toggleMergeVisualization(enabled); });
  rtfRunButton_->setObjectName(QStringLiteral("rtfRunButton"));
  datasetRunButton_->setObjectName(QStringLiteral("datasetRunButton"));
  inferenceRunButton_->setObjectName(QStringLiteral("inferenceRunButton"));
  inferenceVisualButton_->setObjectName(QStringLiteral("inferenceVisualButton"));
  refineRunButton_->setObjectName(QStringLiteral("refineRunButton"));
  mergeRunButton_->setObjectName(QStringLiteral("mergeRunButton"));
  refineVisualButton_->setObjectName(QStringLiteral("refineVisualButton"));
  mergeVisualButton_->setObjectName(QStringLiteral("mergeVisualButton"));
  pageLayout->addWidget(stageGroup);
  pageLayout->addStretch();
  auto* scroll = new QScrollArea;
  scroll->setWidgetResizable(true);
  scroll->setWidget(page);
  return scroll;
}

QLineEdit* MainWindow::pathRow(QFormLayout* form, const QString& label, const QString& initial,
                               bool filePath, const QString& fileFilter,
                               const QString& fileDialogTitle) {
  auto* row = new QWidget;
  auto* layout = new QHBoxLayout(row);
  layout->setContentsMargins(0, 0, 0, 0);
  auto* edit = new QLineEdit(initial);
  auto* browse = new QToolButton;
  browse->setText(QStringLiteral("…"));
  connect(browse, &QToolButton::clicked, this, [this, edit, filePath, fileFilter, fileDialogTitle] {
    if (filePath) {
      const QString title = fileDialogTitle.isEmpty() ? QStringLiteral("选择文件") : fileDialogTitle;
      const QString filter = fileFilter.isEmpty() ? QStringLiteral("所有文件 (*)") : fileFilter;
      const QString file = selectPath(this, title, edit->text(), QFileDialog::AnyFile, filter);
      if (!file.isEmpty()) edit->setText(file);
    } else chooseDirectory(edit);
  });
  layout->addWidget(edit, 1); layout->addWidget(browse);
  form->addRow(label, row);
  return edit;
}

QWidget* MainWindow::buildParameterPanel() {
  auto* panel = new QWidget;
  auto* layout = new QVBoxLayout(panel);
  layout->setContentsMargins(0, 0, 0, 0);
  parameterScroll_ = new QScrollArea;
  parameterScroll_->setWidgetResizable(true);
  parameterScroll_->setWidget(buildParameterTabs());
  layout->addWidget(parameterScroll_, 1);

  auto* actionBar = new QWidget;
  auto* actions = new QHBoxLayout(actionBar);
  actions->setContentsMargins(8, 6, 8, 6);
  auto* reset = new QPushButton(QStringLiteral("重置"));
  auto* save = new QPushButton(QStringLiteral("保存"));
  reset->setObjectName(QStringLiteral("resetParametersButton"));
  save->setObjectName(QStringLiteral("saveParametersButton"));
  reset->setToolTip(QStringLiteral("重新读取项目根目录 config.yaml，并刷新全部参数控件。"));
  save->setToolTip(QStringLiteral("将当前 UI 参数保存到项目根目录 config.yaml。"));
  connect(reset, &QPushButton::clicked, this, &MainWindow::resetSettingsFromConfig);
  connect(save, &QPushButton::clicked, this, &MainWindow::saveSettingsToConfig);
  actions->addStretch();
  actions->addWidget(reset);
  actions->addWidget(save);
  layout->addWidget(actionBar);
  return panel;
}

QWidget* MainWindow::buildParameterTabs() {
  auto* tabs = new QTabWidget;
  parameterTabs_ = tabs;
  tabs->setTabPosition(QTabWidget::West);
  QFormLayout* datasetForm;
  QWidget* datasetPage = formPage(&datasetForm);
  integerParameter(datasetForm, QStringLiteral("并行任务数"), settings_.dataset.maxWorkers, 1, 64,
                   QStringLiteral("机械盘建议 2~4，NVMe 可逐步提高；过高会争抢内存与 I/O。"),
                   [this](int value) { settings_.dataset.maxWorkers = value; notifySettingsChanged(); });
  integerParameter(datasetForm, QStringLiteral("雷达抽帧步长"), settings_.dataset.maxSweeps, 1, 100,
                   QStringLiteral("每 N 帧雷达点云取一帧；越小保留越密，推理时间线性增加。"),
                   [this](int value) { settings_.dataset.maxSweeps = value; notifySettingsChanged(); });
  integerParameter(datasetForm, QStringLiteral("图像抽帧步长"), settings_.dataset.imageSamplingStride, 1, 100,
                   QStringLiteral("每 N 帧图像取一帧；1 表示保留全部可解码图像并逐帧匹配后轴轨迹。"),
                   [this](int value) { settings_.dataset.imageSamplingStride = value; notifySettingsChanged(); });
  auto* smoothNavigation = boolParameter(
      datasetForm, QStringLiteral("组合导航轨迹平滑"),
      settings_.dataset.smoothNavigationTrajectory,
      QStringLiteral("按矿车最高 20 km/h 的运动约束剔除孤立 XYZ 跳点并短窗平滑；仅作用于处理内存，不改原始后轴轨迹文件。"),
      [this](bool enabled) { setNavigationTrajectorySmoothing(enabled); });
  smoothNavigation->setObjectName(QStringLiteral("smoothNavigationTrajectoryCheck"));
  doubleParameter(datasetForm, QStringLiteral("雷达同步/ms"), settings_.dataset.lidarSyncToleranceNs / 1e6, 0, 500, 1, 1,
                  QStringLiteral("四雷达最近邻最大时间差；错位时降低，丢帧多时谨慎提高。"),
                  [this](double value) { settings_.dataset.lidarSyncToleranceNs = static_cast<std::int64_t>(value * 1e6); notifySettingsChanged(); });
  doubleParameter(datasetForm, QStringLiteral("图像-后轴同步/ms"), settings_.dataset.cameraSyncToleranceNs / 1e6, 0, 1000, 5, 1,
                  QStringLiteral("图像时间戳匹配最近后轴轨迹点的最大时间差；高速场景不建议超过 100ms。"),
                  [this](double value) { settings_.dataset.cameraSyncToleranceNs = static_cast<std::int64_t>(value * 1e6); notifySettingsChanged(); });
  doubleParameter(datasetForm, QStringLiteral("雷达-后轴同步/ms"), settings_.dataset.imuSyncToleranceNs / 1e6, 0, 2000, 10, 1,
                  QStringLiteral("雷达时间戳匹配最近后轴轨迹点的最大时间差；同步异常应优先修复时间源。"),
                  [this](double value) { settings_.dataset.imuSyncToleranceNs = static_cast<std::int64_t>(value * 1e6); notifySettingsChanged(); });
  boolParameter(datasetForm, QStringLiteral("合并四雷达"), settings_.dataset.mergeLidars,
                QStringLiteral("关闭时要求输入 bag 已存在 bin/LIDAR_*.bin。"),
                [this](bool value) { settings_.dataset.mergeLidars = value; notifySettingsChanged(); });
  boolParameter(datasetForm, QStringLiteral("复制相机"), settings_.dataset.copyCameras,
                QStringLiteral("纯点云交付可关闭；完整标准数据集应保持开启。"),
                [this](bool value) { settings_.dataset.copyCameras = value; notifySettingsChanged(); });
  auto* saveRos2Mcap = boolParameter(
      datasetForm, QStringLiteral("保存为ROS2 bag"),
      settings_.dataset.saveRos2Mcap,
      QStringLiteral("rtfbag→clip 同一遍读取中并行写入 MCAP；雷达、后轴组合导航和相机均保留为标准 ROS2 消息。"),
      [this](bool value) {
        settings_.dataset.saveRos2Mcap = value;
        notifySettingsChanged();
      });
  saveRos2Mcap->setObjectName(QStringLiteral("saveRos2McapCheck"));
  boolParameter(datasetForm, QStringLiteral("跳过完整输出"), settings_.dataset.skipCompleted,
                QStringLiteral("参数变化需要复算时关闭。"),
                [this](bool value) { settings_.dataset.skipCompleted = value; notifySettingsChanged(); });
  boolParameter(datasetForm, QStringLiteral("允许清理源目录"), settings_.dataset.destructiveSourceCleanup,
                QStringLiteral("危险：会修改源数据。默认必须关闭。"),
                [this](bool value) { settings_.dataset.destructiveSourceCleanup = value; notifySettingsChanged(); });
  for (std::size_t box = 0; box < settings_.dataset.truckRemovalBoxes.size(); ++box) {
    for (int axis = 0; axis < 3; ++axis) {
      const QString axisName = QStringLiteral("XYZ").mid(axis, 1);
      doubleParameter(datasetForm, QStringLiteral("车身%1 %2最小").arg(box + 1).arg(axisName),
                      settings_.dataset.truckRemovalBoxes[box].minimum[axis], -30, 30, 0.1, 2,
                      QStringLiteral("车体坐标删除盒；请结合叠加视图逐轴调整。"),
                      [this, box, axis](double value) { settings_.dataset.truckRemovalBoxes[box].minimum[axis] = value; notifySettingsChanged(); });
      doubleParameter(datasetForm, QStringLiteral("车身%1 %2最大").arg(box + 1).arg(axisName),
                      settings_.dataset.truckRemovalBoxes[box].maximum[axis], -30, 30, 0.1, 2,
                      QStringLiteral("最小值不得大于最大值；范围过大会误删真实目标。"),
                      [this, box, axis](double value) { settings_.dataset.truckRemovalBoxes[box].maximum[axis] = value; notifySettingsChanged(); });
    }
  }
  tabs->addTab(datasetPage, QStringLiteral("数据"));

  QFormLayout* inferenceForm;
  QWidget* inferencePage = formPage(&inferenceForm);
  auto* backend = new QComboBox;
  backend->addItem(QStringLiteral("CPU（默认）"), static_cast<int>(DeviceBackend::Cpu));
  backend->addItem(OnnxSession::gpuAvailable() ? QStringLiteral("GPU（CUDA）") : QStringLiteral("GPU（当前运行库不可用）"),
                   static_cast<int>(DeviceBackend::Gpu));
  if (!OnnxSession::gpuAvailable()) {
    auto* model = qobject_cast<QStandardItemModel*>(backend->model());
    if (model) model->item(1)->setEnabled(false);
  }
  backend->setToolTip(QStringLiteral("程序始终默认 CPU；只有在此处手动选择才使用 GPU。"));
  connect(backend, qOverload<int>(&QComboBox::currentIndexChanged), this, [this, backend](int) {
    settings_.inference.backend = static_cast<DeviceBackend>(backend->currentData().toInt()); notifySettingsChanged();
  });
  inferenceForm->addRow(QStringLiteral("推理设备"), backend);
  integerParameter(inferenceForm, QStringLiteral("CPU 线程"), settings_.inference.cpuThreads, 0, 128,
                   QStringLiteral("本机真实帧基准推荐 10；0 由 ORT 自动决定。线程过多会争抢内存带宽，反而增加延迟。"),
                   [this](int value) { settings_.inference.cpuThreads = value; notifySettingsChanged(); });
  integerParameter(inferenceForm, QStringLiteral("图间线程"), settings_.inference.interOpThreads, 0, 32,
                   QStringLiteral("单帧流式通常保持 0。"),
                   [this](int value) { settings_.inference.interOpThreads = value; notifySettingsChanged(); });
  boolParameter(inferenceForm, QStringLiteral("ORT 并行图执行"), settings_.inference.parallelExecution,
                QStringLiteral("仅在基准测试确认更快后启用。"),
                [this](bool value) { settings_.inference.parallelExecution = value; notifySettingsChanged(); });
  integerParameter(inferenceForm, QStringLiteral("加载维数"), settings_.inference.loadDim, 4, 16,
                   QStringLiteral("当前 BIN 为 xyzirt=6；设置错误会导致整文件错位。"),
                   [this](int value) { settings_.inference.loadDim = value; notifySettingsChanged(); });
  integerParameter(inferenceForm, QStringLiteral("使用维数"), settings_.inference.useDim, 4, 16,
                   QStringLiteral("模型使用 xyz+intensity=4，必须与训练一致。"),
                   [this](int value) { settings_.inference.useDim = value; notifySettingsChanged(); });
  integerParameter(inferenceForm, QStringLiteral("每柱最大点"), settings_.inference.maxPointsPerVoxel, 1, 64,
                   QStringLiteral("模型契约参数，当前 ONNX 固定 20。"),
                   [this](int value) { settings_.inference.maxPointsPerVoxel = value; notifySettingsChanged(); });
  integerParameter(inferenceForm, QStringLiteral("最大柱数"), settings_.inference.maxVoxels, 1000, 100000,
                   QStringLiteral("模型契约参数，当前 ONNX 固定 50000。"),
                   [this](int value) { settings_.inference.maxVoxels = value; notifySettingsChanged(); });
  doubleParameter(inferenceForm, QStringLiteral("检测阈值"), settings_.inference.scoreThreshold, 0.1, 1.0, 0.01, 3,
                  QStringLiteral("误检多时提高，漏检多时缓慢降低；模型内部最低为 0.1。"),
                  [this](double value) { settings_.inference.scoreThreshold = static_cast<float>(value); notifySettingsChanged(); });
  doubleParameter(inferenceForm, QStringLiteral("NMS IoU"), settings_.inference.nmsIouThreshold, 0.01, 0.95, 0.01, 3,
                  QStringLiteral("重复框多时降低，邻近目标互相抑制时提高。"),
                  [this](double value) { settings_.inference.nmsIouThreshold = static_cast<float>(value); notifySettingsChanged(); });
  integerParameter(inferenceForm, QStringLiteral("NMS 前上限"), settings_.inference.nmsPreMax, 100, 5000,
                   QStringLiteral("密集场景可增大，但 CPU NMS 耗时会增加。"),
                   [this](int value) { settings_.inference.nmsPreMax = value; notifySettingsChanged(); });
  integerParameter(inferenceForm, QStringLiteral("NMS 后上限"), settings_.inference.nmsPostMax, 1, 500,
                   QStringLiteral("原模型每任务为 83。"),
                   [this](int value) { settings_.inference.nmsPostMax = value; notifySettingsChanged(); });
  boolParameter(inferenceForm, QStringLiteral("保存检测"), settings_.inference.saveDetections, QStringLiteral("写 det JSON/BIN。"),
                [this](bool value) { settings_.inference.saveDetections = value; notifySettingsChanged(); });
  boolParameter(inferenceForm, QStringLiteral("保存 OCC"), settings_.inference.saveOccupancy, QStringLiteral("写 NumPy 兼容 NPZ。"),
                [this](bool value) { settings_.inference.saveOccupancy = value; notifySettingsChanged(); });
  boolParameter(inferenceForm, QStringLiteral("保存语义 PCD"), settings_.inference.saveSemanticPcd, QStringLiteral("地面精修依赖此输出。"),
                [this](bool value) { settings_.inference.saveSemanticPcd = value; notifySettingsChanged(); });
  enumParameter(inferenceForm, QStringLiteral("PCD 显示模式"),
                settings_.inference.pcdOverlayMode ? QStringLiteral("OCC 体素叠加") : QStringLiteral("原始点语义着色"),
                {QStringLiteral("原始点语义着色"), QStringLiteral("OCC 体素叠加")},
                QStringLiteral("后处理使用原始点语义着色；体素叠加主要用于审查网络 OCC。"),
                [this](const QString& value) {
                  settings_.inference.pcdOverlayMode = value == QStringLiteral("OCC 体素叠加");
                  notifySettingsChanged();
                });
  boolParameter(inferenceForm, QStringLiteral("保存 BEV 图片"), settings_.inference.savePng, QStringLiteral("批量编码会增加 I/O。"),
                [this](bool value) { settings_.inference.savePng = value; notifySettingsChanged(); });
  tabs->addTab(inferencePage, QStringLiteral("推理"));

  QFormLayout* refineForm;
  QWidget* refinePage = formPage(&refineForm);
  parameterGroup(refineForm, QStringLiteral("低矮红区修正"),
                 QStringLiteral("BEV 连通域、高度判断和语义改绿。"),
                 settings_.refine.lowRegionGroupEnabled, [this](bool value) {
                   settings_.refine.lowRegionGroupEnabled = value; notifySettingsChanged();
                 });
  enumParameter(refineForm, QStringLiteral("高度模式"), settings_.refine.mode, {"point", "region"},
                QStringLiteral("坡面优先 point；region 对整片做单一高度判断。"),
                [this](const QString& value) { settings_.refine.mode = value; notifySettingsChanged(); });
  doubleParameter(refineForm, QStringLiteral("BEV 网格/m"), settings_.refine.gridSize, 0.05, 2.0, 0.05, 3,
                  QStringLiteral("越小越精细，内存/耗时按平方增加。"),
                  [this](double value) { settings_.refine.gridSize = static_cast<float>(value); notifySettingsChanged(); });
  integerParameter(refineForm, QStringLiteral("膨胀格数"), settings_.refine.dilateCells, 0, 30,
                   QStringLiteral("碎红连不上时增大，独立区域粘连时减小。"),
                   [this](int value) { settings_.refine.dilateCells = value; notifySettingsChanged(); });
  integerParameter(refineForm, QStringLiteral("面积阈值/格"), settings_.refine.areaThresholdCells, 0, 100000,
                   QStringLiteral("仅小于此面积的组件参与改绿。"),
                   [this](int value) { settings_.refine.areaThresholdCells = value; notifySettingsChanged(); });
  doubleParameter(refineForm, QStringLiteral("高度阈值/m"), settings_.refine.heightThreshold, -5, 10, 0.01, 3,
                  QStringLiteral("绝对车体 Z；结合坡路预览微调。"),
                  [this](double value) { settings_.refine.heightThreshold = static_cast<float>(value); notifySettingsChanged(); });
  enumParameter(refineForm, QStringLiteral("区域高度统计"), settings_.refine.heightStatistic,
                {"p95", "max", "mean", "median"}, QStringLiteral("p95 对少量高点更稳健。"),
                [this](const QString& value) { settings_.refine.heightStatistic = value; notifySettingsChanged(); });
  enumParameter(refineForm, QStringLiteral("连通邻域"), QString::number(settings_.refine.connectivity), {"4", "8"},
                QStringLiteral("8 可连接斜向格，4 更严格分离。"),
                [this](const QString& value) { settings_.refine.connectivity = value.toInt(); notifySettingsChanged(); });
  parameterGroup(refineForm, QStringLiteral("坡面恢复"),
                 QStringLiteral("保护起伏路面，避免低矮红区修正覆盖真实坡面。"),
                 settings_.refine.slopeRestoreGroupEnabled, [this](bool value) {
                   settings_.refine.slopeRestoreGroupEnabled = value; notifySettingsChanged();
                 });
  doubleParameter(refineForm, QStringLiteral("坡面恢复格/m"), settings_.refine.restoreCellSize, 0.02, 2, 0.02, 3,
                  QStringLiteral("越小越局部，噪声敏感度越高。"),
                  [this](double value) { settings_.refine.restoreCellSize = static_cast<float>(value); notifySettingsChanged(); });
  doubleParameter(refineForm, QStringLiteral("坡面 Z 跨度/m"), settings_.refine.restoreZRange, 0, 3, 0.02, 3,
                  QStringLiteral("局部 Z 跨度超过该值时恢复原 unfree。"),
                  [this](double value) { settings_.refine.restoreZRange = static_cast<float>(value); notifySettingsChanged(); });
  QCheckBox* greenSamplingGroup = parameterGroup(refineForm, QStringLiteral("绿色降采样"),
                 QStringLiteral("所有帧和所有场景合成全局地图后，对整张地图的绿色地面统一执行一次体素采样。"),
                 settings_.refine.greenSamplingGroupEnabled, [this](bool value) {
                   settings_.refine.greenSamplingGroupEnabled = value;
                   settings_.refine.greenVoxelScope = value ? QStringLiteral("local") : QStringLiteral("off");
                   notifySettingsChanged();
                 });
  greenSamplingGroup->setObjectName(QStringLiteral("greenSamplingGroup"));
  QDoubleSpinBox* greenVoxelSpin = doubleParameter(refineForm, QStringLiteral("全局绿色体素/m"), settings_.refine.greenVoxelSize, 0, 2, 0.05, 3,
                  QStringLiteral("所有点变换到世界坐标并完成全局汇总后执行；每个体素最多保留一个绿点。相邻体素中的点距仍可能小于体素边长。"),
                  [this](double value) { settings_.refine.greenVoxelSize = value; notifySettingsChanged(); });
  greenVoxelSpin->setObjectName(QStringLiteral("mergeGreenVoxelSizeSpin"));
  QCheckBox* redSamplingGroup = parameterGroup(refineForm, QStringLiteral("红色降采样"),
                 QStringLiteral("所有帧和所有场景合成全局地图后，对整张地图的红色障碍点统一执行一次体素采样。"),
                 settings_.refine.redSamplingGroupEnabled, [this](bool value) {
                   settings_.refine.redSamplingGroupEnabled = value;
                   notifySettingsChanged();
                 });
  redSamplingGroup->setObjectName(QStringLiteral("redSamplingGroup"));
  QDoubleSpinBox* redVoxelSpin = doubleParameter(refineForm, QStringLiteral("全局红色体素/m"), settings_.refine.redVoxelSize, 0, 2, 0.05, 3,
                  QStringLiteral("全局汇总完成后使用独立体素尺寸和占用表；0 表示不采样。相邻体素中的点距仍可能小于体素边长。"),
                  [this](double value) { settings_.refine.redVoxelSize = value; notifySettingsChanged(); });
  redVoxelSpin->setObjectName(QStringLiteral("mergeRedVoxelSizeSpin"));
  parameterGroup(refineForm, QStringLiteral("输出筛选与裁剪"),
                 QStringLiteral("控制最终保存白名单、车体局部范围和已有文件策略。"),
                 settings_.refine.outputFilterGroupEnabled, [this](bool value) {
                   settings_.refine.outputFilterGroupEnabled = value; notifySettingsChanged();
                 });
  boolParameter(refineForm, QStringLiteral("仅保留关键标签"), settings_.refine.keepByOccupancyAndBoxes, QStringLiteral("仅保留标签 1/4/6 与红/黄/绿关键颜色；随后按裁剪后的 det JSON 重新追加完整检测框线。"), [this](bool v){settings_.refine.keepByOccupancyAndBoxes=v;notifySettingsChanged();});
  boolParameter(refineForm, QStringLiteral("局部矩形裁剪"), settings_.refine.cropEnabled, QStringLiteral("在车体坐标中裁剪后再合图。"), [this](bool v){settings_.refine.cropEnabled=v;notifySettingsChanged();});
  doubleParameter(refineForm, QStringLiteral("前向距离/m"), settings_.refine.cropForward, 0, 200, 0.5, 1, QStringLiteral("+Y 前向保留距离。"), [this](double v){settings_.refine.cropForward=v;notifySettingsChanged();});
  doubleParameter(refineForm, QStringLiteral("后向距离/m"), settings_.refine.cropBackward, 0, 100, 0.5, 1, QStringLiteral("-Y 后向保留距离。"), [this](double v){settings_.refine.cropBackward=v;notifySettingsChanged();});
  doubleParameter(refineForm, QStringLiteral("完整宽度/m"), settings_.refine.cropWidth, 0.1, 300, 0.5, 1, QStringLiteral("内部使用 ±宽度/2。"), [this](double v){settings_.refine.cropWidth=v;notifySettingsChanged();});
  boolParameter(refineForm, QStringLiteral("跳过已有精修"), settings_.refine.skipExisting, QStringLiteral("参数改变后复算需关闭。"), [this](bool v){settings_.refine.skipExisting=v;notifySettingsChanged();});
  tabs->addTab(refinePage, QStringLiteral("逐帧精修"));

  QFormLayout* mergeForm;
  QWidget* mergePage = formPage(&mergeForm);
  enumParameter(mergeForm, QStringLiteral("四元数顺序"), settings_.merge.quaternionOrder, {"xyzw", "wxyz"},
                QStringLiteral("当前数据为 xyzw；选错会导致地图旋转畸变。"), [this](const QString& v){settings_.merge.quaternionOrder=v;notifySettingsChanged();});
  enumParameter(mergeForm, QStringLiteral("位姿方向"), settings_.merge.poseDirection, {"pose_to_world", "world_to_pose"},
                QStringLiteral("默认车体到世界。"), [this](const QString& v){settings_.merge.poseDirection=v;notifySettingsChanged();});
  boolParameter(mergeForm, QStringLiteral("相对首帧"), settings_.merge.relativeToFirst, QStringLiteral("便于局部查看，但改变绝对坐标。"), [this](bool v){settings_.merge.relativeToFirst=v;notifySettingsChanged();});
  doubleParameter(mergeForm, QStringLiteral("位姿容差/ms"), settings_.merge.maxPoseDifferenceNs/1e6, 0, 1000, 1, 1,
                  QStringLiteral("高速运动场景建议收紧。"), [this](double v){settings_.merge.maxPoseDifferenceNs=static_cast<std::int64_t>(v*1e6);notifySettingsChanged();});

  auto* pcdMergeGroup = new QGroupBox(QStringLiteral("直接合并多个 PCD"));
  pcdMergeGroup->setObjectName(QStringLiteral("pcdMergeGroup"));
  auto* pcdMergeLayout = new QVBoxLayout(pcdMergeGroup);
  auto* explanation = new QLabel(QStringLiteral(
      "按选择顺序原样追加点数据，不执行坐标变换、筛选、降采样或属性重算。"
      "输入文件的字段布局必须完全一致，最终文件统一保存为 binary_compressed。"));
  explanation->setWordWrap(true);
  pcdMergeLayout->addWidget(explanation);

  pcdMergeInputList_ = new QListWidget;
  pcdMergeInputList_->setObjectName(QStringLiteral("pcdMergeInputList"));
  const int fiveVisibleRows = pcdMergeInputList_->frameWidth() * 2 +
                              (pcdMergeInputList_->fontMetrics().height() + 8) * 5;
  pcdMergeInputList_->setFixedHeight(fiveVisibleRows);
  pcdMergeInputList_->setSelectionMode(QAbstractItemView::ExtendedSelection);
  for (const fs::path& path : pcdMergeInputs_)
    pcdMergeInputList_->addItem(QString::fromStdString(path.string()));
  pcdMergeLayout->addWidget(pcdMergeInputList_);

  auto* inputActions = new QHBoxLayout;
  auto* chooseInputs = new QPushButton(QStringLiteral("选择 PCD 文件…"));
  chooseInputs->setObjectName(QStringLiteral("choosePcdMergeInputsButton"));
  auto* clearInputs = new QPushButton(QStringLiteral("清空列表"));
  clearInputs->setObjectName(QStringLiteral("clearPcdMergeInputsButton"));
  connect(chooseInputs, &QPushButton::clicked, this, &MainWindow::choosePcdMergeInputs);
  connect(clearInputs, &QPushButton::clicked, this, [this] {
    pcdMergeInputs_.clear();
    if (pcdMergeInputList_) pcdMergeInputList_->clear();
    if (pcdMergeStatusLabel_) pcdMergeStatusLabel_->setText(QStringLiteral("尚未选择输入文件"));
  });
  inputActions->addWidget(chooseInputs, 1);
  inputActions->addWidget(clearInputs);
  pcdMergeLayout->addLayout(inputActions);

  auto* outputRow = new QHBoxLayout;
  outputRow->addWidget(new QLabel(QStringLiteral("总地图文件")));
  pcdMergeOutputEdit_ = new QLineEdit(pcdMergeOutput_);
  pcdMergeOutputEdit_->setObjectName(QStringLiteral("pcdMergeOutputEdit"));
  pcdMergeOutputEdit_->setPlaceholderText(QStringLiteral("请选择最终保存路径和文件名.pcd"));
  connect(pcdMergeOutputEdit_, &QLineEdit::textChanged, this,
          [this](const QString& value) { pcdMergeOutput_ = value; });
  auto* chooseOutput = new QToolButton;
  chooseOutput->setObjectName(QStringLiteral("choosePcdMergeOutputButton"));
  chooseOutput->setText(QStringLiteral("浏览…"));
  connect(chooseOutput, &QToolButton::clicked, this, [this] {
    const QString selected = selectPath(
        this, QStringLiteral("保存合并后的总 PCD 地图"), pcdMergeOutput_,
        QFileDialog::AnyFile, QStringLiteral("PCD 点云 (*.pcd)"));
    if (selected.isEmpty()) return;
    QString path = selected;
    if (!path.endsWith(QStringLiteral(".pcd"), Qt::CaseInsensitive)) path += QStringLiteral(".pcd");
    pcdMergeOutput_ = path;
    if (pcdMergeOutputEdit_) pcdMergeOutputEdit_->setText(path);
  });
  outputRow->addWidget(pcdMergeOutputEdit_, 1);
  outputRow->addWidget(chooseOutput);
  pcdMergeLayout->addLayout(outputRow);

  pcdMergeRunButton_ = new QPushButton(QStringLiteral("执行 PCD 合并"));
  pcdMergeRunButton_->setObjectName(QStringLiteral("mergeSelectedPcdFilesButton"));
  pcdMergeRunButton_->setMinimumHeight(38);
  connect(pcdMergeRunButton_, &QPushButton::clicked,
          this, &MainWindow::mergeSelectedPcdFiles);
  pcdMergeStatusLabel_ = new QLabel(
      pcdMergeInputs_.empty() ? QStringLiteral("尚未选择输入文件")
                              : QStringLiteral("已选择 %1 个 PCD 文件").arg(pcdMergeInputs_.size()));
  pcdMergeStatusLabel_->setObjectName(QStringLiteral("pcdMergeStatusLabel"));
  pcdMergeStatusLabel_->setWordWrap(true);
  pcdMergeLayout->addWidget(pcdMergeRunButton_);
  pcdMergeLayout->addWidget(pcdMergeStatusLabel_);
  mergeForm->addRow(pcdMergeGroup);
  tabs->addTab(mergePage, QStringLiteral("合并地图"));

  QFormLayout* globalForm;
  QWidget* globalPage = formPage(&globalForm);
  auto* globalActionsWidget = new QWidget;
  auto* globalActions = new QGridLayout(globalActionsWidget);
  globalActions->setContentsMargins(0, 0, 0, 4);
  globalActions->setHorizontalSpacing(6);
  globalActions->setVerticalSpacing(6);
  globalFilterRunButton_ = new QPushButton(QStringLiteral("运行"));
  manualUndoButton_ = new QPushButton(QStringLiteral("回退"));
  manualRedoButton_ = new QPushButton(QStringLiteral("前进"));
  globalSaveButton_ = new QPushButton(QStringLiteral("保存"));
  saveDetectionBoxesWithGlobalButton_ = new QPushButton(QStringLiteral("框随点云保存"));
  globalFilterRunButton_->setObjectName(QStringLiteral("globalFilterRunButton"));
  manualUndoButton_->setObjectName(QStringLiteral("manualUndoButton"));
  manualRedoButton_->setObjectName(QStringLiteral("manualRedoButton"));
  globalSaveButton_->setObjectName(QStringLiteral("globalSaveButton"));
  saveDetectionBoxesWithGlobalButton_->setObjectName(
      QStringLiteral("saveDetectionBoxesWithGlobalButton"));
  saveDetectionBoxesWithGlobalButton_->setCheckable(true);
  saveDetectionBoxesWithGlobalButton_->setChecked(true);
  globalSaveButton_->setMinimumHeight(38);
  saveDetectionBoxesWithGlobalButton_->setMinimumHeight(38);
  globalSaveButton_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  saveDetectionBoxesWithGlobalButton_->setSizePolicy(
      QSizePolicy::Expanding, QSizePolicy::Fixed);
  manualUndoButton_->setEnabled(false);
  manualRedoButton_->setEnabled(false);
  globalSaveButton_->setEnabled(false);
  globalActions->addWidget(globalFilterRunButton_, 0, 0);
  globalActions->addWidget(manualUndoButton_, 0, 1);
  globalActions->addWidget(manualRedoButton_, 0, 2);
  globalActions->addWidget(globalSaveButton_, 1, 0, 1, 3);
  globalActions->addWidget(saveDetectionBoxesWithGlobalButton_, 2, 0, 1, 3);
  for (int column = 0; column < 3; ++column)
    globalActions->setColumnStretch(column, 1);
  globalForm->addRow(globalActionsWidget);

  auto* saveFormatWidget = new QWidget;
  auto* saveFormatLayout = new QHBoxLayout(saveFormatWidget);
  saveFormatLayout->setContentsMargins(0, 0, 0, 0);
  saveFormatLayout->setSpacing(14);
  saveGlobalAsIntensityButton_ =
      new QRadioButton(QStringLiteral("按点云强度保存"));
  saveGlobalAsRgbButton_ = new QRadioButton(QStringLiteral("按RGB保存"));
  saveGlobalAsIntensityButton_->setObjectName(
      QStringLiteral("saveGlobalAsIntensityButton"));
  saveGlobalAsRgbButton_->setObjectName(QStringLiteral("saveGlobalAsRgbButton"));
  auto* saveFormatGroup = new QButtonGroup(saveFormatWidget);
  saveFormatGroup->setExclusive(true);
  saveFormatGroup->addButton(saveGlobalAsIntensityButton_);
  saveFormatGroup->addButton(saveGlobalAsRgbButton_);
  saveGlobalAsRgbButton_->setChecked(true);
  saveFormatLayout->addWidget(saveGlobalAsIntensityButton_);
  saveFormatLayout->addWidget(saveGlobalAsRgbButton_);
  saveFormatLayout->addStretch();
  globalForm->addRow(QStringLiteral("保存格式"), saveFormatWidget);
  globalFilterRunButton_->setToolTip(QStringLiteral("在内存中执行已开启的红点、检测框、黄点和绿点过滤，不写磁盘。"));
  globalSaveButton_->setToolTip(QStringLiteral("将全部全局精修结果一次性写回 global_map.pcd。"));
  saveDetectionBoxesWithGlobalButton_->setToolTip(
      QStringLiteral("开启时，保存会把 global_detection_boxes_lidar-后轴中心.json 中状态为保留的白框线点一并写入全局 PCD；默认开启。"));
  saveGlobalAsIntensityButton_->setToolTip(
      QStringLiteral("保存时将 label=1 点的 intensity 设为 0，其他所有 label 的点设为 255；不改变内存中的 RGB。"));
  saveGlobalAsRgbButton_->setToolTip(
      QStringLiteral("保持现有 RGB 与 intensity 字段值不变，沿用原保存方式。"));
  connect(globalFilterRunButton_, &QPushButton::clicked, this, &MainWindow::runGlobalNoiseFilters);
  connect(manualUndoButton_, &QPushButton::clicked, this, &MainWindow::undoManualEdit);
  connect(manualRedoButton_, &QPushButton::clicked, this, &MainWindow::redoManualEdit);
  connect(globalSaveButton_, &QPushButton::clicked, this, &MainWindow::saveGlobalEdits);
  parameterGroup(globalForm, QStringLiteral("全局框除"),
                 QStringLiteral("在合并地图上按当前视角进入 XY 投影；左键多框、右键平移、滚轮缩放，确认后处理框内全部非 label=1 点。"),
                 settings_.globalRefine.manualBoxGroupEnabled, [this](bool value) {
                   settings_.globalRefine.manualBoxGroupEnabled = value;
                   if (!value && projectionButton_ && projectionButton_->isChecked()) projectionButton_->setChecked(false);
                   notifySettingsChanged();
                 });
  auto* manualButtonsWidget = new QWidget;
  auto* manualButtons = new QHBoxLayout(manualButtonsWidget);
  manualButtons->setContentsMargins(0, 0, 0, 0);
  projectionButton_ = new QPushButton(QStringLiteral("投影"));
  projectionButton_->setObjectName(QStringLiteral("projectionButton"));
  projectionButton_->setCheckable(true);
  manualConfirmButton_ = new QPushButton(QStringLiteral("确认"));
  manualConfirmButton_->setObjectName(QStringLiteral("manualConfirmButton"));
  manualConfirmButton_->setEnabled(false);
  auto* clearBoxesButton = new QPushButton(QStringLiteral("清空框"));
  manualButtons->addWidget(projectionButton_);
  manualButtons->addWidget(manualConfirmButton_);
  manualButtons->addWidget(clearBoxesButton);
  globalForm->addRow(manualButtonsWidget);
  manualStatusLabel_ = new QLabel(QStringLiteral("未进入框除模式。"));
  manualStatusLabel_->setWordWrap(true);
  manualStatusLabel_->setStyleSheet(QStringLiteral("color:#8ec5ff;padding:8px;"));
  globalForm->addRow(manualStatusLabel_);
  connect(projectionButton_, &QPushButton::toggled, this, &MainWindow::toggleProjectionMode);
  connect(manualConfirmButton_, &QPushButton::clicked, this, &MainWindow::applyManualBoxes);
  connect(clearBoxesButton, &QPushButton::clicked, this, [this] {
    globalView_->clearSelectionRectangles();
    manualStatusLabel_->setText(QStringLiteral("已清空全部待确认框。"));
  });

  parameterGroup(globalForm, QStringLiteral("红点过滤"),
                 QStringLiteral("与黄点过滤同类：按 XY 半径连通红点簇，删除点数过少的稀疏簇；保留簇可生成二维红区并删除区内绿点。"),
                 settings_.globalRefine.redFilterGroupEnabled, [this](bool value) {
                   settings_.globalRefine.redFilterGroupEnabled = value; notifySettingsChanged();
                 });
  doubleParameter(globalForm, QStringLiteral("相邻点半径/m"), settings_.globalRefine.redClusterRadius, 0.02, 2.0, 0.02, 3,
                  QStringLiteral("默认 0.2m；远处土坡/挡墙红点过碎时减小，真实红色障碍过碎时增大。"), [this](double v){settings_.globalRefine.redClusterRadius=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("redClusterRadiusSpin"));
  integerParameter(globalForm, QStringLiteral("小簇删除阈值"), settings_.globalRefine.redDeleteBelowPoints, 0, 100000,
                   QStringLiteral("红点簇点数严格小于该值才删除；等于阈值时保留，和黄点逻辑一致。"), [this](int v){settings_.globalRefine.redDeleteBelowPoints=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("redDeleteBelowSpin"));
  boolParameter(globalForm, QStringLiteral("删除红区内绿点"), settings_.globalRefine.redRemoveGreenInKeptRegions,
                QStringLiteral("开启后，保留下来的红点簇会形成二维区域，并删除区域内 label=1 绿点；关闭则只删稀疏红点。"), [this](bool v){settings_.globalRefine.redRemoveGreenInKeptRegions=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("redRemoveGreenInKeptRegionsCheck"));
  doubleParameter(globalForm, QStringLiteral("红区网格/m"), settings_.globalRefine.redRegionCellSize, 0.02, 2.0, 0.02, 3,
                  QStringLiteral("保留红簇生成二维区域的网格边长；越小越精细，越大越连续。"), [this](double v){settings_.globalRefine.redRegionCellSize=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("redRegionCellSizeSpin"));
  integerParameter(globalForm, QStringLiteral("红区外扩格数"), settings_.globalRefine.redRegionDilationCells, 0, 32,
                   QStringLiteral("删除红区内绿点的二维外扩半径；误删时降低，漏删时增大。"), [this](int v){settings_.globalRefine.redRegionDilationCells=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("redRegionDilationCellsSpin"));
  QCheckBox* boxFilterGroup = parameterGroup(globalForm, QStringLiteral("检测框过滤"),
                 QStringLiteral("只保留并处理 cone、warning_signs、stone；优先读取逐帧精修输出 det JSON，框线白点不计入上方 3/4 点数。"),
                 settings_.globalRefine.boxFilterGroupEnabled, [this](bool value) {
                   settings_.globalRefine.boxFilterGroupEnabled = value; notifySettingsChanged();
                 });
  boxInfoPrintButton_ = new QPushButton(QStringLiteral("打印"));
  boxInfoPrintButton_->setObjectName(QStringLiteral("globalBoxInfoPrintButton"));
  boxInfoPrintButton_->setCheckable(true);
  boxInfoPrintButton_->setToolTip(QStringLiteral("开启后，在全局地图窗口点击检测框线附近，日志打印 label、分数、上方 3/4 非白点数和删除判断。"));
  if (auto* row = boxFilterGroup->parentWidget()) {
    if (auto* layout = qobject_cast<QHBoxLayout*>(row->layout())) {
      layout->addSpacing(8);
      layout->addWidget(boxInfoPrintButton_, 0, Qt::AlignVCenter);
    }
  }
  connect(boxInfoPrintButton_, &QPushButton::toggled, this, [this](bool enabled) {
    appendLog(enabled ? QStringLiteral("检测框信息打印已开启：点击全局地图中的检测框线可输出统计。")
                      : QStringLiteral("检测框信息打印已关闭。"));
  });
  doubleParameter(globalForm, QStringLiteral("检测框 Z 外扩"), settings_.globalRefine.detectionBoxMargin, 0, 5, 0.05, 2,
                  QStringLiteral("过大会侵蚀上下方点。"), [this](double v){settings_.globalRefine.detectionBoxMargin=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalBoxZMarginSpin"));
  doubleParameter(globalForm, QStringLiteral("检测框 XY 外扩"), settings_.globalRefine.detectionBoxXyExpand, 0, 5, 0.05, 2,
                  QStringLiteral("边缘残点多时增加。"), [this](double v){settings_.globalRefine.detectionBoxXyExpand=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalBoxXyExpandSpin"));
  boolParameter(globalForm, QStringLiteral("锥桶"), settings_.globalRefine.filterConeBoxes, QStringLiteral("过滤 cone 检测框。"), [this](bool v){settings_.globalRefine.filterConeBoxes=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalConeBoxCheck"));
  doubleParameter(globalForm, QStringLiteral("锥桶分数阈值"), settings_.globalRefine.coneScoreThreshold, 0, 1, 0.01, 2, QStringLiteral("只有分数低于该阈值的锥桶框才可能删除。"), [this](double v){settings_.globalRefine.coneScoreThreshold=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalConeScoreSpin"));
  integerParameter(globalForm, QStringLiteral("锥桶上部点数"), settings_.globalRefine.coneMinimumPoints, 0, 100000, QStringLiteral("框内上方 3/4 空间真实非白点数小于该值时，低置信度框才删除。"), [this](int v){settings_.globalRefine.coneMinimumPoints=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalConeMinPointsSpin"));
  boolParameter(globalForm, QStringLiteral("警示牌"), settings_.globalRefine.filterWarningSignBoxes, QStringLiteral("过滤 warning_signs 检测框。"), [this](bool v){settings_.globalRefine.filterWarningSignBoxes=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalWarningSignBoxCheck"));
  doubleParameter(globalForm, QStringLiteral("警示牌分数阈值"), settings_.globalRefine.warningSignScoreThreshold, 0, 1, 0.01, 2, QStringLiteral("只有分数低于该阈值的警示牌框才可能删除。"), [this](double v){settings_.globalRefine.warningSignScoreThreshold=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalWarningSignScoreSpin"));
  integerParameter(globalForm, QStringLiteral("警示牌上部点数"), settings_.globalRefine.warningSignMinimumPoints, 0, 100000, QStringLiteral("框内上方 3/4 空间真实非白点数小于该值时，低置信度框才删除。"), [this](int v){settings_.globalRefine.warningSignMinimumPoints=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalWarningSignMinPointsSpin"));
  boolParameter(globalForm, QStringLiteral("石头"), settings_.globalRefine.filterStoneBoxes, QStringLiteral("过滤 stone 检测框。"), [this](bool v){settings_.globalRefine.filterStoneBoxes=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalStoneBoxCheck"));
  doubleParameter(globalForm, QStringLiteral("石头分数阈值"), settings_.globalRefine.stoneScoreThreshold, 0, 1, 0.01, 2, QStringLiteral("只有分数低于该阈值的石头框才可能删除。"), [this](double v){settings_.globalRefine.stoneScoreThreshold=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalStoneScoreSpin"));
  integerParameter(globalForm, QStringLiteral("石头上部点数"), settings_.globalRefine.stoneMinimumPoints, 0, 100000, QStringLiteral("框内上方 3/4 空间真实非白点数小于该值时，低置信度框才删除。"), [this](int v){settings_.globalRefine.stoneMinimumPoints=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalStoneMinPointsSpin"));
  boolParameter(globalForm, QStringLiteral("误检过滤"), settings_.globalRefine.falsePositiveFilterEnabled,
                QStringLiteral("按 cone/warning_signs/stone 检测框的 XY 中心聚类；孤立少数帧框会连同框内和外扩范围点一起删除。"), [this](bool v){settings_.globalRefine.falsePositiveFilterEnabled=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalFalsePositiveBoxCheck"));
  doubleParameter(globalForm, QStringLiteral("误检聚类半径/m"), settings_.globalRefine.falsePositiveClusterRadius, 0.05, 20.0, 0.05, 2,
                  QStringLiteral("检测框 XY 中心距离小于该半径会归为同一簇；帧间目标框越分散可适当增大。"), [this](double v){settings_.globalRefine.falsePositiveClusterRadius=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalFalsePositiveClusterRadiusSpin"));
  integerParameter(globalForm, QStringLiteral("误检最少框数"), settings_.globalRefine.falsePositiveMinimumBoxes, 1, 100000,
                   QStringLiteral("同一簇框数严格小于该值时判为误检；默认 3，表示 1～2 个孤立框删除。"), [this](int v){settings_.globalRefine.falsePositiveMinimumBoxes=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("globalFalsePositiveMinBoxesSpin"));
  parameterGroup(globalForm, QStringLiteral("黄点过滤"),
                 QStringLiteral("仅聚类白色虚线保护框和 cone/warning_signs/stone 检测框之外的 label=4 点；点数严格低于阈值的小簇将被删除，保留类别框内黄点始终受保护。"),
                 settings_.globalRefine.yellowFilterGroupEnabled, [this](bool value) {
                   settings_.globalRefine.yellowFilterGroupEnabled = value; notifySettingsChanged();
                 });
  doubleParameter(globalForm, QStringLiteral("相邻点半径/m"), settings_.globalRefine.yellowClusterRadius, 0.02, 2.0, 0.02, 3,
                  QStringLiteral("默认 0.2m；黄点簇过碎时增大，不同目标粘连时减小。"), [this](double v){settings_.globalRefine.yellowClusterRadius=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("yellowClusterRadiusSpin"));
  integerParameter(globalForm, QStringLiteral("小簇删除阈值"), settings_.globalRefine.yellowDeleteBelowPoints, 0, 100000,
                   QStringLiteral("簇点数严格小于该值才删除；等于阈值时保留，默认 50。"), [this](int v){settings_.globalRefine.yellowDeleteBelowPoints=v;notifySettingsChanged();})
      ->setObjectName(QStringLiteral("yellowDeleteBelowSpin"));
  parameterGroup(globalForm, QStringLiteral("绿点过滤"),
                 QStringLiteral("按 XY 网格剔除地面上空的 label=1 浮点，仅保留接近网格最低地面的绿色点。"),
                 settings_.globalRefine.greenFilterGroupEnabled, [this](bool value) {
                   settings_.globalRefine.greenFilterGroupEnabled = value; notifySettingsChanged();
                 });
  doubleParameter(globalForm, QStringLiteral("XY 网格边长/m"), settings_.globalRefine.greenGridSize, 0.02, 5.0, 0.02, 3,
                  QStringLiteral("越小越局部；点稀疏时适当增大。"), [this](double v){settings_.globalRefine.greenGridSize=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("greenGridSizeSpin"));
  doubleParameter(globalForm, QStringLiteral("Z 跨度触发/m"), settings_.globalRefine.greenZSpanThreshold, 0.0, 5.0, 0.02, 3,
                  QStringLiteral("网格内最大最小 Z 差超过该值后才检查浮点；默认 0.2m。"), [this](double v){settings_.globalRefine.greenZSpanThreshold=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("greenZSpanSpin"));
  doubleParameter(globalForm, QStringLiteral("最低点上方删除/m"), settings_.globalRefine.greenRemoveAboveMinimum, 0.0, 5.0, 0.02, 3,
                  QStringLiteral("删除高于网格最低绿点该高度的 label=1 点；默认 0.2m。"), [this](double v){settings_.globalRefine.greenRemoveAboveMinimum=static_cast<float>(v);notifySettingsChanged();})
      ->setObjectName(QStringLiteral("greenRemoveHeightSpin"));
  doubleParameter(globalForm, QStringLiteral("显示点大小"), settings_.globalRefine.displayPointSize, 1.0, 8.0, 0.2, 1,
                  QStringLiteral("仅影响三个可视化窗口，不改变保存结果。"), [this](double v){
                    settings_.globalRefine.displayPointSize=static_cast<float>(v);
                    if (beforeView_) beforeView_->setPointSize(settings_.globalRefine.displayPointSize);
                    if (afterView_) afterView_->setPointSize(settings_.globalRefine.displayPointSize);
                    if (globalView_) globalView_->setPointSize(settings_.globalRefine.displayPointSize);
                    notifySettingsChanged();
                  });
  tabs->addTab(globalPage, QStringLiteral("全局精修"));

  return tabs;
}

QWidget* MainWindow::buildCalibrationControlPanel() {
  auto* page = new QWidget;
  auto* layout = new QVBoxLayout(page);
  layout->setContentsMargins(10, 10, 10, 10);
  layout->addWidget(sectionTitle(QStringLiteral("激光 lidar-后轴中心 手动标定")));

  auto* instructions = new QLabel(QStringLiteral(
      "操作与 mapping/calibration 保持一致：左侧大窗口显示组合导航后轴轨迹，框选轨迹后，"
      "可在前雷达与后雷达之间切换；右侧显示框内通过运动筛选的当前雷达点云。按 X 切换框选模式。"));
  instructions->setWordWrap(true);
  layout->addWidget(instructions);

  calibrationStatusLabel_ = new QLabel(QStringLiteral(
      "等待加载。请先添加 data_clip 路径，或确认 data_clip 输出目录已生成。"));
  calibrationStatusLabel_->setObjectName(QStringLiteral("calibrationStatusLabel"));
  calibrationStatusLabel_->setWordWrap(true);
  layout->addWidget(calibrationStatusLabel_);

  auto* openActions = new QHBoxLayout;
  auto* openCalibration = new QPushButton(QStringLiteral("打开 / 重载标定工程"));
  openCalibration->setObjectName(QStringLiteral("openLidarImuCalibrationButton"));
  openCalibration->setToolTip(QStringLiteral(
      "读取所选 data_clip 的组合导航后轴轨迹、当前雷达帧及车辆原始标定，并切换到标定大窗口。"));
  auto* openLatestCalibration = new QPushButton(QStringLiteral("打开最新标定"));
  openLatestCalibration->setObjectName(
      QStringLiteral("openLatestLidarImuCalibrationButton"));
  openLatestCalibration->setToolTip(QStringLiteral(
      "先打开标定工程，再加载该车辆同级 sensor-imu_calibration 目录中已生成的外参；不存在时继续使用原始外参。"));
  connect(openCalibration, &QPushButton::clicked,
          this, &MainWindow::resetLidarImuCalibration);
  connect(openLatestCalibration, &QPushButton::clicked,
          this, &MainWindow::loadLatestLidarImuCalibration);
  openActions->addWidget(openCalibration, 1);
  openActions->addWidget(openLatestCalibration);
  layout->addLayout(openActions);

  auto* lidarModeRow = new QHBoxLayout;
  lidarModeRow->addWidget(new QLabel(QStringLiteral("标定雷达")));
  calibrationLidarCombo_ = new QComboBox;
  calibrationLidarCombo_->setObjectName(QStringLiteral("calibrationLidarCombo"));
  calibrationLidarCombo_->addItem(QStringLiteral("前雷达（transform_matrix_lidar_6）"),
                                  QStringLiteral("transform_matrix_lidar_6"));
  calibrationLidarCombo_->addItem(QStringLiteral("后雷达（transform_matrix_lidar_2）"),
                                  QStringLiteral("transform_matrix_lidar_2"));
  connect(calibrationLidarCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
          this, &MainWindow::changeCalibrationLidar);
  lidarModeRow->addWidget(calibrationLidarCombo_, 1);
  layout->addLayout(lidarModeRow);

  auto* selectionActions = new QHBoxLayout;
  calibrationSelectionButton_ = new QPushButton(QStringLiteral("轨迹框选（X）"));
  calibrationSelectionButton_->setObjectName(QStringLiteral("calibrationSelectionButton"));
  calibrationSelectionButton_->setCheckable(true);
  calibrationSelectionButton_->setChecked(true);
  auto* clearSelection = new QPushButton(QStringLiteral("清空框选"));
  clearSelection->setObjectName(QStringLiteral("clearCalibrationSelectionButton"));
  connect(calibrationSelectionButton_, &QPushButton::toggled, this, [this](bool enabled) {
    if (calibrationTrajectoryView_)
      calibrationTrajectoryView_->setProjectionSelectionEnabled(enabled);
    if (calibrationTrajectoryStatusLabel_) {
      calibrationTrajectoryStatusLabel_->setText(
          enabled ? QStringLiteral("框选开启：左键拖框，右键平移，滚轮缩放；X 可退出框选。")
                  : QStringLiteral("框选暂停：可旋转查看轨迹；按 X 重新进入俯视框选。"));
    }
  });
  connect(clearSelection, &QPushButton::clicked,
          this, &MainWindow::clearCalibrationSelection);
  selectionActions->addWidget(calibrationSelectionButton_, 1);
  selectionActions->addWidget(clearSelection);
  layout->addLayout(selectionActions);

  auto* parameters = new QGroupBox(QStringLiteral("lidar → 后轴中心外参"));
  auto* form = new QFormLayout(parameters);
  const QStringList names{QStringLiteral("X / m"), QStringLiteral("Y / m"),
                          QStringLiteral("Z / m"), QStringLiteral("Roll / °"),
                          QStringLiteral("Pitch / °"), QStringLiteral("Yaw / °")};
  const std::array<double, 6> steps{{0.01, 0.01, 0.01, 0.1, 0.1, 0.1}};
  calibrationRefreshTimer_ = new QTimer(this);
  calibrationRefreshTimer_->setSingleShot(true);
  calibrationRefreshTimer_->setInterval(500);
  connect(calibrationRefreshTimer_, &QTimer::timeout,
          this, &MainWindow::refreshLidarImuCalibrationPreview);
  for (int index = 0; index < 6; ++index) {
    calibrationSpin_[index] = new ButtonWheelSpinBox<QDoubleSpinBox>;
    calibrationSpin_[index]->setObjectName(QStringLiteral("calibration%1Spin").arg(index));
    calibrationSpin_[index]->setDecimals(index < 3 ? 3 : 2);
    calibrationSpin_[index]->setRange(index < 3 ? -1000.0 : -180.0,
                                      index < 3 ? 1000.0 : 180.0);
    calibrationSpin_[index]->setSingleStep(steps[index]);
    calibrationSpin_[index]->setToolTip(
        index < 3 ? QStringLiteral("平移步长 0.01 m，与 mapping/calibration 一致。")
                  : QStringLiteral("旋转步长 0.1°，与 mapping/calibration 一致。"));
    connect(calibrationSpin_[index], qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) {
              if (calibrationRefreshTimer_) calibrationRefreshTimer_->start();
            });
    form->addRow(names[index], calibrationSpin_[index]);
  }
  layout->addWidget(parameters);

  auto* actions = new QHBoxLayout;
  auto* resetCalibration = new QPushButton(QStringLiteral("重置原始外参"));
  auto* saveCalibration = new QPushButton(QStringLiteral("保存外参"));
  resetCalibration->setObjectName(QStringLiteral("resetLidarImuCalibrationButton"));
  saveCalibration->setObjectName(QStringLiteral("saveLidarImuCalibrationButton"));
  resetCalibration->setToolTip(QStringLiteral("重新加载车辆原始 calibration 外参和轨迹。"));
  saveCalibration->setToolTip(QStringLiteral(
      "保存当前参考雷达→后轴中心，并用统一后轴坐标修正同步更新其他三路雷达；前相机外参随前雷达结果自动推导。"));
  connect(resetCalibration, &QPushButton::clicked,
          this, &MainWindow::resetLidarImuCalibration);
  connect(saveCalibration, &QPushButton::clicked,
          this, &MainWindow::saveLidarImuCalibration);
  actions->addWidget(resetCalibration);
  actions->addWidget(saveCalibration);
  layout->addLayout(actions);

  auto* trajectoryLogGroup = new QGroupBox(QStringLiteral("轨迹选择日志"));
  auto* trajectoryLogLayout = new QVBoxLayout(trajectoryLogGroup);
  calibrationLogView_ = new QTextEdit;
  calibrationLogView_->setObjectName(QStringLiteral("calibrationTrajectoryLog"));
  calibrationLogView_->setReadOnly(true);
  calibrationLogView_->setLineWrapMode(QTextEdit::NoWrap);
  calibrationLogView_->document()->setMaximumBlockCount(100000);
  calibrationLogView_->setPlaceholderText(
      QStringLiteral("框选轨迹后显示：时间戳 | X,Y,Z | dX,dY,dZ | V"));
  trajectoryLogLayout->addWidget(calibrationLogView_);
  layout->addWidget(trajectoryLogGroup, 1);
  return page;
}

QWidget* MainWindow::buildVisualizationPanel() {
  auto* panel = new QWidget;
  auto* layout = new QVBoxLayout(panel);
  auto* header = new QHBoxLayout;
  statusLabel_ = new QLabel(QStringLiteral("● 就绪"));
  statusLabel_->setStyleSheet(QStringLiteral("color:#76d69a;font-weight:700;"));
  frameSelector_ = new FrameSelector;
  frameSelector_->setObjectName(QStringLiteral("frameSelector"));
  frameSelector_->setEditable(true);
  frameSelector_->setInsertPolicy(QComboBox::NoInsert);
  frameSelector_->setMinimumWidth(360);
  frameSelector_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  frameSelector_->setMinimumContentsLength(32);
  frameSelector_->setToolTip(QStringLiteral(
      "输入完整或部分 PCD 文件名后回车检索；点击右侧下三角按顺序选择。"));
  frameSelector_->addItem(QStringLiteral("等待数据"));
  frameSelector_->setEnabled(false);
  frameSelector_->completer()->setCaseSensitivity(Qt::CaseInsensitive);
  frameSelector_->completer()->setFilterMode(Qt::MatchContains);
  framePositionLabel_ = new QLabel;
  framePositionLabel_->setObjectName(QStringLiteral("framePositionLabel"));
  framePositionLabel_->setMinimumWidth(70);
  framePositionLabel_->setAlignment(Qt::AlignCenter);
  previousFrameButton_ = new QPushButton(QStringLiteral("上一帧"));
  autoFrameButton_ = new QPushButton(QStringLiteral("自动"));
  nextFrameButton_ = new QPushButton(QStringLiteral("下一帧"));
  previousFrameButton_->setObjectName(QStringLiteral("previousFrameButton"));
  autoFrameButton_->setObjectName(QStringLiteral("autoFrameButton"));
  nextFrameButton_->setObjectName(QStringLiteral("nextFrameButton"));
  autoFrameButton_->setCheckable(true);
  autoFrameButton_->setToolTip(QStringLiteral(
      "仅用于离线逐帧精修：依次读取已保存的处理前/后 PCD，不重新计算或改写文件。"));
  previousFrameButton_->setEnabled(false);
  autoFrameButton_->setEnabled(false);
  nextFrameButton_->setEnabled(false);
  connect(previousFrameButton_, &QPushButton::clicked, this, &MainWindow::showPreviousFrame);
  connect(autoFrameButton_, &QPushButton::toggled, this, &MainWindow::toggleAutoFrame);
  connect(nextFrameButton_, &QPushButton::clicked, this, &MainWindow::showNextFrame);
  connect(frameSelector_, qOverload<int>(&QComboBox::activated), this, &MainWindow::jumpToFrame);
  connect(frameSelector_->lineEdit(), &QLineEdit::returnPressed, this, &MainWindow::searchFrame);
  header->addWidget(statusLabel_);
  header->addStretch();
  header->addWidget(previousFrameButton_);
  header->addWidget(autoFrameButton_);
  header->addWidget(nextFrameButton_);
  header->addWidget(frameSelector_, 1);
  header->addWidget(framePositionLabel_);
  layout->addLayout(header);

  visualizationStack_ = new QStackedWidget;
  visualizationStack_->setObjectName(QStringLiteral("visualizationStack"));
  auto* dualPage = new QWidget;
  auto* dualLayout = new QVBoxLayout(dualPage);
  dualLayout->setContentsMargins(0, 0, 0, 0);
  auto* viewSplitter = new QSplitter(Qt::Horizontal);
  beforeGroup_ = new QGroupBox(QStringLiteral("处理前 / 原始点云"));
  auto* beforeLayout = new QVBoxLayout(beforeGroup_); beforeView_ = new PointCloudView; beforeLayout->addWidget(beforeView_);
  beforeView_->setObjectName(QStringLiteral("beforePointView"));
  afterGroup_ = new QGroupBox(QStringLiteral("处理后 / 实时结果"));
  auto* afterLayout = new QVBoxLayout(afterGroup_); afterView_ = new PointCloudView; afterLayout->addWidget(afterView_);
  afterView_->setObjectName(QStringLiteral("afterPointView"));
  connect(beforeView_, &PointCloudView::cameraStateChanged,
          afterView_, &PointCloudView::applyCameraState);
  connect(afterView_, &PointCloudView::cameraStateChanged,
          beforeView_, &PointCloudView::applyCameraState);
  viewSplitter->addWidget(beforeGroup_); viewSplitter->addWidget(afterGroup_);
  viewSplitter->setStretchFactor(0, 1); viewSplitter->setStretchFactor(1, 1);
  dualLayout->addWidget(viewSplitter);
  visualizationStack_->addWidget(dualPage);
  globalGroup_ = new QGroupBox(QStringLiteral("全局地图"));
  auto* globalLayout = new QVBoxLayout(globalGroup_);
  globalView_ = new PointCloudView;
  globalView_->setObjectName(QStringLiteral("globalPointView"));
  connect(globalView_, &PointCloudView::selectionRectanglesChanged, this, [this](int count) {
    std::size_t selected = 0U;
    if (manualEditor_) {
      selected = manualEditor_->selectedPointCount(currentSelectionPolygons());
    }
    if (manualStatusLabel_) manualStatusLabel_->setText(
        QStringLiteral("已绘制 %1 个框，预计处理 %2 个非 label=1 点；可继续绘制或点击确认。")
            .arg(count).arg(selected));
  });
  connect(globalView_, &PointCloudView::viewClicked, this, &MainWindow::printDetectionBoxInfoAt);
  globalLayout->addWidget(globalView_);
  visualizationStack_->addWidget(globalGroup_);

  calibrationVisualizationPage_ = new QWidget;
  calibrationVisualizationPage_->setObjectName(QStringLiteral("calibrationVisualizationPage"));
  auto* calibrationPageLayout = new QVBoxLayout(calibrationVisualizationPage_);
  calibrationPageLayout->setContentsMargins(0, 0, 0, 0);
  auto* calibrationSplitter = new QSplitter(Qt::Horizontal);
  calibrationSplitter->setObjectName(QStringLiteral("calibrationViewSplitter"));

  auto* trajectoryGroup = new QGroupBox(QStringLiteral("后轴轨迹 · 左键框选 / 右键平移 / 滚轮缩放"));
  auto* trajectoryLayout = new QVBoxLayout(trajectoryGroup);
  calibrationTrajectoryView_ = new PointCloudView;
  calibrationTrajectoryView_->setObjectName(QStringLiteral("calibrationTrajectoryView"));
  calibrationTrajectoryView_->setPointSize(3.0F);
  calibrationTrajectoryView_->setProjectionSelectionEnabled(true);
  calibrationTrajectoryStatusLabel_ = new QLabel(QStringLiteral("等待加载组合导航后轴轨迹"));
  calibrationTrajectoryStatusLabel_->setObjectName(
      QStringLiteral("calibrationTrajectoryStatusLabel"));
  calibrationTrajectoryStatusLabel_->setWordWrap(true);
  trajectoryLayout->addWidget(calibrationTrajectoryView_, 1);
  trajectoryLayout->addWidget(calibrationTrajectoryStatusLabel_);

  auto* cloudGroup = new QGroupBox(QStringLiteral("所选轨迹对应的当前雷达补偿点云"));
  auto* cloudLayout = new QVBoxLayout(cloudGroup);
  calibrationCloudView_ = new PointCloudView;
  calibrationCloudView_->setObjectName(QStringLiteral("calibrationCloudView"));
  calibrationCloudView_->setPointSize(1.0F);
  calibrationCloudStatusLabel_ = new QLabel(QStringLiteral("请在左侧轨迹窗口框选有效路段"));
  calibrationCloudStatusLabel_->setObjectName(QStringLiteral("calibrationCloudStatusLabel"));
  calibrationCloudStatusLabel_->setWordWrap(true);
  cloudLayout->addWidget(calibrationCloudView_, 1);
  cloudLayout->addWidget(calibrationCloudStatusLabel_);

  calibrationSplitter->addWidget(trajectoryGroup);
  calibrationSplitter->addWidget(cloudGroup);
  calibrationSplitter->setStretchFactor(0, 2);
  calibrationSplitter->setStretchFactor(1, 3);
  calibrationSplitter->setSizes({480, 720});
  calibrationPageLayout->addWidget(calibrationSplitter);
  visualizationStack_->addWidget(calibrationVisualizationPage_);

  connect(calibrationTrajectoryView_, &PointCloudView::selectionRectanglesChanged,
          this, [this](int) { updateCalibrationSelection(); });
  auto* calibrationShortcut = new QShortcut(QKeySequence(QStringLiteral("X")),
                                             calibrationTrajectoryView_);
  calibrationShortcut->setContext(Qt::WidgetWithChildrenShortcut);
  connect(calibrationShortcut, &QShortcut::activated, this, [this] {
    if (calibrationSelectionButton_)
      calibrationSelectionButton_->toggle();
  });
  layout->addWidget(visualizationStack_, 3);

  auto* detailSplitter = new QSplitter(Qt::Horizontal);
  auto* maskGroup = new QGroupBox(QStringLiteral("BEV 连通域掩码"));
  auto* maskLayout = new QVBoxLayout(maskGroup); maskView_ = new QLabel(QStringLiteral("暂无掩码"));
  maskView_->setAlignment(Qt::AlignCenter); maskView_->setMinimumSize(320, 180); maskView_->setStyleSheet(QStringLiteral("background:#0b111a;border-radius:5px;"));
  maskLayout->addWidget(maskView_);
  auto* logGroup = new QGroupBox(QStringLiteral("处理日志"));
  auto* logLayout = new QVBoxLayout(logGroup); logView_ = new QTextEdit; logView_->setObjectName(QStringLiteral("processingLog")); logView_->setReadOnly(true); logView_->document()->setMaximumBlockCount(3000); logLayout->addWidget(logView_);
  detailSplitter->addWidget(maskGroup); detailSplitter->addWidget(logGroup); detailSplitter->setStretchFactor(1, 2);
  layout->addWidget(detailSplitter, 1);
  connect(visualizationStack_, &QStackedWidget::currentChanged,
          detailSplitter, [detailSplitter](int index) {
            // 标定页使用完整中央高度，与独立 calibration 程序的大窗口布局一致。
            detailSplitter->setVisible(index != 2);
          });
  progressBar_ = new QProgressBar;
  progressBar_->setObjectName(QStringLiteral("pipelineProgressBar"));
  progressBar_->setRange(0, 100); progressBar_->setValue(0); progressBar_->setFormat(QStringLiteral("等待任务"));
  layout->addWidget(progressBar_);
  return panel;
}

void MainWindow::addRtfPaths() {
  const QString initial = rtfInputs_.empty()
      ? QStringLiteral("/home/project/data")
      : QString::fromStdString(rtfInputs_.back().sourcePath.parent_path().string());
  const QStringList paths = selectFilesAndFolders(this, QStringLiteral("选择 rtfbag 文件或目录"), initial);
  std::set<fs::path> selectedProjectRoots;
  for (const QString& selected : paths)
    selectedProjectRoots.insert(rtfProjectBase(fs::path(selected.toStdString())));
  if (selectedProjectRoots.size() > 1U) {
    QMessageBox::warning(
        this, QStringLiteral("不能混合矿山工程"),
        QStringLiteral("本次选择跨越多个 rtfbag 工程根目录。请按矿山分别添加和处理。"));
    return;
  }
  if (!paths.empty() && !rtfInputs_.empty() &&
      rtfProjectBase(rtfInputs_.front().sourcePath) != *selectedProjectRoots.begin()) {
    rtfInputs_.clear();
    applyRtfDefaults(fs::path(paths.front().toStdString()));
  }
  bool changed = false;
  for (const QString& selected : paths) {
    const InputItem item = inputItem(fs::path(selected.toStdString()));
    const auto duplicate = std::find_if(rtfInputs_.begin(), rtfInputs_.end(),
        [&item](const InputItem& existing) { return existing.sourcePath == item.sourcePath; });
    if (duplicate == rtfInputs_.end()) {
      if (rtfInputs_.empty()) applyRtfDefaults(item.sourcePath);
      rtfInputs_.push_back(item);
      changed = true;
    }
  }
  if (changed)
    invalidateCalibrationWorkspace(
        QStringLiteral("rtfbag 输入已改变，请转换当前数据后重新打开标定工程。"));
  refreshInputList();
}

void MainWindow::addDataClipPaths() {
  const QString initial = dataClipOutputEdit_ && !dataClipOutputEdit_->text().isEmpty()
      ? dataClipOutputEdit_->text() : QStringLiteral("/home/project/data");
  const QStringList paths = selectFilesAndFolders(this, QStringLiteral("选择 data_clip 文件或目录"), initial);
  for (const QString& selected : paths) {
    const InputItem item = inputItem(fs::path(selected.toStdString()));
    const auto duplicate = std::find_if(inputs_.begin(), inputs_.end(),
        [&item](const InputItem& existing) { return existing.sourcePath == item.sourcePath; });
    if (duplicate == inputs_.end()) {
      inputs_.push_back(item);
      if (rtfInputs_.empty())
        invalidateCalibrationWorkspace(
            QStringLiteral("data_clip 输入已改变，请重新打开标定工程。"));
    }
  }
  refreshInputList();
}

void MainWindow::clearRtfInputs() {
  rtfInputs_.clear();
  inputs_.clear();
  invalidateCalibrationWorkspace(
      QStringLiteral("rtfbag 输入已清空；旧矿山标定轨迹已卸载。"));
  refreshInputList();
}

void MainWindow::clearDataClipInputs() {
  inputs_.clear();
  invalidateCalibrationWorkspace(
      QStringLiteral("data_clip 输入已清空；旧标定轨迹已卸载。"));
  refreshInputList();
}

void MainWindow::applyRtfDefaults(const fs::path& selectedPath) {
  const fs::path base = rtfProjectBase(selectedPath);
  const fs::path clip = base / "data_clip";
  dataClipOutputEdit_->setText(QString::fromStdString(clip.string()));
  ros2BagOutputEdit_->setText(
      QString::fromStdString((base / "ros2bag").string()));
  datasetOutputEdit_->setText(QString::fromStdString((base / "data_merged").string()));
  inferenceOutputEdit_->setText(QString::fromStdString((base / "data_output" / "by_onnx").string()));
  refineOutputEdit_->setText(QString::fromStdString((base / "data_output" / "refined_frames").string()));
  globalMapOutputEdit_->setText(QString::fromStdString((base / "data_output" / "global_map").string()));
  // lidar-后轴中心 输出不跟随 rtfbag 地点；实际目录由命中的源标定文件决定。
  lidarImuCalibrationEdit_->setText(calibrationEdit_->text());
  updateGlobalDetectionBoxesDefaultPath(true);
  poseRootEdit_->setText(datasetOutputEdit_->text());
  // 开始新 rtfbag 工程时，data_clip 输入必须同步切换到新矿山，不能保留
  // 上一个工程自动加入的目录。转换前目录可尚未创建。
  inputs_.clear();
  InputItem clipInput = inputItem(clip);
  clipInput.isDirectory = true;
  inputs_.push_back(std::move(clipInput));
  invalidateCalibrationWorkspace(
      QStringLiteral("已切换到新的 rtfbag 工程；旧矿山标定轨迹已卸载。"));
}

namespace {

Eigen::Matrix4d calibrationMatrixFromWidgets(QDoubleSpinBox* const* spins) {
  const double roll = spins[3]->value() * M_PI / 180.0;
  const double pitch = spins[4]->value() * M_PI / 180.0;
  const double yaw = spins[5]->value() * M_PI / 180.0;
  Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
  matrix.block<3, 3>(0, 0) = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  matrix(0, 3) = spins[0]->value();
  matrix(1, 3) = spins[1]->value();
  matrix(2, 3) = spins[2]->value();
  return matrix;
}

void setCalibrationWidgets(QDoubleSpinBox* const* spins, const Eigen::Matrix4d& matrix) {
  const Eigen::Vector3d rpy = LidarImuCalibration::rpyFromTransform(matrix);
  const std::array<double, 6> values{{matrix(0, 3), matrix(1, 3), matrix(2, 3),
                                      rpy.x() * 180.0 / M_PI, rpy.y() * 180.0 / M_PI,
                                      rpy.z() * 180.0 / M_PI}};
  for (int index = 0; index < 6; ++index) {
    QSignalBlocker blocker(spins[index]);
    spins[index]->setValue(values[index]);
  }
}

QString calibrationLidarKey(const QComboBox* combo) {
  return combo ? combo->currentData().toString()
               : QStringLiteral("transform_matrix_lidar_6");
}

QString calibrationLidarDirectory(const QComboBox* combo) {
  return calibrationLidarKey(combo) == QStringLiteral("transform_matrix_lidar_2")
      ? QStringLiteral("back_lidar") : QStringLiteral("front_lidar");
}

QString calibrationLidarDisplayName(const QComboBox* combo) {
  return calibrationLidarKey(combo) == QStringLiteral("transform_matrix_lidar_2")
      ? QStringLiteral("后雷达") : QStringLiteral("前雷达");
}

}  // namespace

void MainWindow::changeCalibrationLidar(int index) {
  (void)index;
  if (!calibrationLidarCombo_) return;
  appendLog(QStringLiteral("手动标定参考已切换为%1（%2 → 后轴中心）。")
                .arg(calibrationLidarDisplayName(calibrationLidarCombo_),
                     calibrationLidarKey(calibrationLidarCombo_)));
  if (!calibrationWorkspace_.empty() || !calibrationSourceFile_.empty())
    loadLatestLidarImuCalibration();
}

void MainWindow::resetLidarImuCalibration() {
  invalidateCalibrationWorkspace(
      QStringLiteral("正在按当前输入加载 lidar-后轴中心 标定工程…"));
  try {
    std::vector<InputItem> calibrationInputs;
    std::vector<BagDescriptor> bags;
    if (!rtfInputs_.empty()) {
      const fs::path clipRoot = dataClipOutputEdit_
          ? fs::path(dataClipOutputEdit_->text().trimmed().toStdString()) : fs::path{};
      const std::vector<fs::path> currentBagDirectories =
          ManualCalibrationWorkspace::convertedBagDirectories(rtfInputs_, clipRoot);
      for (const fs::path& directory : currentBagDirectories)
        calibrationInputs.push_back(inputItem(directory));
      bags = HbDatasetProcessor::discoverBags(calibrationInputs);
      if (bags.empty())
        throw std::runtime_error(
            "当前 rtfbag 输入在 data_clip 输出中没有对应转换结果；请先运行 rtfbag→clip，"
            "禁止回退加载上一个矿山的数据");
    } else {
      calibrationInputs = inputs_;
      bags = HbDatasetProcessor::discoverBags(calibrationInputs);
      if (bags.empty() && dataClipOutputEdit_ &&
          !dataClipOutputEdit_->text().trimmed().isEmpty()) {
        calibrationInputs.push_back(inputItem(
            fs::path(dataClipOutputEdit_->text().trimmed().toStdString())));
        bags = HbDatasetProcessor::discoverBags(calibrationInputs);
      }
      if (bags.empty())
        throw std::runtime_error("请先运行 rtfbag→clip，或添加 data_clip 目录");
    }

    std::vector<fs::path> bagDirectories;
    bagDirectories.reserve(bags.size());
    for (const BagDescriptor& bag : bags) bagDirectories.push_back(bag.path);
    calibrationWorkspace_.load(
        bagDirectories, settings_.dataset.imuSyncToleranceNs,
        settings_.dataset.smoothNavigationTrajectory,
        calibrationLidarDirectory(calibrationLidarCombo_).toStdString());

    std::vector<fs::path> sourceCalibrationFiles;
    sourceCalibrationFiles.reserve(bags.size());
    for (const BagDescriptor& bag : bags)
      sourceCalibrationFiles.push_back(LidarImuCalibration::findSourceFile(
          bag.path, calibrationEdit_->text().toStdString()));
    std::sort(sourceCalibrationFiles.begin(), sourceCalibrationFiles.end());
    sourceCalibrationFiles.erase(
        std::unique(sourceCalibrationFiles.begin(), sourceCalibrationFiles.end()),
        sourceCalibrationFiles.end());
    if (sourceCalibrationFiles.size() != 1U)
      throw std::runtime_error(
          "当前 rtfbag 输入对应多个车辆标定文件，禁止混合显示轨迹；请按矿山/车辆分开处理");
    calibrationSourceFile_ = sourceCalibrationFiles.front();
    calibrationDefaultFile_ = LidarImuCalibration::generatedPath(
        calibrationSourceFile_, lidarImuCalibrationEdit_->text().toStdString());
    lidarImuCalibrationEdit_->setText(
        QString::fromStdString(calibrationDefaultFile_.parent_path().string()));

    setCalibrationWidgets(calibrationSpin_,
                          LidarImuCalibration::readSourceTransform(
                              calibrationSourceFile_,
                              calibrationLidarKey(calibrationLidarCombo_)));
    calibrationSelectedTrajectory_.clear();
    ++calibrationPreviewGeneration_;
    calibrationPreviewPending_ = false;
    if (calibrationLogView_) calibrationLogView_->clear();
    if (calibrationTrajectoryView_) {
      const QSignalBlocker blocker(calibrationTrajectoryView_);
      calibrationTrajectoryView_->clearSelectionRectangles();
    }
    calibrationResetCloudView_ = true;
    renderCalibrationTrajectory(true);
    if (calibrationCloudView_) calibrationCloudView_->setPoints({});
    showCalibrationWorkspace();

    const std::size_t matched = static_cast<std::size_t>(std::count_if(
        calibrationWorkspace_.trajectory().begin(), calibrationWorkspace_.trajectory().end(),
        [](const CalibrationTrajectoryPoint& point) { return !point.lidarFile.empty(); }));
    const fs::path loadedClipRoot = bagDirectories.empty()
        ? fs::path{} : bagDirectories.front().parent_path();
    const QString currentRtfRoot = rtfInputs_.empty()
        ? QStringLiteral("（未指定，使用 data_clip 输入）")
        : QString::fromStdString(rtfProjectBase(rtfInputs_.front().sourcePath).string());
    const QString firstBagName = bagDirectories.empty()
        ? QStringLiteral("-")
        : QString::fromStdString(bagDirectories.front().filename().string());
    const QString lastBagName = bagDirectories.empty()
        ? QStringLiteral("-")
        : QString::fromStdString(bagDirectories.back().filename().string());
    calibrationStatusLabel_->setText(
        QStringLiteral("已加载 %1 个数据包、%2 个后轴轨迹点（%3 个可匹配%4）。\n"
                       "当前 rtfbag 工程：%5\n实际 data_clip：%6\n"
                       "包范围：%7 ～ %8\n原始外参：%9\n保存目标：%10")
            .arg(bags.size()).arg(calibrationWorkspace_.trajectory().size()).arg(matched)
            .arg(calibrationLidarDisplayName(calibrationLidarCombo_))
            .arg(currentRtfRoot)
            .arg(QString::fromStdString(loadedClipRoot.string()))
            .arg(firstBagName).arg(lastBagName)
            .arg(QString::fromStdString(calibrationSourceFile_.string()))
            .arg(QString::fromStdString(calibrationDefaultFile_.string())));
    if (calibrationCloudStatusLabel_)
      calibrationCloudStatusLabel_->setText(QStringLiteral("请在左侧框选一段后轴轨迹。"));
    appendLog(QStringLiteral("[%1] lidar-后轴中心 标定已重置：x=%2 y=%3 z=%4 roll=%5 pitch=%6 yaw=%7")
                  .arg(QDateTime::currentDateTime().toString(Qt::ISODateWithMs))
                  .arg(calibrationSpin_[0]->value(), 0, 'f', 6)
                  .arg(calibrationSpin_[1]->value(), 0, 'f', 6)
                  .arg(calibrationSpin_[2]->value(), 0, 'f', 6)
                  .arg(calibrationSpin_[3]->value(), 0, 'f', 4)
                  .arg(calibrationSpin_[4]->value(), 0, 'f', 4)
                  .arg(calibrationSpin_[5]->value(), 0, 'f', 4));
  } catch (const std::exception& exception) {
    invalidateCalibrationWorkspace(
        QStringLiteral("当前标定工程加载失败：%1").arg(QString::fromUtf8(exception.what())));
    appendLog(QStringLiteral("lidar-后轴中心 标定重置失败：%1").arg(QString::fromUtf8(exception.what())));
  }
}

void MainWindow::loadLatestLidarImuCalibration() {
  // 先完整加载当前 data_clip、轨迹与原始外参。这样生成文件不存在或损坏时，
  // 界面仍然保留确定且可继续编辑的原始基准值。
  resetLidarImuCalibration();
  if (calibrationSourceFile_.empty() || calibrationDefaultFile_.empty()) return;

  if (!fs::is_regular_file(calibrationDefaultFile_) &&
      calibrationSourceFile_.parent_path().filename() == "calibration") {
    const fs::path legacy = calibrationSourceFile_.parent_path().parent_path() /
        "lidar-后轴中心_calibration" / calibrationSourceFile_.filename();
    if (fs::is_regular_file(legacy)) calibrationDefaultFile_ = legacy;
  }
  const QString generatedPath = QString::fromStdString(calibrationDefaultFile_.string());
  if (!fs::is_regular_file(calibrationDefaultFile_)) {
    calibrationStatusLabel_->setText(
        calibrationStatusLabel_->text() +
        QStringLiteral("\n未找到最新标定，当前参数仍为原始外参。"));
    appendLog(QStringLiteral("[%1] 未找到最新 lidar-后轴中心 标定：%2；已保持原始标定参数。")
                  .arg(QDateTime::currentDateTime().toString(Qt::ISODateWithMs))
                  .arg(generatedPath));
    return;
  }

  try {
    setCalibrationWidgets(
        calibrationSpin_,
        LidarImuCalibration::readTransform(
            calibrationDefaultFile_, calibrationLidarKey(calibrationLidarCombo_)));
    calibrationResetCloudView_ = true;
    refreshLidarImuCalibrationPreview();
    calibrationStatusLabel_->setText(
        QStringLiteral("已打开最新雷达-后轴标定：%1\n原始标定：%2\n后续保存将写入兼容目录 sensor-imu_calibration。")
            .arg(generatedPath)
            .arg(QString::fromStdString(calibrationSourceFile_.string())));
    appendLog(QStringLiteral("[%1] 已打开最新 lidar-后轴中心 标定：%2；x=%3 y=%4 z=%5 roll=%6 pitch=%7 yaw=%8")
                  .arg(QDateTime::currentDateTime().toString(Qt::ISODateWithMs))
                  .arg(generatedPath)
                  .arg(calibrationSpin_[0]->value(), 0, 'f', 6)
                  .arg(calibrationSpin_[1]->value(), 0, 'f', 6)
                  .arg(calibrationSpin_[2]->value(), 0, 'f', 6)
                  .arg(calibrationSpin_[3]->value(), 0, 'f', 4)
                  .arg(calibrationSpin_[4]->value(), 0, 'f', 4)
                  .arg(calibrationSpin_[5]->value(), 0, 'f', 4));
  } catch (const std::exception& exception) {
    try {
      setCalibrationWidgets(
          calibrationSpin_,
          LidarImuCalibration::readSourceTransform(
              calibrationSourceFile_, calibrationLidarKey(calibrationLidarCombo_)));
    } catch (const std::exception&) {
    }
    calibrationStatusLabel_->setText(
        calibrationStatusLabel_->text() +
        QStringLiteral("\n最新标定读取失败，当前参数仍为原始外参。"));
    appendLog(QStringLiteral("[%1] 最新 lidar-后轴中心 标定读取失败：%2；文件=%3；已恢复原始标定参数。")
                  .arg(QDateTime::currentDateTime().toString(Qt::ISODateWithMs))
                  .arg(QString::fromUtf8(exception.what()))
                  .arg(generatedPath));
  }
}

void MainWindow::saveLidarImuCalibration() {
  try {
    if (calibrationSourceFile_.empty()) resetLidarImuCalibration();
    if (calibrationSourceFile_.empty()) throw std::runtime_error("没有可保存的原始标定文件");
    calibrationDefaultFile_ = LidarImuCalibration::generatedPath(
        calibrationSourceFile_, lidarImuCalibrationEdit_->text().toStdString());
    QString error;
    if (!LidarImuCalibration::writeTransform(calibrationSourceFile_, calibrationDefaultFile_,
                                             calibrationMatrixFromWidgets(calibrationSpin_), &error,
                                             calibrationLidarKey(calibrationLidarCombo_)))
      throw std::runtime_error(error.toStdString());
    bool cameraDerived = false;
    try {
      (void)LidarImuCalibration::readMidrangeCameraToImu(calibrationDefaultFile_);
      cameraDerived = true;
    } catch (const std::exception&) {
    }
    calibrationStatusLabel_->setText(
        QStringLiteral("已保存：%1\n%2")
            .arg(QString::fromStdString(calibrationDefaultFile_.string()))
            .arg(cameraDerived
                     ? QStringLiteral("四路 lidar→后轴中心已同步更新，并自动推导中距相机→后轴中心。")
                     : QStringLiteral("四路 lidar→后轴中心已同步更新；原始标定缺少中距相机关系。")));
    appendLog(QStringLiteral("[%1] 雷达-后轴外参已保存：%2；%3；位置 x=%4 y=%5 z=%6")
                  .arg(QDateTime::currentDateTime().toString(Qt::ISODateWithMs))
                  .arg(QString::fromStdString(calibrationDefaultFile_.string()))
                  .arg(cameraDerived ? QStringLiteral("已包含 midrange_camera→后轴")
                                     : QStringLiteral("未找到 midrange_camera 原始外参"))
                  .arg(calibrationSpin_[0]->value(), 0, 'f', 6)
                  .arg(calibrationSpin_[1]->value(), 0, 'f', 6)
                  .arg(calibrationSpin_[2]->value(), 0, 'f', 6));
    if (resumeAllAfterCalibration_) {
      resumeAllAfterCalibration_ = false;
      calibrationStatusLabel_->setText(
          QStringLiteral("外参已保存，正在继续四雷达合并及后续处理：%1")
              .arg(QString::fromStdString(calibrationDefaultFile_.string())));
      appendLog(QStringLiteral("手动标定已确认；一键流程继续执行四雷达合并、OCC、精修和拼图。"));
      QTimer::singleShot(0, this, [this] {
        const bool previousRunRtf = runRtfStageInBatch_;
        runRtfStageInBatch_ = false;
        startPipeline(PipelineRunTarget::All);
        runRtfStageInBatch_ = previousRunRtf;
      });
    }
  } catch (const std::exception& exception) {
    QMessageBox::warning(this, QStringLiteral("保存标定失败"), QString::fromUtf8(exception.what()));
    appendLog(QStringLiteral("lidar-后轴中心 外参保存失败：%1").arg(QString::fromUtf8(exception.what())));
  }
}

void MainWindow::showCalibrationWorkspace() {
  if (!visualizationStack_ || !calibrationVisualizationPage_) return;
  stopAutoFrame();
  visualizationStack_->setCurrentWidget(calibrationVisualizationPage_);
  statusLabel_->setText(QStringLiteral("● lidar-后轴中心 手动标定"));
  statusLabel_->setStyleSheet(QStringLiteral("color:#8ec5ff;font-weight:700;"));
}

void MainWindow::renderCalibrationTrajectory(bool resetView) {
  if (!calibrationTrajectoryView_) return;
  calibrationTrajectoryView_->setPoints(
      calibrationWorkspace_.trajectoryPreview(calibrationSelectedTrajectory_), resetView);
}

void MainWindow::updateCalibrationSelection() {
  if (!calibrationTrajectoryView_ || calibrationWorkspace_.empty()) return;
  calibrationSelectedTrajectory_ = calibrationWorkspace_.selectTrajectory(
      calibrationTrajectoryView_->selectionWorldPolygons());
  renderCalibrationTrajectory(false);
  calibrationResetCloudView_ = true;

  if (calibrationSelectedTrajectory_.empty()) {
    ++calibrationPreviewGeneration_;
    calibrationPreviewPending_ = false;
    if (calibrationLogView_) calibrationLogView_->clear();
    if (calibrationTrajectoryStatusLabel_)
      calibrationTrajectoryStatusLabel_->setText(
          QStringLiteral("未选中轨迹点；左键拖框可叠加选择多个路段。"));
    if (calibrationCloudView_) calibrationCloudView_->setPoints({});
    if (calibrationCloudStatusLabel_)
      calibrationCloudStatusLabel_->setText(QStringLiteral("请在左侧框选一段后轴轨迹。"));
    return;
  }

  const auto& trajectory = calibrationWorkspace_.trajectory();
  const CalibrationTrajectoryPoint& first = trajectory[calibrationSelectedTrajectory_.front()];
  const CalibrationTrajectoryPoint& last = trajectory[calibrationSelectedTrajectory_.back()];
  const double duration = std::max(0.0, static_cast<double>(last.timestamp - first.timestamp) * 1e-9);
  const double distance = (last.imuTranslation - first.imuTranslation).norm();
  double maximumVelocity = 0.0;
  QStringList trajectoryLines;
  trajectoryLines.reserve(static_cast<int>(std::min<std::size_t>(
      calibrationSelectedTrajectory_.size(), static_cast<std::size_t>(std::numeric_limits<int>::max()))));
  for (std::size_t position = 0U; position < calibrationSelectedTrajectory_.size(); ++position) {
    const CalibrationTrajectoryPoint& current =
        trajectory[calibrationSelectedTrajectory_[position]];
    const CalibrationTrajectoryPoint& previous = position == 0U
        ? current : trajectory[calibrationSelectedTrajectory_[position - 1U]];
    const Eigen::Vector3d delta = current.imuTranslation - previous.imuTranslation;
    const double seconds = position == 0U ? 0.0
        : static_cast<double>(current.timestamp - previous.timestamp) * 1e-9;
    const double velocity = seconds > 1e-6 ? delta.norm() / seconds : 0.0;
    if (seconds > 1e-6)
      maximumVelocity = std::max(maximumVelocity, velocity);
    trajectoryLines.push_back(
        QStringLiteral("%1 | X:%2,Y:%3,Z:%4 | dX:%5,dY:%6,dZ:%7 | V:%8 m/s")
            .arg(QString::number(current.timestamp))
            .arg(current.imuTranslation.x(), 0, 'f', 3)
            .arg(current.imuTranslation.y(), 0, 'f', 3)
            .arg(current.imuTranslation.z(), 0, 'f', 3)
            .arg(delta.x(), 0, 'f', 3).arg(delta.y(), 0, 'f', 3)
            .arg(delta.z(), 0, 'f', 3).arg(velocity, 0, 'f', 2));
  }
  if (calibrationLogView_) calibrationLogView_->setPlainText(trajectoryLines.join('\n'));
  if (calibrationTrajectoryStatusLabel_)
    calibrationTrajectoryStatusLabel_->setText(
        QStringLiteral("已选 %1 个轨迹点 · 时间 %2 s · 首尾距离 %3 m · 最大速度 %4 m/s")
            .arg(calibrationSelectedTrajectory_.size()).arg(duration, 0, 'f', 2)
            .arg(distance, 0, 'f', 2).arg(maximumVelocity, 0, 'f', 2));
  refreshLidarImuCalibrationPreview();
}

void MainWindow::clearCalibrationSelection() {
  calibrationSelectedTrajectory_.clear();
  ++calibrationPreviewGeneration_;
  calibrationPreviewPending_ = false;
  if (calibrationLogView_) calibrationLogView_->clear();
  if (calibrationTrajectoryView_) {
    const QSignalBlocker blocker(calibrationTrajectoryView_);
    calibrationTrajectoryView_->clearSelectionRectangles();
  }
  renderCalibrationTrajectory(false);
  if (calibrationCloudView_) calibrationCloudView_->setPoints({});
  calibrationResetCloudView_ = true;
  if (calibrationTrajectoryStatusLabel_)
    calibrationTrajectoryStatusLabel_->setText(
        calibrationWorkspace_.empty()
            ? QStringLiteral("等待加载后轴轨迹")
            : QStringLiteral("框选已清空；左键拖框可重新选择轨迹。"));
  if (calibrationCloudStatusLabel_)
    calibrationCloudStatusLabel_->setText(QStringLiteral("请在左侧框选一段后轴轨迹。"));
}

void MainWindow::invalidateCalibrationWorkspace(const QString& reason) {
  calibrationWorkspace_.clear();
  calibrationSelectedTrajectory_.clear();
  ++calibrationPreviewGeneration_;
  calibrationPreviewPending_ = false;
  calibrationSourceFile_.clear();
  calibrationDefaultFile_.clear();
  calibrationResetCloudView_ = true;
  if (calibrationLogView_) calibrationLogView_->clear();
  if (calibrationTrajectoryView_) {
    const QSignalBlocker blocker(calibrationTrajectoryView_);
    calibrationTrajectoryView_->clearSelectionRectangles();
    calibrationTrajectoryView_->setPoints({}, true);
  }
  if (calibrationCloudView_) calibrationCloudView_->setPoints({}, true);
  if (calibrationTrajectoryStatusLabel_)
    calibrationTrajectoryStatusLabel_->setText(QStringLiteral("等待加载当前工程后轴轨迹"));
  if (calibrationCloudStatusLabel_)
    calibrationCloudStatusLabel_->setText(QStringLiteral("请先打开当前标定工程。"));
  if (calibrationStatusLabel_) calibrationStatusLabel_->setText(reason);
}

void MainWindow::refreshLidarImuCalibrationPreview() {
  const std::uint64_t generation = ++calibrationPreviewGeneration_;
  if (!calibrationCloudView_ || calibrationWorkspace_.empty() ||
      calibrationSourceFile_.empty()) {
    calibrationPreviewPending_ = false;
    return;
  }
  if (calibrationSelectedTrajectory_.empty()) {
    calibrationPreviewPending_ = false;
    calibrationCloudView_->setPoints({});
    if (calibrationCloudStatusLabel_)
      calibrationCloudStatusLabel_->setText(QStringLiteral("请在左侧框选一段后轴轨迹。"));
    return;
  }
  if (calibrationPreviewWatcher_ == nullptr) return;
  if (calibrationPreviewWatcher_->isRunning()) {
    calibrationPreviewPending_ = true;
    if (calibrationCloudStatusLabel_)
      calibrationCloudStatusLabel_->setText(
          QStringLiteral("正在更新点云；已记录最新轨迹/外参，完成后立即刷新…"));
    return;
  }
  calibrationPreviewPending_ = false;
  if (calibrationCloudStatusLabel_)
    calibrationCloudStatusLabel_->setText(
        QStringLiteral("正在后台读取并生成点云预览，界面可继续操作…"));

  const ManualCalibrationWorkspace workspace = calibrationWorkspace_;
  const std::vector<std::size_t> selected = calibrationSelectedTrajectory_;
  const Eigen::Matrix4d lidarToImu =
      calibrationMatrixFromWidgets(calibrationSpin_);
  calibrationPreviewWatcher_->setFuture(QtConcurrent::run(
      [workspace, selected, lidarToImu, generation] {
        CalibrationPreviewTaskResult result;
        result.generation = generation;
        try {
          // 标定参数仍作用于全部通过运动筛选的帧；这里只限制交互显示的
          // 采样规模，避免百万级顶点上传阻塞窗口。
          result.preview = workspace.buildCloudPreview(
              selected, lidarToImu, 500'000U, 80U);
        } catch (const std::exception& exception) {
          result.error = QString::fromUtf8(exception.what());
        }
        return result;
      }));
}


void MainWindow::updateGlobalDetectionBoxesDefaultPath(bool force) {
  if (!globalDetectionBoxesEdit_ || !globalMapOutputEdit_) return;
  const QString globalMapOutput = globalMapOutputEdit_->text().trimmed();
  if (globalMapOutput.isEmpty()) return;
  const fs::path nextPath = globalDetectionRegistryPath(fs::path(globalMapOutput.toStdString()));
  if (nextPath.empty()) return;
  const QString next = QString::fromStdString(nextPath.string());
  const QString current = globalDetectionBoxesEdit_->text().trimmed();
  const QString previousDefault = globalDetectionBoxesEdit_->property("autoDefaultPath").toString();
  const bool autoManaged = globalDetectionBoxesEdit_->property("autoManaged").toBool();
  if (!force) {
    if (!autoManaged) return;
    if (!current.isEmpty() && !previousDefault.isEmpty() && current != previousDefault) {
      // 用户通过文件选择器等方式改过 JSON 路径；后续不再自动覆盖。
      globalDetectionBoxesEdit_->setProperty("autoManaged", false);
      return;
    }
  }
  globalDetectionBoxesEdit_->setText(next);
  globalDetectionBoxesEdit_->setProperty("autoDefaultPath", next);
  globalDetectionBoxesEdit_->setProperty("autoManaged", true);
}

fs::path MainWindow::configuredGlobalDetectionRegistryPath() const {
  if (globalDetectionBoxesEdit_) {
    const QString configured = globalDetectionBoxesEdit_->text().trimmed();
    if (!configured.isEmpty()) {
      fs::path path(configured.toStdString());
      // 后续链路禁止回读旧坐标文件；即使旧配置仍指向原文件，也归一化到同级新文件。
      if (path.filename() != "global_detection_boxes_lidar-后轴中心.json")
        path = path.parent_path() / "global_detection_boxes_lidar-后轴中心.json";
      return path;
    }
  }
  if (!globalMapOutputEdit_) return {};
  return globalDetectionRegistryPath(fs::path(globalMapOutputEdit_->text().trimmed().toStdString()));
}

fs::path MainWindow::configuredLidarImuCalibrationPath() const {
  const fs::path configured = lidarImuCalibrationEdit_
      ? fs::path(lidarImuCalibrationEdit_->text().trimmed().toStdString())
      : fs::path{};
  if (!calibrationDefaultFile_.empty() &&
      fs::is_regular_file(calibrationDefaultFile_) &&
      (configured == calibrationDefaultFile_ ||
       configured == calibrationDefaultFile_.parent_path())) {
    // 当前会话明确打开或刚保存过该文件；把文件而不是宽泛目录传给后续链路，
    // 避免混合车辆场景因 meta 车号不同而丢失用户刚完成的雷达→后轴标定。
    return calibrationDefaultFile_;
  }
  return configured;
}

void MainWindow::refreshInputList() {
  rtfInputList_->clear();
  for (const InputItem& item : rtfInputs_)
    rtfInputList_->addItem(QString::fromStdString(item.sourcePath.string()));
  inputList_->clear();
  for (const InputItem& item : inputs_) inputList_->addItem(QString::fromStdString(item.sourcePath.string()));
}

void MainWindow::chooseDirectory(QLineEdit* target) {
  const QString directory = selectPath(this, QStringLiteral("选择目录"), target->text(),
                                       QFileDialog::Directory);
  if (!directory.isEmpty()) target->setText(directory);
}

void MainWindow::chooseModel() {}

void MainWindow::notifySettingsChanged() {
  if (running_) {
    Q_EMIT settingsChanged(settings_);
  } else if ((inferenceVisualButton_ && inferenceVisualButton_->isChecked()) ||
             (refineVisualButton_ && refineVisualButton_->isChecked())) {
    // 连续旋动参数时合并为一次后台重算，避免阻塞界面或反复初始化 ONNX 会话。
    previewRefreshTimer_->start();
  }
}

void MainWindow::setNavigationTrajectorySmoothing(bool enabled) {
  if (settings_.dataset.smoothNavigationTrajectory == enabled) return;
  settings_.dataset.smoothNavigationTrajectory = enabled;
  if (!calibrationWorkspace_.empty()) {
    // 直接从只读 CSV 重载当前标定工程，确保多 bag 各自独立平滑且沿用
    // 标定页既有的自动筛选，不创建任何额外匹配表或中间文件。
    resetLidarImuCalibration();
  }
  appendLog(enabled
                ? QStringLiteral("组合导航轨迹平滑已开启：后续标定、数据整理和合图统一使用平滑后的后轴位姿及运动筛选结果；原始后轴轨迹文件不变。")
                : QStringLiteral("组合导航轨迹平滑已关闭：后续处理恢复使用原始后轴位姿；原始轨迹文件未改变。"));
  notifySettingsChanged();
}

void MainWindow::resetSettingsFromConfig() {
  if (projectionButton_ && projectionButton_->isChecked()) projectionButton_->setChecked(false);
  try {
    settings_ = SettingsCodec::defaults();
    const auto setStage = [this](const char* name, bool checked) {
      if (auto* box = findChild<QCheckBox*>(QString::fromLatin1(name))) {
        const QSignalBlocker blocker(box);
        box->setChecked(checked);
      }
    };
    setStage("datasetStageInclude", settings_.runDatasetStage);
    setStage("inferenceStageInclude", settings_.runInferenceStage);
    setStage("refineStageInclude", settings_.runRefineStage);
    setStage("mergeStageInclude", settings_.merge.enabled);
    beforeView_->setPointSize(settings_.globalRefine.displayPointSize);
    afterView_->setPointSize(settings_.globalRefine.displayPointSize);
    globalView_->setPointSize(settings_.globalRefine.displayPointSize);
    notifySettingsChanged();
    // 当前按钮属于即将被替换的页面，延迟到本轮事件结束再重建，避免删除信号发送者。
    QTimer::singleShot(0, this, [this] {
      QWidget* previous = parameterScroll_->takeWidget();
      parameterScroll_->setWidget(buildParameterTabs());
      reserveReadableControlSizes(parameterScroll_->widget());
      parameterTabs_->setCurrentIndex(2);  // 返回“逐帧精修”页，便于继续调参。
      if (previous) previous->deleteLater();
    });
    appendLog(QStringLiteral("参数已从 %1 重置。")
                  .arg(QString::fromStdString(SettingsCodec::defaultConfigPath().string())));
  } catch (const std::exception& exception) {
    QMessageBox::critical(this, QStringLiteral("重置参数失败"), QString::fromUtf8(exception.what()));
  }
}

void MainWindow::saveSettingsToConfig() {
  QString error;
  const fs::path path = SettingsCodec::defaultConfigPath();
  PipelineSettings persisted = settings_;
  persisted.inference.backend = DeviceBackend::Cpu;  // GPU 仅是当前会话显式选择，不写成下次默认。
  if (!SettingsCodec::saveFile(path, persisted, &error)) {
    QMessageBox::critical(this, QStringLiteral("保存参数失败"), error);
    return;
  }
  appendLog(QStringLiteral("当前参数已保存到 %1。")
                .arg(QString::fromStdString(path.string())));
}

void MainWindow::refreshCurrentPreview() {
  if (running_ || frameRecords_.empty() ||
      currentFrameIndex_ >= frameRecords_.size()) return;
  const FrameRecord& record = frameRecords_[currentFrameIndex_];
  if (record.kind == PreviewKind::Inference &&
      (!inferenceVisualButton_->isChecked() || !fs::is_regular_file(record.beforePath))) return;
  if (record.kind == PreviewKind::Refine &&
      (!refineVisualButton_->isChecked() || !fs::is_regular_file(record.beforePath))) return;
  PreviewRefreshRequest request;
  request.kind = record.kind;
  request.inputPath = record.beforePath;
  request.modelPath = modelEdit_->text().toStdString();
  request.settings = settings_;
  statusLabel_->setText(QStringLiteral("● 正在刷新预览"));
  Q_EMIT refreshPreviewRequested(std::move(request));
}

void MainWindow::startPipeline() {
  startPipeline(PipelineRunTarget::All);
}

void MainWindow::runDatasetStage() { startPipeline(PipelineRunTarget::Dataset); }
void MainWindow::runRtfStage() { startPipeline(PipelineRunTarget::RtfToClip); }
void MainWindow::runInferenceStage() { startPipeline(PipelineRunTarget::Inference); }
void MainWindow::runRefineStage() { startPipeline(PipelineRunTarget::Refine); }
void MainWindow::runMergeStage() { startPipeline(PipelineRunTarget::Merge); }

void MainWindow::choosePcdMergeInputs() {
  QFileDialog dialog(this, QStringLiteral("选择需要合并的 PCD 文件"),
                     pcdMergeInputs_.empty()
                         ? QString()
                         : QString::fromStdString(pcdMergeInputs_.back().parent_path().string()),
                     QStringLiteral("PCD 点云 (*.pcd)"));
  dialog.setFileMode(QFileDialog::ExistingFiles);
  configurePathDialog(&dialog);
  if (dialog.exec() != QDialog::Accepted) return;
  const QStringList selected = dialog.selectedFiles();
  if (selected.empty()) return;
  pcdMergeInputs_.reserve(pcdMergeInputs_.size() +
                          static_cast<std::size_t>(selected.size()));
  for (const QString& file : selected) {
    const fs::path candidate(file.toStdString());
    if (!fs::is_regular_file(candidate) ||
        QString::fromStdString(candidate.extension().string())
                .compare(QStringLiteral(".pcd"), Qt::CaseInsensitive) != 0)
      continue;
    std::error_code canonicalError;
    const fs::path canonical = fs::weakly_canonical(candidate, canonicalError);
    const fs::path path = canonicalError ? candidate.lexically_normal() : canonical;
    if (std::find(pcdMergeInputs_.begin(), pcdMergeInputs_.end(), path) !=
        pcdMergeInputs_.end()) continue;
    pcdMergeInputs_.push_back(path);
    if (pcdMergeInputList_)
      pcdMergeInputList_->addItem(QString::fromStdString(path.string()));
  }
  rememberPaths(selected);
  if (pcdMergeStatusLabel_)
    pcdMergeStatusLabel_->setText(
        QStringLiteral("已累计选择 %1 个 PCD 文件，将按列表顺序合并。可再次点击选择继续添加。")
            .arg(pcdMergeInputs_.size()));
}

void MainWindow::mergeSelectedPcdFiles() {
  const fs::path output = pcdMergeOutputEdit_
      ? fs::path(pcdMergeOutputEdit_->text().trimmed().toStdString())
      : fs::path{};
  if (pcdMergeInputs_.size() < 2U || output.empty()) {
    QMessageBox::warning(this, QStringLiteral("无法合并"),
                         QStringLiteral("请至少选择两个 PCD 文件，并设置总地图保存路径和文件名。"));
    return;
  }
  if (fs::exists(output) &&
      QMessageBox::question(
          this, QStringLiteral("覆盖已有文件"),
          QStringLiteral("输出文件已存在，是否覆盖？\n%1")
              .arg(QString::fromStdString(output.string())),
          QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
    return;

  pcdMergeRunButton_->setEnabled(false);
  pcdMergeStatusLabel_->setText(QStringLiteral("正在原样合并 %1 个 PCD 文件…")
                                    .arg(pcdMergeInputs_.size()));
  QApplication::setOverrideCursor(Qt::WaitCursor);
  QString error;
  std::size_t mergedPoints = 0U;
  const bool success = PointCloudIO::mergePcdFiles(
      pcdMergeInputs_, output, &error, &mergedPoints);
  QApplication::restoreOverrideCursor();
  pcdMergeRunButton_->setEnabled(true);
  if (!success) {
    pcdMergeStatusLabel_->setText(QStringLiteral("合并失败：%1").arg(error));
    QMessageBox::critical(this, QStringLiteral("PCD 合并失败"), error);
    return;
  }
  pcdMergeOutput_ = QString::fromStdString(output.string());
  pcdMergeStatusLabel_->setText(
      QStringLiteral("合并完成：%1 个文件，共 %2 个点。\n%3")
          .arg(pcdMergeInputs_.size()).arg(mergedPoints)
          .arg(QString::fromStdString(output.string())));
  appendLog(QStringLiteral("多 PCD 原样合并完成：%1 个文件，%2 个点，输出 %3")
                .arg(pcdMergeInputs_.size()).arg(mergedPoints)
                .arg(QString::fromStdString(output.string())));
}

PipelineRequest MainWindow::makeRequest(PipelineRunTarget target) const {
  PipelineRequest request;
  request.target = target;
  request.rtfInputs = rtfInputs_;
  request.inputs = inputs_;
  // 标准发布布局为 <包根>/bin/groundextractor + <包根>/rtf2ros.sh；
  // 同时兼容旧包把脚本放在 bin 的布局。绝不能回退到
  // __FILE__：它是编译机的绝对源码路径，交付后必然失效。
  const fs::path executableDirectory = QCoreApplication::applicationDirPath().toStdString();
  const std::array<fs::path, 2> rtfScriptCandidates = {
      executableDirectory.parent_path() / "rtf2ros.sh",
      executableDirectory / "rtf2ros.sh",
  };
  request.rtfScript = rtfScriptCandidates.front();
  for (const fs::path& candidate : rtfScriptCandidates) {
    if (fs::is_regular_file(candidate)) {
      request.rtfScript = candidate;
      break;
    }
  }
  request.dataClipOutput = dataClipOutputEdit_->text().toStdString();
  request.ros2BagOutput = ros2BagOutputEdit_->text().toStdString();
  request.datasetOutput = datasetOutputEdit_->text().toStdString();
  request.inferenceOutput = inferenceOutputEdit_->text().toStdString();
  request.refineOutput = refineOutputEdit_->text().toStdString();
  request.globalMapOutput = globalMapOutputEdit_->text().toStdString();
  request.calibrationRoot = calibrationEdit_->text().toStdString();
  request.lidarImuCalibrationRoot = configuredLidarImuCalibrationPath();
  request.modelPath = modelEdit_->text().toStdString();
  request.poseRoot = poseRootEdit_->text().toStdString();
  request.settings = settings_;
  request.visualizeInference = inferenceVisualButton_ != nullptr && inferenceVisualButton_->isChecked();
  request.visualizeRefine = refineVisualButton_ != nullptr && refineVisualButton_->isChecked();
  request.visualizeMerge = mergeVisualButton_ != nullptr && mergeVisualButton_->isChecked();
  request.runRtfStage = runRtfStageInBatch_;
  return request;
}

void MainWindow::startPipeline(PipelineRunTarget target) {
  if (running_ || globalFilterRunning_) return;
  const bool hasDownstreamStage = settings_.runDatasetStage ||
      settings_.runInferenceStage || settings_.runRefineStage || settings_.merge.enabled;
  if (target == PipelineRunTarget::All && runRtfStageInBatch_ && hasDownstreamStage) {
    resumeAllAfterCalibration_ = true;
    appendLog(QStringLiteral(
        "一键流程分为两段：先执行 rtfbag→clip；完成后暂停并进入手动标定，保存外参后自动继续后续阶段。"));
    startPipeline(PipelineRunTarget::RtfToClip);
    return;
  }
  const bool willConvert = target == PipelineRunTarget::RtfToClip ||
      (target == PipelineRunTarget::All && runRtfStageInBatch_);
  if (willConvert && rtfInputs_.empty()) {
    QMessageBox::warning(this, QStringLiteral("缺少 rtfbag"),
                         QStringLiteral("rtfbag->clip 运行前请添加至少一个文件或目录。"));
    return;
  }
  if (willConvert && dataClipOutputEdit_->text().trimmed().isEmpty()) {
    QMessageBox::warning(this, QStringLiteral("缺少输出"),
                         QStringLiteral("请设置 data_clip 输出目录。"));
    return;
  }
  if (willConvert && settings_.dataset.saveRos2Mcap &&
      ros2BagOutputEdit_->text().trimmed().isEmpty()) {
    QMessageBox::warning(this, QStringLiteral("缺少输出"),
                         QStringLiteral("已启用保存为ROS2 bag，请设置 ROS2 MCAP 输出目录。"));
    return;
  }
  const bool willMerge = target == PipelineRunTarget::Merge ||
      (target == PipelineRunTarget::All && settings_.merge.enabled);
  if (willMerge && manualEditor_ && manualEditor_->dirty()) {
    const auto answer = QMessageBox::question(
        this, QStringLiteral("全局精修尚未保存"),
        QStringLiteral("重新合并地图会覆盖当前内存编辑。确认放弃未保存操作并继续？"));
    if (answer != QMessageBox::Yes) return;
  }
  if (willMerge) {
    manualEditor_.reset();
    if (globalView_) globalView_->setPoints({});
    if (globalSaveButton_) globalSaveButton_->setEnabled(false);
    if (manualUndoButton_) manualUndoButton_->setEnabled(false);
    if (manualRedoButton_) manualRedoButton_->setEnabled(false);
  }
  if ((target == PipelineRunTarget::Dataset ||
       (target == PipelineRunTarget::All && settings_.runDatasetStage)) && inputs_.empty()) {
    QMessageBox::warning(this, QStringLiteral("缺少输入"), QStringLiteral("原始数据合并/一键运行前请先添加 data_clip 文件或目录。"));
    return;
  }
  const bool needsInference = target == PipelineRunTarget::Inference ||
      (target == PipelineRunTarget::All && settings_.runInferenceStage);
  if (needsInference && !fs::is_regular_file(modelEdit_->text().toStdString())) {
    QMessageBox::warning(this, QStringLiteral("模型无效"), QStringLiteral("请选择存在的 ONNX 模型。")); return;
  }
  PipelineRequest request = makeRequest(target);
  activeTarget_ = target;
  activeRunIncludesRtf_ = target == PipelineRunTarget::RtfToClip ||
      (target == PipelineRunTarget::All && request.runRtfStage);
  if (target == PipelineRunTarget::All || target == PipelineRunTarget::Inference ||
      target == PipelineRunTarget::Refine) {
    frameRecords_.clear();
    currentFrameIndex_ = 0U;
    syncFrameSelector();
  }
  paused_ = false;
  refineProcessing_ = target == PipelineRunTarget::Refine;
  pauseButton_->setText(QStringLiteral("暂停"));
  appendLog(target == PipelineRunTarget::All
                ? QStringLiteral("开始一键任务。所有输出路径均由当前面板设置。")
                : QStringLiteral("开始独立阶段任务；无需依赖前序阶段，将从已选择数据或对应路径自动发现输入。"));
  Q_EMIT startRequested(std::move(request));
}

void MainWindow::togglePause() {
  paused_ = !paused_;
  pauseButton_->setText(paused_ ? QStringLiteral("继续") : QStringLiteral("暂停"));
  Q_EMIT pauseRequested(paused_);
}

void MainWindow::onPreview(FramePreview preview) {
  if (preview.kind == PreviewKind::GlobalMap) {
    if (mergeVisualButton_ && mergeVisualButton_->isChecked()) {
      visualizationStack_->setCurrentIndex(1);
      loadOfflineGlobalMap();
      setStandaloneFrameTitle(preview.title);
    }
    return;
  }
  const bool enabled = (preview.kind == PreviewKind::Inference && inferenceVisualButton_ &&
                        inferenceVisualButton_->isChecked()) ||
                       (preview.kind == PreviewKind::Refine && refineVisualButton_ &&
                        refineVisualButton_->isChecked());
  // 开关关闭后可能仍有一个已排队的跨线程预览；在 UI 边界再次拦截，保证窗口保持空白。
  if (!enabled) return;
  if (projectionButton_ && projectionButton_->isChecked()) return;
  visualizationStack_->setCurrentIndex(0);
  beforeView_->setPoints(preview.before);
  afterView_->setPoints(preview.after);
  afterView_->applyCameraState(beforeView_->cameraOrientation(), beforeView_->cameraPan(),
                               beforeView_->cameraDistance(), beforeView_->cameraPivot());
  if (!preview.afterPath.empty()) {
    const auto duplicate = std::find_if(frameRecords_.begin(), frameRecords_.end(), [&](const FrameRecord& record) {
      return record.afterPath == preview.afterPath;
    });
    if (duplicate == frameRecords_.end()) {
      frameRecords_.push_back({preview.kind, preview.title, preview.beforePath, preview.afterPath});
      currentFrameIndex_ = frameRecords_.size() - 1U;
      const QSignalBlocker blocker(frameSelector_);
      if (frameSelector_->count() == 1 && frameRecords_.size() == 1U) frameSelector_->clear();
      frameSelector_->addItem(preview.title);
    } else {
      currentFrameIndex_ = static_cast<std::size_t>(std::distance(frameRecords_.begin(), duplicate));
      duplicate->beforePath = preview.beforePath;
      duplicate->title = preview.title;
      duplicate->kind = preview.kind;
      const QSignalBlocker blocker(frameSelector_);
      frameSelector_->setItemText(static_cast<int>(currentFrameIndex_), preview.title);
    }
  }
  updateFrameSelectionDisplay();
  currentMask_ = preview.bevMask;
  if (!currentMask_.isNull()) {
    maskView_->setPixmap(QPixmap::fromImage(currentMask_).scaled(
        maskView_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
  } else {
    maskView_->setText(QStringLiteral("当前帧无 BEV 掩码"));
  }
  if (!running_) {
    statusLabel_->setText(QStringLiteral("● 预览已刷新"));
    statusLabel_->setStyleSheet(QStringLiteral("color:#76d69a;font-weight:700;"));
  }
  updateFrameNavigation();
}

void MainWindow::onProgress(StageProgress progress) {
  if (progress.stage == PipelineStage::Dataset) {
    if (displayedProgressStage_ != progress.stage ||
        displayedProgressTotal_ != progress.total || progress.current == 0U) {
      displayedProgressCurrent_ = 0U;
      displayedProgressTotal_ = progress.total;
    }
    displayedProgressStage_ = progress.stage;
    // 多 bag 并行线程可能以不同事件顺序抵达 UI；丢弃过期值，进度只允许前进。
    if (progress.current < displayedProgressCurrent_) return;
    displayedProgressCurrent_ = progress.current;
  } else {
    displayedProgressStage_ = progress.stage;
    displayedProgressCurrent_ = progress.current;
    displayedProgressTotal_ = progress.total;
  }
  if (progress.stage == PipelineStage::Refine && !refineProcessing_ &&
      refineVisualButton_ && refineVisualButton_->isChecked()) {
    frameRecords_.clear();
    currentFrameIndex_ = 0U;
  }
  refineProcessing_ = progress.stage == PipelineStage::Refine;
  updateFrameNavigation();
  const int maximum = static_cast<int>(std::min<std::size_t>(
      progress.total, static_cast<std::size_t>(std::numeric_limits<int>::max())));
  const int value = static_cast<int>(std::min<std::size_t>(
      progress.current, static_cast<std::size_t>(std::max(maximum, 0))));
  progressBar_->setRange(0, std::max(maximum, 1));
  progressBar_->setValue(value);
  progressBar_->setFormat(QStringLiteral("%1 · %2/%3 · %4").arg(stageName(progress.stage)).arg(progress.current).arg(progress.total).arg(progress.item));
}

void MainWindow::onCompleted(bool success, const QString& message) {
  refineProcessing_ = false;
  appendLog(message);
  statusLabel_->setText(success ? QStringLiteral("● 已完成") : QStringLiteral("● 已停止"));
  statusLabel_->setStyleSheet(success ? QStringLiteral("color:#76d69a;font-weight:700;") : QStringLiteral("color:#f09a8f;font-weight:700;"));
  if (!success && message != QStringLiteral("任务已取消。")) QMessageBox::critical(this, QStringLiteral("处理失败"), message);
  const bool clipJustCompleted = activeRunIncludesRtf_;
  if (!success && activeTarget_ == PipelineRunTarget::RtfToClip)
    resumeAllAfterCalibration_ = false;
  if (success && clipJustCompleted && calibrationStatusLabel_) {
    // Make the post-clip default immediately visible.  If the operator had
    // already saved a manual version, show that version as the next editing
    // baseline while the reset button still restores the original source.
    resetLidarImuCalibration();
    if (!calibrationDefaultFile_.empty() && fs::is_regular_file(calibrationDefaultFile_)) {
      try {
        setCalibrationWidgets(
            calibrationSpin_, LidarImuCalibration::readTransform(
                calibrationDefaultFile_, calibrationLidarKey(calibrationLidarCombo_)));
        refreshLidarImuCalibrationPreview();
        appendLog(QStringLiteral("[%1] 已加载当前 lidar-后轴中心 标定版本：%2")
                      .arg(QDateTime::currentDateTime().toString(Qt::ISODateWithMs))
                      .arg(QString::fromStdString(calibrationDefaultFile_.string())));
      } catch (const std::exception& exception) {
        appendLog(QStringLiteral("当前 lidar-后轴中心 标定加载失败：%1").arg(QString::fromUtf8(exception.what())));
      }
    }
    if (resumeAllAfterCalibration_) {
      calibrationStatusLabel_->setText(
          calibrationStatusLabel_->text() +
          QStringLiteral("\n一键流程已暂停：请框选轨迹完成手动标定；点击“保存外参”后自动继续。"));
      appendLog(QStringLiteral("rtfbag→clip 已完成；等待手动标定保存，后续阶段尚未启动。"));
    }
  }
  if (success && refineVisualButton_ && refineVisualButton_->isChecked() && frameRecords_.empty()) loadOfflineRefineFrames();
  if (success && inferenceVisualButton_ && inferenceVisualButton_->isChecked() && frameRecords_.empty())
    loadOfflineInferenceFrames();
  if (success) {
    const fs::path globalMap = fs::path(globalMapOutputEdit_->text().toStdString()) / "global_map.pcd";
    if (fs::is_regular_file(globalMap)) {
      try {
        const std::vector<DetectionBox> boxes = currentGlobalDetectionBoxes();
        const fs::path registryPath = configuredGlobalDetectionRegistryPath();
        appendLog(QStringLiteral("全局检测框 JSON 就绪：%1（保留框 %2 个）。")
                      .arg(QString::fromStdString(registryPath.string()))
                      .arg(boxes.size()));
      } catch (const std::exception& exception) {
        appendLog(QStringLiteral("全局检测框 JSON 创建失败：%1").arg(QString::fromUtf8(exception.what())));
      }
    }
  }
  if (success && mergeVisualButton_ && mergeVisualButton_->isChecked() && globalView_->pointCount() == 0U)
    loadOfflineGlobalMap();
  updateFrameNavigation();
}

void MainWindow::setRunning(bool running) {
  running_ = running;
  if (running) stopAutoFrame();
  startButton_->setEnabled(!running);
  for (QPushButton* button : {rtfRunButton_, datasetRunButton_, inferenceRunButton_, refineRunButton_, mergeRunButton_})
    if (button) button->setEnabled(!running);
  pauseButton_->setEnabled(running);
  cancelButton_->setEnabled(running);
  if (running) { statusLabel_->setText(QStringLiteral("● 处理中")); statusLabel_->setStyleSheet(QStringLiteral("color:#63b5f6;font-weight:700;")); }
  else { paused_ = false; refineProcessing_ = false; pauseButton_->setText(QStringLiteral("暂停")); }
  updateFrameNavigation();
  updateGlobalEditControls();
}

void MainWindow::updateFrameNavigation() {
  const bool editing = projectionButton_ != nullptr && projectionButton_->isChecked();
  const bool enabled = frameRecords_.size() > 1U && !refineProcessing_ &&
                       !globalFilterRunning_ && !editing && !running_;
  previousFrameButton_->setEnabled(enabled && currentFrameIndex_ > 0U);
  nextFrameButton_->setEnabled(enabled && currentFrameIndex_ + 1U < frameRecords_.size());
  const bool refineAuto = enabled && currentFrameIndex_ < frameRecords_.size() &&
                          frameRecords_[currentFrameIndex_].kind == PreviewKind::Refine &&
                          currentFrameIndex_ + 1U < frameRecords_.size();
  autoFrameButton_->setEnabled(refineAuto || autoFrameButton_->isChecked());
  frameSelector_->setEnabled(!frameRecords_.empty() && !refineProcessing_ &&
                             !globalFilterRunning_ && !editing && !running_);
}

void MainWindow::syncFrameSelector() {
  const QSignalBlocker blocker(frameSelector_);
  frameSelector_->clear();
  for (const FrameRecord& record : frameRecords_) frameSelector_->addItem(record.title);
  if (frameRecords_.empty()) {
    frameSelector_->addItem(QStringLiteral("等待数据"));
    frameSelector_->setCurrentIndex(0);
    framePositionLabel_->clear();
  } else {
    currentFrameIndex_ = std::min(currentFrameIndex_, frameRecords_.size() - 1U);
    frameSelector_->setCurrentIndex(static_cast<int>(currentFrameIndex_));
    framePositionLabel_->setText(QStringLiteral("%1 / %2")
                                     .arg(currentFrameIndex_ + 1U)
                                     .arg(frameRecords_.size()));
  }
}

void MainWindow::updateFrameSelectionDisplay() {
  if (frameRecords_.empty() || currentFrameIndex_ >= frameRecords_.size()) {
    syncFrameSelector();
    return;
  }
  const QSignalBlocker blocker(frameSelector_);
  frameSelector_->setCurrentIndex(static_cast<int>(currentFrameIndex_));
  frameSelector_->setEditText(frameRecords_[currentFrameIndex_].title);
  framePositionLabel_->setText(QStringLiteral("%1 / %2")
                                   .arg(currentFrameIndex_ + 1U)
                                   .arg(frameRecords_.size()));
}

void MainWindow::setStandaloneFrameTitle(const QString& title) {
  stopAutoFrame();
  const QSignalBlocker blocker(frameSelector_);
  frameSelector_->clear();
  frameSelector_->addItem(title);
  frameSelector_->setCurrentIndex(0);
  frameSelector_->setEnabled(false);
  framePositionLabel_->clear();
}

void MainWindow::showPreviousFrame() {
  if (refineProcessing_ || currentFrameIndex_ == 0U) return;
  stopAutoFrame();
  displayFrame(currentFrameIndex_ - 1U);
}

void MainWindow::showNextFrame() {
  if (refineProcessing_ || currentFrameIndex_ + 1U >= frameRecords_.size()) return;
  stopAutoFrame();
  displayFrame(currentFrameIndex_ + 1U);
}

void MainWindow::toggleAutoFrame(bool enabled) {
  if (!enabled) return;
  if (running_ || currentFrameIndex_ >= frameRecords_.size() ||
      frameRecords_[currentFrameIndex_].kind != PreviewKind::Refine ||
      currentFrameIndex_ + 1U >= frameRecords_.size()) {
    stopAutoFrame();
    return;
  }
  appendLog(QStringLiteral("离线逐帧浏览已开启：直接读取已保存结果，不重算、不覆盖。"));
  advanceAutoFrame();
}

void MainWindow::advanceAutoFrame() {
  if (!autoFrameButton_->isChecked() || running_ ||
      currentFrameIndex_ >= frameRecords_.size() ||
      frameRecords_[currentFrameIndex_].kind != PreviewKind::Refine) return;
  if (currentFrameIndex_ + 1U >= frameRecords_.size()) {
    stopAutoFrame();
    statusLabel_->setText(QStringLiteral("● 自动浏览已到末帧"));
    return;
  }
  displayFrame(currentFrameIndex_ + 1U);
  if (autoFrameButton_->isChecked() && currentFrameIndex_ + 1U < frameRecords_.size())
    QTimer::singleShot(180, this, &MainWindow::advanceAutoFrame);
  else if (autoFrameButton_->isChecked()) {
    stopAutoFrame();
    statusLabel_->setText(QStringLiteral("● 自动浏览已到末帧"));
  }
}

void MainWindow::stopAutoFrame() {
  if (!autoFrameButton_ || !autoFrameButton_->isChecked()) return;
  const QSignalBlocker blocker(autoFrameButton_);
  autoFrameButton_->setChecked(false);
}

void MainWindow::jumpToFrame(int index) {
  if (index < 0 || static_cast<std::size_t>(index) >= frameRecords_.size()) return;
  stopAutoFrame();
  displayFrame(static_cast<std::size_t>(index));
}

void MainWindow::searchFrame() {
  if (frameRecords_.empty()) return;
  const QString query = frameSelector_->currentText().trimmed();
  if (query.isEmpty()) return;
  int match = -1;
  for (std::size_t index = 0; index < frameRecords_.size(); ++index) {
    if (frameRecords_[index].title.compare(query, Qt::CaseInsensitive) == 0) {
      match = static_cast<int>(index);
      break;
    }
    if (match < 0 && frameRecords_[index].title.contains(query, Qt::CaseInsensitive))
      match = static_cast<int>(index);
  }
  if (match < 0) {
    statusLabel_->setText(QStringLiteral("● 未找到匹配帧"));
    statusLabel_->setStyleSheet(QStringLiteral("color:#f0c674;font-weight:700;"));
    frameSelector_->lineEdit()->selectAll();
    return;
  }
  jumpToFrame(match);
}

void MainWindow::displayFrame(std::size_t index) {
  if (index >= frameRecords_.size() || refineProcessing_) return;
  try {
    const FrameRecord& record = frameRecords_[index];
    const bool visible = (record.kind == PreviewKind::Inference && inferenceVisualButton_->isChecked()) ||
                         (record.kind == PreviewKind::Refine && refineVisualButton_->isChecked());
    if (!visible) return;
    if (!fs::is_regular_file(record.beforePath) || !fs::is_regular_file(record.afterPath))
      throw std::runtime_error("处理前或处理后 PCD 不存在");
    // 两份旧结果都准备完成后再一起提交给 OpenGL，避免加载间隙出现左右帧错配。
    std::vector<PreviewPoint> before =
        previewPoints(record.beforePath, settings_.inference.loadDim);
    std::vector<PreviewPoint> after =
        previewPoints(record.afterPath, settings_.inference.loadDim);
    beforeView_->setPoints(before);
    afterView_->setPoints(after);
    afterView_->applyCameraState(beforeView_->cameraOrientation(), beforeView_->cameraPan(),
                                 beforeView_->cameraDistance(), beforeView_->cameraPivot());
    currentFrameIndex_ = index;
    updateFrameSelectionDisplay();
    visualizationStack_->setCurrentIndex(0);
    manualEditor_.reset();
    updateFrameNavigation();
    statusLabel_->setText(QStringLiteral("● 已读取离线结果"));
    statusLabel_->setStyleSheet(QStringLiteral("color:#76d69a;font-weight:700;"));
  } catch (const std::exception& exception) {
    appendLog(QStringLiteral("离线帧加载失败：%1").arg(QString::fromUtf8(exception.what())));
  }
}

void MainWindow::loadOfflineRefineFrames() {
  const fs::path refineRoot = refineOutputEdit_->text().toStdString();
  const fs::path inferenceRoot = inferenceOutputEdit_->text().toStdString();
  const std::vector<fs::path> outputs = recursivePcdFiles(refineRoot);
  frameRecords_.clear();
  for (const fs::path& output : outputs) {
    if (output.filename().string().find("_merged_processed") != std::string::npos) continue;
    std::error_code error;
    const fs::path relative = fs::relative(output, refineRoot, error);
    fs::path before;
    if (!error && relative.has_parent_path()) {
      before = inferenceRoot / relative.parent_path() / "pcd" / output.filename();
      if (!fs::is_regular_file(before)) before = inferenceRoot / relative.parent_path() / output.filename();
    }
    frameRecords_.push_back({PreviewKind::Refine, QString::fromStdString(output.filename().string()), before, output});
  }
  if (frameRecords_.empty()) {
    appendLog(QStringLiteral("精修可视化：在 %1 中未找到 PCD。")
                  .arg(QString::fromStdString(refineRoot.string())));
    updateFrameNavigation();
    return;
  }
  currentFrameIndex_ = 0U;
  syncFrameSelector();
  displayFrame(0U);
  appendLog(QStringLiteral("已加载 %1 帧离线精修结果，可使用上一帧/下一帧浏览。")
                .arg(frameRecords_.size()));
}

void MainWindow::loadOfflineInferenceFrames() {
  const fs::path outputRoot = inferenceOutputEdit_->text().toStdString();
  const fs::path datasetRoot = datasetOutputEdit_->text().toStdString();
  frameRecords_.clear();
  for (const fs::path& output : recursivePcdFiles(outputRoot)) {
    if (output.parent_path().filename() != "pcd") continue;
    const std::string scene = output.parent_path().parent_path().filename().string();
    const fs::path before = datasetRoot / scene / "lidars" / "LIDAR_CAR" /
                            fs::path(output.stem().string() + ".bin");
    if (!fs::is_regular_file(before)) continue;
    frameRecords_.push_back({PreviewKind::Inference,
                             QString::fromStdString(output.filename().string()), before, output});
  }
  if (frameRecords_.empty()) {
    clearDualVisualization();
    appendLog(QStringLiteral("推理可视化：未找到可配对的 LIDAR_CAR BIN 与推理 PCD。"));
    return;
  }
  currentFrameIndex_ = 0U;
  syncFrameSelector();
  displayFrame(0U);
  appendLog(QStringLiteral("已加载 %1 帧离线推理结果，可使用上一帧/下一帧浏览。")
                .arg(frameRecords_.size()));
}

void MainWindow::clearDualVisualization() {
  stopAutoFrame();
  beforeView_->setPoints({});
  afterView_->setPoints({});
  maskView_->clear();
  maskView_->setText(QStringLiteral("可视化未开启"));
  frameRecords_.clear();
  currentFrameIndex_ = 0U;
  syncFrameSelector();
  updateFrameNavigation();
}

void MainWindow::emitVisualizationState() {
  Q_EMIT visualizationChanged(inferenceVisualButton_ && inferenceVisualButton_->isChecked(),
                              refineVisualButton_ && refineVisualButton_->isChecked(),
                              mergeVisualButton_ && mergeVisualButton_->isChecked());
}

void MainWindow::toggleInferenceVisualization(bool enabled) {
  if (enabled) {
    if (refineVisualButton_->isChecked()) refineVisualButton_->setChecked(false);
    if (mergeVisualButton_->isChecked()) mergeVisualButton_->setChecked(false);
    visualizationStack_->setCurrentIndex(0);
    if (!running_) loadOfflineInferenceFrames();
    appendLog(QStringLiteral("OCC 推理可视化已开启。"));
  } else {
    clearDualVisualization();
    appendLog(QStringLiteral("OCC 推理可视化已关闭；窗口已清空。"));
  }
  emitVisualizationState();
}

void MainWindow::toggleRefineVisualization(bool enabled) {
  if (enabled) {
    if (inferenceVisualButton_->isChecked()) inferenceVisualButton_->setChecked(false);
    if (mergeVisualButton_->isChecked()) mergeVisualButton_->setChecked(false);
    visualizationStack_->setCurrentIndex(0);
    if (!running_) loadOfflineRefineFrames();
    appendLog(QStringLiteral("逐帧精修可视化已开启。"));
  } else {
    clearDualVisualization();
    appendLog(QStringLiteral("逐帧精修可视化已关闭；窗口已清空。"));
  }
  emitVisualizationState();
  updateFrameNavigation();
}

void MainWindow::loadOfflineGlobalMap() {
  const fs::path map = fs::path(globalMapOutputEdit_->text().toStdString()) / "global_map.pcd";
  if (!fs::is_regular_file(map)) {
    globalView_->setPoints({});
    appendLog(QStringLiteral("全局地图可视化：未找到 %1。")
                  .arg(QString::fromStdString(map.string())));
    return;
  }
  try {
    if (manualEditor_ && manualEditor_->loaded() && manualEditor_->path() == map) {
      showManualCloud();
      setStandaloneFrameTitle(QString::fromStdString(map.filename().string()));
      appendLog(QStringLiteral("已恢复未保存的全局精修内存视图。"));
      return;
    }
    std::vector<PreviewPoint> points = globalMapPreviewPoints(map);
    std::vector<DetectionBox> boxes;
    try {
      boxes = currentGlobalDetectionBoxes();
      appendDetectionBoxPreviewLines(&points, boxes);
    } catch (const std::exception& exception) {
      appendLog(QStringLiteral("全局检测框 JSON 显示失败：%1").arg(QString::fromUtf8(exception.what())));
    }
    globalView_->setPoints(points);
    appendLog(QStringLiteral("全局地图可视化采用全量底图 + JSON 保留框显示，不会改写 global_map.pcd。"));
    if (!boxes.empty()) {
      appendLog(QStringLiteral("全局检测框 JSON 已加载：显示保留框 %1 个。")
                    .arg(boxes.size()));
    }
    setStandaloneFrameTitle(QString::fromStdString(map.filename().string()));
    appendLog(QStringLiteral("已加载全局地图：%1").arg(QString::fromStdString(map.string())));
  } catch (const std::exception& exception) {
    appendLog(QStringLiteral("全局地图加载失败：%1").arg(QString::fromUtf8(exception.what())));
  }
}

bool MainWindow::ensureGlobalEditorLoaded() {
  const fs::path map = fs::path(globalMapOutputEdit_->text().toStdString()) / "global_map.pcd";
  if (manualEditor_ && manualEditor_->loaded() && manualEditor_->path() == map) return true;
  if (manualEditor_ && manualEditor_->dirty()) {
    QMessageBox::warning(this, QStringLiteral("存在未保存操作"),
                         QStringLiteral("当前全局地图仍有未保存操作，请先保存后再切换输出目录。"));
    return false;
  }
  if (!fs::is_regular_file(map)) {
    QMessageBox::warning(this, QStringLiteral("没有全局地图"),
                         QStringLiteral("请先生成全局地图，或选择包含 global_map.pcd 的输出目录。"));
    return false;
  }
  try {
    manualEditor_ = std::make_unique<ManualBoxEditor>(settings_.refine);
    manualEditor_->load(map);
    if (mergeVisualButton_ && !mergeVisualButton_->isChecked()) mergeVisualButton_->setChecked(true);
    visualizationStack_->setCurrentIndex(1);
    showManualCloud();
    setStandaloneFrameTitle(QString::fromStdString(map.filename().string()));
    appendLog(QStringLiteral("全局精修预览采用全量底图 + JSON 保留框显示；保存时仍按内存点云完整写回。"));
    if (manualEditor_->strippedDetectionBoxLinePoints() > 0U) {
      appendLog(QStringLiteral("已从旧全局地图内存中剥离检测框线点 %1 个；保存时是否重新写入由“框随点云保存”按钮决定。")
                    .arg(manualEditor_->strippedDetectionBoxLinePoints()));
    }
    manualStatusLabel_->setText(QStringLiteral("全局地图已载入内存；检测框由 global_detection_boxes_lidar-后轴中心.json 管理，点云操作仅在点击顶部“保存”后写入磁盘。"));
    return true;
  } catch (const std::exception& exception) {
    QMessageBox::critical(this, QStringLiteral("全局地图加载失败"), QString::fromUtf8(exception.what()));
    return false;
  }
}

std::vector<DetectionBox> MainWindow::currentGlobalDetectionBoxes() const {
  const fs::path inferenceRoot = inferenceOutputEdit_->text().toStdString();
  const fs::path refineRoot = refineOutputEdit_->text().toStdString();
  const fs::path poseRoot = poseRootEdit_->text().isEmpty()
      ? fs::path(datasetOutputEdit_->text().toStdString())
      : fs::path(poseRootEdit_->text().toStdString());
  const fs::path registryPath = configuredGlobalDetectionRegistryPath();
  const bool hasRefinedDetections = detectionJsonFileCount(refineRoot) > 0U;
  const fs::path sourceRoot = hasRefinedDetections ? refineRoot : inferenceRoot;
  const fs::path calibrationRoot = configuredLidarImuCalibrationPath();
  const fs::path datasetRoot = datasetOutputEdit_->text().toStdString();
  const GlobalDetectionSource originalSource = loadGlobalDetectionBoxes(
      sourceRoot, poseRoot, {}, datasetRoot, settings_.merge, false,
      hasRefinedDetections ? nullptr : &settings_.refine);
  const GlobalDetectionSource calibratedSource = loadGlobalDetectionBoxes(
      sourceRoot, poseRoot, calibrationRoot, datasetRoot, settings_.merge, true,
      hasRefinedDetections ? nullptr : &settings_.refine);
  bool created = false;
  const std::vector<GlobalDetectionBoxRecord> records = loadOrCreateGlobalDetectionRegistry(
      registryPath, originalSource, calibratedSource, &created);
  (void)created;
  return keptDetectionBoxes(records);
}

void MainWindow::printDetectionBoxInfoAt(QPoint position) {
  if (boxInfoPrintButton_ == nullptr || !boxInfoPrintButton_->isChecked()) return;
  if (!ensureGlobalEditorLoaded()) return;
  try {
    const std::vector<DetectionBox> boxes = currentGlobalDetectionBoxes();
    if (boxes.empty()) {
      appendLog(QStringLiteral("检测框信息：global_detection_boxes_lidar-后轴中心.json 中没有可打印的保留框。"));
      return;
    }
    const std::optional<std::size_t> picked = pickDetectionBoxAt(globalView_, boxes, position);
    if (!picked) {
      appendLog(QStringLiteral("检测框信息：本次点击未命中检测框线，请靠近白色框线点击。"));
      return;
    }
    const DetectionBox& box = boxes[*picked];
    const DetectionBoxInspection inspection = GlobalNoiseFilter(settings_.globalRefine)
        .inspectDetectionBox(manualEditor_->cloud(), *picked, boxes, currentSelectionRectangles());
    const QString verdict = inspection.wouldDelete
        ? QStringLiteral("满足删除条件")
        : QStringLiteral("不满足删除条件");
    appendLog(QStringLiteral(
        "检测框信息：label=%1，score=%2，阈值=%3，上 3/4 非白点=%4/%5，XYZ 外扩删除候选点=%6，状态=%7。")
        .arg(QString::fromStdString(box.category))
        .arg(static_cast<double>(box.score), 0, 'f', 3)
        .arg(static_cast<double>(inspection.scoreThreshold), 0, 'f', 3)
        .arg(inspection.upperNonWhitePoints)
        .arg(inspection.minimumPoints)
        .arg(inspection.expandedPointCount)
        .arg(verdict));
  } catch (const std::exception& exception) {
    appendLog(QStringLiteral("检测框信息打印失败：%1").arg(QString::fromUtf8(exception.what())));
  }
}

std::vector<SelectionRectangle> MainWindow::currentSelectionRectangles() const {
  std::vector<SelectionRectangle> selections;
  if (!globalView_) return selections;
  const std::vector<QRectF> rectangles = globalView_->selectionWorldRectangles();
  selections.reserve(rectangles.size());
  for (const QRectF& rectangle : rectangles)
    selections.push_back({rectangle.left(), rectangle.right(), rectangle.top(), rectangle.bottom()});
  return selections;
}


std::vector<SelectionPolygon> MainWindow::currentSelectionPolygons() const {
  if (!globalView_) return {};
  return toSelectionPolygons(globalView_->selectionWorldPolygons());
}

void MainWindow::updateGlobalEditControls() {
  const bool loaded = manualEditor_ && manualEditor_->loaded();
  const bool available = loaded && !running_ && !globalFilterRunning_;
  const bool pipelineAvailable = !running_ && !globalFilterRunning_;
  if (startButton_) startButton_->setEnabled(pipelineAvailable);
  for (QPushButton* button : {datasetRunButton_, inferenceRunButton_, refineRunButton_,
                              mergeRunButton_}) {
    if (button) button->setEnabled(pipelineAvailable);
  }
  if (globalFilterRunButton_) globalFilterRunButton_->setEnabled(!running_ && !globalFilterRunning_);
  if (manualUndoButton_) manualUndoButton_->setEnabled(available && manualEditor_->canUndo());
  if (manualRedoButton_) manualRedoButton_->setEnabled(available && manualEditor_->canRedo());
  if (globalSaveButton_) globalSaveButton_->setEnabled(available);
  if (saveDetectionBoxesWithGlobalButton_)
    saveDetectionBoxesWithGlobalButton_->setEnabled(available);
  if (projectionButton_) projectionButton_->setEnabled(!running_ && !globalFilterRunning_);
  if (boxInfoPrintButton_) boxInfoPrintButton_->setEnabled(!running_ && !globalFilterRunning_);
  if (manualConfirmButton_) manualConfirmButton_->setEnabled(
      available && projectionButton_ && projectionButton_->isChecked());
  if (globalView_) globalView_->setEnabled(!globalFilterRunning_);
}

void MainWindow::runGlobalNoiseFilters() {
  if (running_ || globalFilterRunning_ || !ensureGlobalEditorLoaded()) return;
  globalFilterRunning_ = true;
  manualStatusLabel_->setText(QStringLiteral("正在后台分析红/黄小簇、检测框与绿色浮点…"));
  updateGlobalEditControls();
  const PcdCloud* cloud = &manualEditor_->cloud();
  const GlobalRefineSettings settings = settings_.globalRefine;
  const RefineSettings frameRefineSettings = settings_.refine;
  const MergeSettings mergeSettings = settings_.merge;
  const std::vector<SelectionRectangle> protectedRegions = currentSelectionRectangles();
  const fs::path inferenceRoot = inferenceOutputEdit_->text().toStdString();
  const fs::path refineRoot = refineOutputEdit_->text().toStdString();
  const fs::path poseRoot = poseRootEdit_->text().isEmpty()
      ? fs::path(datasetOutputEdit_->text().toStdString())
      : fs::path(poseRootEdit_->text().toStdString());
  const fs::path registryPath = configuredGlobalDetectionRegistryPath();
  const fs::path calibrationRoot = configuredLidarImuCalibrationPath();
  const fs::path datasetRoot = datasetOutputEdit_->text().toStdString();
  globalFilterWatcher_->setFuture(QtConcurrent::run([cloud, settings, mergeSettings,
                                                      frameRefineSettings, protectedRegions,
                                                      inferenceRoot, refineRoot, poseRoot,
                                                      registryPath, calibrationRoot, datasetRoot] {
    GlobalFilterTaskResult result;
    result.detectionRegistryPath = registryPath;
    try {
      std::vector<DetectionBox> boxes;
      if (settings.boxFilterGroupEnabled || settings.yellowFilterGroupEnabled) {
        const bool hasRefinedDetections = detectionJsonFileCount(refineRoot) > 0U;
        const fs::path sourceRoot = hasRefinedDetections ? refineRoot : inferenceRoot;
        const GlobalDetectionSource originalSource = loadGlobalDetectionBoxes(
            sourceRoot, poseRoot, {}, datasetRoot, mergeSettings, false,
            hasRefinedDetections ? nullptr : &frameRefineSettings);
        const GlobalDetectionSource calibratedSource = loadGlobalDetectionBoxes(
            sourceRoot, poseRoot, calibrationRoot, datasetRoot, mergeSettings, true,
            hasRefinedDetections ? nullptr : &frameRefineSettings);
        bool created = false;
        const std::vector<GlobalDetectionBoxRecord> records = loadOrCreateGlobalDetectionRegistry(
            registryPath, originalSource, calibratedSource, &created);
        result.detectionRegistryCreated = created;
        boxes = keptDetectionBoxes(records, &result.registryIndicesForBoxes);
      }
      result.plan = GlobalNoiseFilter(settings).analyze(*cloud, protectedRegions, boxes);
    } catch (const std::exception& exception) {
      result.error = QString::fromUtf8(exception.what());
    }
    return result;
  }));
}

void MainWindow::saveGlobalEdits() {
  if (globalFilterRunning_ || !ensureGlobalEditorLoaded()) return;
  const bool includeBoxes = saveDetectionBoxesWithGlobalButton_ == nullptr ||
      saveDetectionBoxesWithGlobalButton_->isChecked();
  const GlobalPointCloudSaveMode saveMode =
      saveGlobalAsIntensityButton_ != nullptr &&
              saveGlobalAsIntensityButton_->isChecked()
          ? GlobalPointCloudSaveMode::Intensity
          : GlobalPointCloudSaveMode::Rgb;
  std::vector<DetectionBox> boxes;
  if (includeBoxes) {
    try {
      boxes = currentGlobalDetectionBoxes();
    } catch (const std::exception& exception) {
      QMessageBox::critical(this, QStringLiteral("全局精修保存失败"),
                            QStringLiteral("lidar-后轴中心 检测框读取失败：%1")
                                .arg(QString::fromUtf8(exception.what())));
      return;
    }
  }
  QString error;
  if (!manualEditor_->save(boxes, includeBoxes, saveMode, &error)) {
    QMessageBox::critical(this, QStringLiteral("全局精修保存失败"), error);
    return;
  }
  manualStatusLabel_->setText(QStringLiteral("全部全局精修操作已一次性保存。"));
  appendLog(QStringLiteral("全局精修结果已保存：%1；保存格式=%2；"
                           "检测框随点云保存=%3（%4 个保留框）")
                .arg(QString::fromStdString(manualEditor_->path().string()))
                .arg(saveMode == GlobalPointCloudSaveMode::Intensity
                         ? QStringLiteral("点云强度（label=1→0，其余→255）")
                         : QStringLiteral("RGB（原值）"))
                .arg(includeBoxes ? QStringLiteral("是") : QStringLiteral("否"))
                .arg(boxes.size()));
  updateGlobalEditControls();
}

void MainWindow::toggleMergeVisualization(bool enabled) {
  if (enabled) {
    if (inferenceVisualButton_->isChecked()) inferenceVisualButton_->setChecked(false);
    if (refineVisualButton_->isChecked()) refineVisualButton_->setChecked(false);
    visualizationStack_->setCurrentIndex(1);
    if (!running_) loadOfflineGlobalMap();
    appendLog(QStringLiteral("全局地图可视化已开启。"));
  } else {
    if (projectionButton_ && projectionButton_->isChecked()) projectionButton_->setChecked(false);
    globalView_->setPoints({});
    visualizationStack_->setCurrentIndex(0);
    setStandaloneFrameTitle(QStringLiteral("等待数据"));
    appendLog(QStringLiteral("全局地图可视化已关闭；窗口已清空。"));
  }
  emitVisualizationState();
}

void MainWindow::toggleProjectionMode(bool enabled) {
  if (!globalView_) return;
  if (enabled && !settings_.globalRefine.manualBoxGroupEnabled) {
    QMessageBox::information(this, QStringLiteral("框除功能已关闭"),
                             QStringLiteral("请先打开“全局框除”功能块开关。"));
    projectionButton_->setChecked(false);
    return;
  }
  if (enabled && running_) {
    QMessageBox::information(this, QStringLiteral("框除稍后可用"),
                             QStringLiteral("为避免与精修文件写入竞争，请等待当前处理结束后再进行人工框除。"));
    projectionButton_->setChecked(false);
    return;
  }
  if (!enabled) {
    globalView_->setProjectionSelectionEnabled(false);
    globalView_->clearSelectionRectangles();
    manualConfirmButton_->setEnabled(false);
    manualUndoButton_->setEnabled(manualEditor_ && manualEditor_->canUndo());
    manualRedoButton_->setEnabled(manualEditor_ && manualEditor_->canRedo());
    manualStatusLabel_->setText(QStringLiteral("已退出投影框除模式。"));
    updateFrameNavigation();
    updateGlobalEditControls();
    return;
  }
  if (!ensureGlobalEditorLoaded()) {
    projectionButton_->setChecked(false);
    return;
  }
  try {
    globalView_->clearSelectionRectangles();
    globalView_->setProjectionSelectionEnabled(true);
    manualConfirmButton_->setEnabled(true);
    manualUndoButton_->setEnabled(false);
    manualRedoButton_->setEnabled(false);
    visualizationStack_->setCurrentIndex(1);
    manualStatusLabel_->setText(QStringLiteral("投影已开启：左键拖出多个白色虚线框，右键平移，滚轮缩放。"));
  } catch (const std::exception& exception) {
    QMessageBox::critical(this, QStringLiteral("投影失败"), QString::fromUtf8(exception.what()));
    projectionButton_->setChecked(false);
  }
  updateFrameNavigation();
}

void MainWindow::showManualCloud() {
  if (!manualEditor_ || !manualEditor_->loaded()) return;
  std::vector<PreviewPoint> points = previewPoints(manualEditor_->cloud(), 0U);
  try {
    appendDetectionBoxPreviewLines(&points, currentGlobalDetectionBoxes());
  } catch (const std::exception& exception) {
    appendLog(QStringLiteral("全局检测框 JSON 显示失败：%1").arg(QString::fromUtf8(exception.what())));
  }
  globalView_->setPoints(points);
  updateGlobalEditControls();
}

void MainWindow::applyManualBoxes() {
  if (!manualEditor_ || !projectionButton_->isChecked()) {
    QMessageBox::information(this, QStringLiteral("尚未投影"), QStringLiteral("请先点击“投影”并绘制选择框。"));
    return;
  }
  const std::vector<SelectionPolygon> selections = currentSelectionPolygons();
  try {
    const ManualFlattenResult result = manualEditor_->apply(selections);
    globalView_->clearSelectionRectangles();
    showManualCloud();
    manualStatusLabel_->setText(QStringLiteral("内存框除完成：%1 点投影并改为 label=1；成功框 %2，失败框 %3；尚未保存。")
                                    .arg(result.flattenedPoints).arg(result.successfulRectangles).arg(result.failedRectangles));
    appendLog(QStringLiteral("人工框除已生成内存快照：处理 %1 点；点击全局精修顶部“保存”后写入磁盘。")
                  .arg(result.flattenedPoints));
  } catch (const std::exception& exception) {
    QMessageBox::critical(this, QStringLiteral("框除失败"), QString::fromUtf8(exception.what()));
  }
}

void MainWindow::undoManualEdit() {
  if (!manualEditor_ || !manualEditor_->undo()) return;
  showManualCloud();
  manualStatusLabel_->setText(QStringLiteral("已回退上一次全局精修操作；磁盘文件未改变。"));
}

void MainWindow::redoManualEdit() {
  if (!manualEditor_ || !manualEditor_->redo()) return;
  showManualCloud();
  manualStatusLabel_->setText(QStringLiteral("已恢复下一次全局精修操作；磁盘文件未改变。"));
}

void MainWindow::appendLog(const QString& message) {
  static const QTimeZone beijing("Asia/Shanghai");
  const QDateTime now = QDateTime::currentDateTimeUtc().toTimeZone(beijing);
  logView_->append(QStringLiteral("[%1] %2")
                       .arg(now.toString(QStringLiteral("yyyy-MM-dd HH:mm:ss")), message.toHtmlEscaped()));
}

void MainWindow::closeEvent(QCloseEvent* event) {
  if (globalFilterRunning_) {
    QMessageBox::information(
        this, QStringLiteral("全局精修仍在运行"),
        QStringLiteral("请等待当前内存分析完成后再退出，避免丢失本次操作结果。"));
    event->ignore();
    return;
  }
  if (running_) {
    const auto answer = QMessageBox::question(this, QStringLiteral("任务仍在运行"), QStringLiteral("确认取消任务并退出？"));
    if (answer != QMessageBox::Yes) { event->ignore(); return; }
    Q_EMIT cancelRequested();
  }
  if (manualEditor_ && manualEditor_->dirty()) {
    const auto answer = QMessageBox::warning(
        this, QStringLiteral("全局精修尚未保存"),
        QStringLiteral("当前全局地图包含未保存的内存操作。是否在退出前保存？"),
        QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel,
        QMessageBox::Save);
    if (answer == QMessageBox::Cancel) {
      event->ignore();
      return;
    }
    if (answer == QMessageBox::Save) {
      saveGlobalEdits();
      if (manualEditor_->dirty()) {
        event->ignore();
        return;
      }
    }
  }
  event->accept();
}

}  // namespace groundextractor
