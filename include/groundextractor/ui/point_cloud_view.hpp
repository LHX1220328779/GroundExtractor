#pragma once

#include "groundextractor/core/types.hpp"

#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPoint>
#include <QRectF>
#include <QQuaternion>
#include <QVector2D>

#include <array>
#include <optional>

namespace groundextractor {

class PointCloudView : public QOpenGLWidget, protected QOpenGLFunctions {
  Q_OBJECT

 public:
  explicit PointCloudView(QWidget* parent = nullptr);
  ~PointCloudView() override;

  // 更新几何默认保持当前相机；只有首次装载或显式 resetView 时才自动适配。
  void setPoints(const std::vector<PreviewPoint>& points, bool resetView = false);
  void setPointSize(float pointSize);
  void resetCamera();
  void fitToCurrentPoints();
  // 以视口中心像素为准拾取当前可见点，并在不改变画面的前提下更新旋转球心。
  [[nodiscard]] bool recenterPivotFromViewportCenter(float pixelRadius = 12.0F);
  [[nodiscard]] std::size_t pointCount() const noexcept { return vertices_.size(); }
  [[nodiscard]] float yawDegrees() const noexcept { return orientation_.toEulerAngles().z(); }
  [[nodiscard]] QQuaternion cameraOrientation() const noexcept { return orientation_; }
  [[nodiscard]] QVector3D cameraPan() const noexcept { return pan_; }
  [[nodiscard]] float cameraDistance() const noexcept { return distance_; }
  [[nodiscard]] QVector3D cameraPivot() const noexcept { return center_; }
  [[nodiscard]] QVector2D projectionCenter() const noexcept { return projectionCenter_; }
  [[nodiscard]] float projectionHalfHeight() const noexcept { return projectionHalfHeight_; }
  [[nodiscard]] std::vector<QRectF> selectionWorldRectangles() const;
  [[nodiscard]] std::vector<std::array<QPointF, 4>> selectionWorldPolygons() const;
  [[nodiscard]] std::optional<QPointF> worldToScreen(const QVector3D& point) const;
  void setProjectionSelectionEnabled(bool enabled);
  [[nodiscard]] bool projectionSelectionEnabled() const noexcept { return projectionSelectionEnabled_; }
  void clearSelectionRectangles();
  [[nodiscard]] const std::vector<QRectF>& selectionRectangles() const noexcept { return selectionRectangles_; }

 Q_SIGNALS:
  void selectionRectanglesChanged(int count);
  void viewClicked(QPoint position);
  void cameraStateChanged(QQuaternion orientation, QVector3D pan, float distance,
                          QVector3D pivot);

 public Q_SLOTS:
  void applyCameraState(QQuaternion orientation, QVector3D pan, float distance,
                        QVector3D pivot);

 protected:
  void initializeGL() override;
  void resizeGL(int width, int height) override;
  void paintGL() override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;

 private:
  struct Vertex { float x, y, z, red, green, blue; };
  void upload();
  void rebuildSelectionVertices();
  [[nodiscard]] QPointF screenToProjection(const QPoint& screen) const;
  [[nodiscard]] QPointF projectionToWorld(const QPointF& projection) const;
  [[nodiscard]] QVector3D mapToTrackball(const QPoint& screen) const;
  void fitProjectionToPoints();

  std::vector<Vertex> vertices_;
  QOpenGLBuffer vertexBuffer_{QOpenGLBuffer::VertexBuffer};
  QOpenGLBuffer selectionBuffer_{QOpenGLBuffer::VertexBuffer};
  QOpenGLVertexArrayObject vertexArray_;
  QOpenGLShaderProgram program_;
  QVector3D center_;
  QPoint lastMousePosition_;
  QPoint mousePressPosition_;
  // 四元数相机不受欧拉角俯仰限制，可连续翻转并保持完整 360° 观察能力。
  QQuaternion orientation_{QQuaternion::fromEulerAngles(55.0F, 0.0F, -35.0F)};
  QQuaternion dragStartOrientation_;
  QVector3D dragStartTrackball_;
  float distance_{80.0F};
  float pointSize_{1.5F};
  QVector3D pan_;
  bool initialized_{false};
  bool hasView_{false};
  QVector3D minimum_;
  QVector3D maximum_;
  bool projectionSelectionEnabled_{false};
  bool drawingSelection_{false};
  bool projectionPanning_{false};
  QPoint selectionStartScreen_;
  QPointF selectionStartWorld_;
  QPointF selectionCurrentWorld_;
  QVector2D projectionCenter_;
  QVector2D projectionRight_{1.0F, 0.0F};
  QVector2D projectionUp_{0.0F, 1.0F};
  float projectionHalfHeight_{40.0F};
  std::vector<QRectF> selectionRectangles_;
  std::vector<Vertex> selectionVertices_;
};

}  // namespace groundextractor
