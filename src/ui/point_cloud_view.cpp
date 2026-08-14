#include "groundextractor/ui/point_cloud_view.hpp"

#include <QMatrix4x4>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QWheelEvent>
#include <QDebug>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace groundextractor {

PointCloudView::PointCloudView(QWidget* parent) : QOpenGLWidget(parent) {
  setMinimumSize(360, 280);
  setFocusPolicy(Qt::StrongFocus);
}

PointCloudView::~PointCloudView() {
  if (context() != nullptr && context()->isValid()) {
    makeCurrent();
    if (vertexBuffer_.isCreated()) vertexBuffer_.destroy();
    if (selectionBuffer_.isCreated()) selectionBuffer_.destroy();
    if (vertexArray_.isCreated()) vertexArray_.destroy();
    doneCurrent();
  }
}

void PointCloudView::initializeGL() {
  initializeOpenGLFunctions();
  glEnable(GL_DEPTH_TEST);
  glEnable(GL_PROGRAM_POINT_SIZE);
  glClearColor(0.035F, 0.047F, 0.065F, 1.0F);
  program_.addShaderFromSourceCode(QOpenGLShader::Vertex, R"(
    #version 330 core
    layout(location = 0) in vec3 position;
    layout(location = 1) in vec3 color;
    uniform mat4 mvp;
    uniform float pointSize;
    out vec3 vertexColor;
    void main() {
      gl_Position = mvp * vec4(position, 1.0);
      gl_PointSize = pointSize;
      vertexColor = color;
    })");
  program_.addShaderFromSourceCode(QOpenGLShader::Fragment, R"(
    #version 330 core
    in vec3 vertexColor;
    uniform bool roundPoints;
    out vec4 fragmentColor;
    void main() {
      if (roundPoints) {
        vec2 delta = gl_PointCoord - vec2(0.5);
        if (dot(delta, delta) > 0.25) discard;
      }
      fragmentColor = vec4(vertexColor, 1.0);
    })");
  if (!program_.link()) {
    qWarning() << "OpenGL shader link failed:" << program_.log();
    return;
  }
  vertexArray_.create();
  vertexBuffer_.create();
  selectionBuffer_.create();
  initialized_ = true;
  upload();
}

void PointCloudView::resizeGL(int width, int height) { glViewport(0, 0, width, height); }

void PointCloudView::paintGL() {
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  if (!initialized_) return;
  QMatrix4x4 projection;
  QMatrix4x4 view;
  if (projectionSelectionEnabled_) {
    const float aspect = static_cast<float>(std::max(width(), 1)) / static_cast<float>(std::max(height(), 1));
    projection.ortho(-projectionHalfHeight_ * aspect, projectionHalfHeight_ * aspect,
                     -projectionHalfHeight_, projectionHalfHeight_, -10000.0F, 10000.0F);
    view.setToIdentity();
    view(0, 0) = projectionRight_.x();
    view(0, 1) = projectionRight_.y();
    view(0, 3) = -QVector2D::dotProduct(projectionCenter_, projectionRight_);
    view(1, 0) = projectionUp_.x();
    view(1, 1) = projectionUp_.y();
    view(1, 3) = -QVector2D::dotProduct(projectionCenter_, projectionUp_);
  } else {
    projection.perspective(45.0F, static_cast<float>(width()) / static_cast<float>(std::max(height(), 1)), 0.05F, 5000.0F);
    view.translate(pan_);
    view.translate(0.0F, 0.0F, -distance_);
    view.rotate(orientation_);
    view.translate(-center_);
  }
  program_.bind();
  program_.setUniformValue("mvp", projection * view);
  program_.setUniformValue("pointSize", static_cast<float>(pointSize_ * devicePixelRatioF()));
  vertexArray_.bind();
  if (!vertices_.empty()) {
    program_.setUniformValue("roundPoints", true);
    vertexBuffer_.bind();
    program_.enableAttributeArray(0);
    program_.enableAttributeArray(1);
    program_.setAttributeBuffer(0, GL_FLOAT, offsetof(Vertex, x), 3, sizeof(Vertex));
    program_.setAttributeBuffer(1, GL_FLOAT, offsetof(Vertex, red), 3, sizeof(Vertex));
    glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(vertices_.size()));
    vertexBuffer_.release();
  }
  if (projectionSelectionEnabled_ && !selectionVertices_.empty()) {
    program_.setUniformValue("roundPoints", false);
    selectionBuffer_.bind();
    program_.setAttributeBuffer(0, GL_FLOAT, offsetof(Vertex, x), 3, sizeof(Vertex));
    program_.setAttributeBuffer(1, GL_FLOAT, offsetof(Vertex, red), 3, sizeof(Vertex));
    // 高亮白色虚线框在高密度彩色点云上仍需清晰可辨。
    glLineWidth(4.0F * static_cast<float>(devicePixelRatioF()));
    glDisable(GL_DEPTH_TEST);
    glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(selectionVertices_.size()));
    glEnable(GL_DEPTH_TEST);
    selectionBuffer_.release();
  }
  program_.disableAttributeArray(0);
  program_.disableAttributeArray(1);
  vertexArray_.release();
  program_.release();
}

void PointCloudView::setPoints(const std::vector<PreviewPoint>& points, bool resetView) {
  vertices_.clear();
  vertices_.reserve(points.size());
  QVector3D minimum(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max());
  QVector3D maximum(-minimum.x(), -minimum.y(), -minimum.z());
  for (const PreviewPoint& point : points) {
    const QColor color(point.color);
    vertices_.push_back({point.position.x(), point.position.y(), point.position.z(),
                         static_cast<float>(color.redF()), static_cast<float>(color.greenF()),
                         static_cast<float>(color.blueF())});
    minimum.setX(std::min(minimum.x(), point.position.x())); maximum.setX(std::max(maximum.x(), point.position.x()));
    minimum.setY(std::min(minimum.y(), point.position.y())); maximum.setY(std::max(maximum.y(), point.position.y()));
    minimum.setZ(std::min(minimum.z(), point.position.z())); maximum.setZ(std::max(maximum.z(), point.position.z()));
  }
  if (!vertices_.empty()) {
    minimum_ = minimum;
    maximum_ = maximum;
    if (resetView || !hasView_) fitToCurrentPoints();
  } else {
    hasView_ = false;
  }
  upload();
  update();
}

void PointCloudView::fitToCurrentPoints() {
  if (vertices_.empty()) return;
  center_ = (minimum_ + maximum_) * 0.5F;
  distance_ = std::max(10.0F, (maximum_ - minimum_).length() * 1.2F);
  pan_ = {};
  hasView_ = true;
  if (projectionSelectionEnabled_) fitProjectionToPoints();
  Q_EMIT cameraStateChanged(orientation_, pan_, distance_, center_);
  update();
}

bool PointCloudView::recenterPivotFromViewportCenter(float pixelRadius) {
  if (projectionSelectionEnabled_ || vertices_.empty() || width() <= 1 || height() <= 1) return false;
  QMatrix4x4 projection;
  projection.perspective(45.0F, static_cast<float>(width()) / static_cast<float>(height()),
                         0.05F, 5000.0F);
  QMatrix4x4 view;
  view.translate(pan_);
  view.translate(0.0F, 0.0F, -distance_);
  view.rotate(orientation_);
  view.translate(-center_);
  const QMatrix4x4 mvp = projection * view;
  const float radiusSquared = pixelRadius * pixelRadius;
  float bestScreenDistance = radiusSquared;
  float bestDepth = std::numeric_limits<float>::infinity();
  QVector3D picked;
  bool found = false;
  for (const Vertex& vertex : vertices_) {
    const QVector4D clip = mvp * QVector4D(vertex.x, vertex.y, vertex.z, 1.0F);
    if (clip.w() <= 1e-6F) continue;
    const float inverseW = 1.0F / clip.w();
    const float ndcX = clip.x() * inverseW, ndcY = clip.y() * inverseW;
    const float depth = clip.z() * inverseW;
    if (depth < -1.0F || depth > 1.0F || std::abs(ndcX) > 1.0F || std::abs(ndcY) > 1.0F) continue;
    const float pixelX = (ndcX * 0.5F + 0.5F) * width();
    const float pixelY = (0.5F - ndcY * 0.5F) * height();
    const float dx = pixelX - width() * 0.5F, dy = pixelY - height() * 0.5F;
    const float screenDistance = dx * dx + dy * dy;
    if (screenDistance > radiusSquared) continue;
    if (!found || screenDistance < bestScreenDistance - 0.01F ||
        (std::abs(screenDistance - bestScreenDistance) <= 0.01F && depth < bestDepth)) {
      bestScreenDistance = screenDistance;
      bestDepth = depth;
      picked = QVector3D(vertex.x, vertex.y, vertex.z);
      found = true;
    }
  }
  if (!found) return false;
  // T(pan) * R * T(-pivot) 中切换 pivot 时补偿 R(new-old)，屏幕内容保持完全不动。
  pan_ += orientation_.rotatedVector(picked - center_);
  center_ = picked;
  Q_EMIT cameraStateChanged(orientation_, pan_, distance_, center_);
  update();
  return true;
}

void PointCloudView::upload() {
  if (!initialized_) return;
  makeCurrent();
  vertexBuffer_.bind();
  vertexBuffer_.allocate(vertices_.data(), static_cast<int>(vertices_.size() * sizeof(Vertex)));
  vertexBuffer_.release();
  selectionBuffer_.bind();
  selectionBuffer_.allocate(selectionVertices_.data(), static_cast<int>(selectionVertices_.size() * sizeof(Vertex)));
  selectionBuffer_.release();
  doneCurrent();
}

void PointCloudView::setPointSize(float pointSize) { pointSize_ = std::clamp(pointSize, 1.0F, 10.0F); update(); }

void PointCloudView::resetCamera() {
  orientation_ = QQuaternion::fromEulerAngles(55.0F, 0.0F, -35.0F);
  pan_ = {};
  Q_EMIT cameraStateChanged(orientation_, pan_, distance_, center_);
  update();
}

void PointCloudView::applyCameraState(QQuaternion orientation, QVector3D pan, float distance,
                                      QVector3D pivot) {
  if (projectionSelectionEnabled_) return;
  orientation_ = orientation.normalized();
  pan_ = pan;
  distance_ = std::clamp(distance, 1.0F, 5000.0F);
  center_ = pivot;
  hasView_ = true;
  update();
}

void PointCloudView::setProjectionSelectionEnabled(bool enabled) {
  if (projectionSelectionEnabled_ == enabled) return;
  if (projectionSelectionEnabled_ && !enabled) {
    center_.setX(projectionCenter_.x());
    center_.setY(projectionCenter_.y());
    pan_ = {};
    distance_ = std::clamp(
        projectionHalfHeight_ / std::tan(22.5F * static_cast<float>(M_PI) / 180.0F),
        1.0F, 5000.0F);
    hasView_ = true;
    Q_EMIT cameraStateChanged(orientation_, pan_, distance_, center_);
  }
  projectionSelectionEnabled_ = enabled;
  drawingSelection_ = false;
  projectionPanning_ = false;
  if (enabled) {
    const QVector3D viewportCenter = center_ + orientation_.conjugated().rotatedVector(
        QVector3D(-pan_.x(), -pan_.y(), 0.0F));
    const auto normalizeOrFallback = [](QVector2D vector, QVector2D fallback) {
      if (vector.lengthSquared() < 1e-8F) return fallback.normalized();
      return vector.normalized();
    };
    const QVector3D worldRight3 = orientation_.conjugated().rotatedVector(QVector3D(1.0F, 0.0F, 0.0F));
    const QVector3D worldUp3 = orientation_.conjugated().rotatedVector(QVector3D(0.0F, 1.0F, 0.0F));
    projectionRight_ = normalizeOrFallback(QVector2D(worldRight3.x(), worldRight3.y()), QVector2D(1.0F, 0.0F));
    projectionUp_ = QVector2D(-projectionRight_.y(), projectionRight_.x());
    const QVector2D projectedUp(worldUp3.x(), worldUp3.y());
    if (projectedUp.lengthSquared() > 1e-8F && QVector2D::dotProduct(projectionUp_, projectedUp) < 0.0F)
      projectionUp_ = -projectionUp_;
    // 从当前三维相机距离推导俯视范围，并使用切换前屏幕中心对应的世界 XY。
    // 投影平面沿用当前屏幕方向，避免进入投影时水平旋转到世界 XY 轴。
    projectionCenter_ = QVector2D(viewportCenter.x(), viewportCenter.y());
    projectionHalfHeight_ = std::clamp(distance_ * std::tan(22.5F * static_cast<float>(M_PI) / 180.0F),
                                       0.05F, 10000.0F);
  }
  setCursor(enabled ? Qt::CrossCursor : Qt::ArrowCursor);
  rebuildSelectionVertices();
  update();
}

void PointCloudView::fitProjectionToPoints() {
  if (vertices_.empty()) return;
  float minimumU = std::numeric_limits<float>::infinity();
  float maximumU = -std::numeric_limits<float>::infinity();
  float minimumV = std::numeric_limits<float>::infinity();
  float maximumV = -std::numeric_limits<float>::infinity();
  for (const Vertex& vertex : vertices_) {
    const QVector2D world(vertex.x, vertex.y);
    const float u = QVector2D::dotProduct(world, projectionRight_);
    const float v = QVector2D::dotProduct(world, projectionUp_);
    minimumU = std::min(minimumU, u); maximumU = std::max(maximumU, u);
    minimumV = std::min(minimumV, v); maximumV = std::max(maximumV, v);
  }
  const float centerU = (minimumU + maximumU) * 0.5F;
  const float centerV = (minimumV + maximumV) * 0.5F;
  projectionCenter_ = projectionRight_ * centerU + projectionUp_ * centerV;
  const float spanY = std::max(maximumV - minimumV, 1.0F);
  const float spanX = std::max(maximumU - minimumU, 1.0F);
  const float aspect = static_cast<float>(std::max(width(), 1)) / static_cast<float>(std::max(height(), 1));
  projectionHalfHeight_ = std::max(spanY * 0.55F, spanX * 0.55F / std::max(aspect, 0.1F));
}

QPointF PointCloudView::screenToProjection(const QPoint& screen) const {
  const float aspect = static_cast<float>(std::max(width(), 1)) / static_cast<float>(std::max(height(), 1));
  const float halfWidth = projectionHalfHeight_ * aspect;
  const float centerU = QVector2D::dotProduct(projectionCenter_, projectionRight_);
  const float centerV = QVector2D::dotProduct(projectionCenter_, projectionUp_);
  return {centerU + (static_cast<float>(screen.x()) / std::max(width(), 1) * 2.0F - 1.0F) * halfWidth,
          centerV + (1.0F - static_cast<float>(screen.y()) / std::max(height(), 1) * 2.0F) * projectionHalfHeight_};
}

QPointF PointCloudView::projectionToWorld(const QPointF& projection) const {
  const QVector2D world = projectionRight_ * static_cast<float>(projection.x()) +
                          projectionUp_ * static_cast<float>(projection.y());
  return {world.x(), world.y()};
}

std::optional<QPointF> PointCloudView::worldToScreen(const QVector3D& point) const {
  if (width() <= 1 || height() <= 1) return std::nullopt;
  QMatrix4x4 projection;
  QMatrix4x4 view;
  if (projectionSelectionEnabled_) {
    const float aspect = static_cast<float>(std::max(width(), 1)) / static_cast<float>(std::max(height(), 1));
    projection.ortho(-projectionHalfHeight_ * aspect, projectionHalfHeight_ * aspect,
                     -projectionHalfHeight_, projectionHalfHeight_, -10000.0F, 10000.0F);
    view.setToIdentity();
    view(0, 0) = projectionRight_.x();
    view(0, 1) = projectionRight_.y();
    view(0, 3) = -QVector2D::dotProduct(projectionCenter_, projectionRight_);
    view(1, 0) = projectionUp_.x();
    view(1, 1) = projectionUp_.y();
    view(1, 3) = -QVector2D::dotProduct(projectionCenter_, projectionUp_);
  } else {
    projection.perspective(45.0F, static_cast<float>(width()) / static_cast<float>(std::max(height(), 1)),
                           0.05F, 5000.0F);
    view.translate(pan_);
    view.translate(0.0F, 0.0F, -distance_);
    view.rotate(orientation_);
    view.translate(-center_);
  }
  const QVector4D clip = projection * view * QVector4D(point, 1.0F);
  if (std::abs(clip.w()) <= 1e-6F) return std::nullopt;
  const float inverseW = 1.0F / clip.w();
  const float ndcX = clip.x() * inverseW;
  const float ndcY = clip.y() * inverseW;
  const float ndcZ = clip.z() * inverseW;
  if (ndcZ < -1.2F || ndcZ > 1.2F) return std::nullopt;
  return QPointF((ndcX * 0.5F + 0.5F) * static_cast<float>(width()),
                 (0.5F - ndcY * 0.5F) * static_cast<float>(height()));
}

QVector3D PointCloudView::mapToTrackball(const QPoint& screen) const {
  // Shoemake 虚拟轨迹球：窗口短边映射为直径，球外位置归一到赤道。
  const float scale = static_cast<float>(std::max(1, std::min(width(), height())));
  QVector3D point((2.0F * screen.x() - width()) / scale,
                  (height() - 2.0F * screen.y()) / scale, 0.0F);
  const float radiusSquared = point.x() * point.x() + point.y() * point.y();
  if (radiusSquared <= 1.0F) {
    point.setZ(std::sqrt(1.0F - radiusSquared));
  } else {
    point.normalize();
  }
  return point;
}

void PointCloudView::clearSelectionRectangles() {
  selectionRectangles_.clear();
  drawingSelection_ = false;
  rebuildSelectionVertices();
  Q_EMIT selectionRectanglesChanged(0);
  update();
}

std::vector<std::array<QPointF, 4>> PointCloudView::selectionWorldPolygons() const {
  std::vector<std::array<QPointF, 4>> polygons;
  polygons.reserve(selectionRectangles_.size());
  for (const QRectF& rectangle : selectionRectangles_) {
    polygons.push_back({{projectionToWorld(rectangle.topLeft()),
                         projectionToWorld(rectangle.topRight()),
                         projectionToWorld(rectangle.bottomRight()),
                         projectionToWorld(rectangle.bottomLeft())}});
  }
  return polygons;
}

std::vector<QRectF> PointCloudView::selectionWorldRectangles() const {
  std::vector<QRectF> rectangles;
  const std::vector<std::array<QPointF, 4>> polygons = selectionWorldPolygons();
  rectangles.reserve(polygons.size());
  for (const auto& corners : polygons) {
    double minimumX = corners[0].x(), maximumX = corners[0].x();
    double minimumY = corners[0].y(), maximumY = corners[0].y();
    for (const QPointF& corner : corners) {
      minimumX = std::min(minimumX, corner.x()); maximumX = std::max(maximumX, corner.x());
      minimumY = std::min(minimumY, corner.y()); maximumY = std::max(maximumY, corner.y());
    }
    rectangles.emplace_back(QPointF(minimumX, minimumY), QPointF(maximumX, maximumY));
  }
  return rectangles;
}

void PointCloudView::rebuildSelectionVertices() {
  selectionVertices_.clear();
  std::vector<QRectF> rectangles = selectionRectangles_;
  if (drawingSelection_) rectangles.push_back(QRectF(selectionStartWorld_, selectionCurrentWorld_).normalized());
  const auto addDashedEdge = [&](QPointF startProjection, QPointF endProjection, float dashLength) {
    const QPointF start = projectionToWorld(startProjection);
    const QPointF end = projectionToWorld(endProjection);
    const float dx = static_cast<float>(end.x() - start.x());
    const float dy = static_cast<float>(end.y() - start.y());
    const float length = std::sqrt(dx * dx + dy * dy);
    if (length <= 1e-6F) return;
    const float ux = dx / length, uy = dy / length;
    const float gap = dashLength * 0.38F;
    for (float offset = 0.0F; offset < length; offset += dashLength + gap) {
      const float finish = std::min(offset + dashLength, length);
      selectionVertices_.push_back({static_cast<float>(start.x()) + ux * offset,
                                    static_cast<float>(start.y()) + uy * offset, 0.0F, 1.0F, 1.0F, 1.0F});
      selectionVertices_.push_back({static_cast<float>(start.x()) + ux * finish,
                                    static_cast<float>(start.y()) + uy * finish, 0.0F, 1.0F, 1.0F, 1.0F});
    }
  };
  for (const QRectF& rectangle : rectangles) {
    if (rectangle.width() <= 1e-4 || rectangle.height() <= 1e-4) continue;
    const float dash = std::max(0.1F, static_cast<float>(std::max(rectangle.width(), rectangle.height())) * 0.025F);
    addDashedEdge(rectangle.topLeft(), rectangle.topRight(), dash);
    addDashedEdge(rectangle.topRight(), rectangle.bottomRight(), dash);
    addDashedEdge(rectangle.bottomRight(), rectangle.bottomLeft(), dash);
    addDashedEdge(rectangle.bottomLeft(), rectangle.topLeft(), dash);
  }
  if (initialized_ && context() != nullptr && context()->isValid()) {
    makeCurrent();
    selectionBuffer_.bind();
    selectionBuffer_.allocate(selectionVertices_.data(), static_cast<int>(selectionVertices_.size() * sizeof(Vertex)));
    selectionBuffer_.release();
    doneCurrent();
  }
}

void PointCloudView::mousePressEvent(QMouseEvent* event) {
  lastMousePosition_ = event->pos();
  mousePressPosition_ = event->pos();
  if (!projectionSelectionEnabled_ && event->button() == Qt::LeftButton) {
    (void)recenterPivotFromViewportCenter();
    dragStartTrackball_ = mapToTrackball(event->pos());
    dragStartOrientation_ = orientation_;
  }
  if (!projectionSelectionEnabled_) return;
  if (event->button() == Qt::LeftButton) {
    drawingSelection_ = true;
    selectionStartScreen_ = event->pos();
    selectionStartWorld_ = screenToProjection(event->pos());
    selectionCurrentWorld_ = selectionStartWorld_;
    rebuildSelectionVertices();
    update();
  } else if (event->button() == Qt::RightButton || event->button() == Qt::MiddleButton) {
    projectionPanning_ = true;
    setCursor(Qt::ClosedHandCursor);
  }
}

void PointCloudView::mouseMoveEvent(QMouseEvent* event) {
  const QPoint delta = event->pos() - lastMousePosition_;
  lastMousePosition_ = event->pos();
  if (projectionSelectionEnabled_) {
    if (drawingSelection_ && (event->buttons() & Qt::LeftButton)) {
      selectionCurrentWorld_ = screenToProjection(event->pos());
      rebuildSelectionVertices();
      update();
    } else if (projectionPanning_ && (event->buttons() & (Qt::RightButton | Qt::MiddleButton))) {
      const float aspect = static_cast<float>(std::max(width(), 1)) / static_cast<float>(std::max(height(), 1));
      const float deltaU = -delta.x() * 2.0F * projectionHalfHeight_ * aspect / std::max(width(), 1);
      const float deltaV = delta.y() * 2.0F * projectionHalfHeight_ / std::max(height(), 1);
      projectionCenter_ += projectionRight_ * deltaU + projectionUp_ * deltaV;
      update();
    }
    return;
  }
  if (event->buttons() & Qt::LeftButton) {
    const QVector3D current = mapToTrackball(event->pos());
    const QVector3D axis = QVector3D::crossProduct(dragStartTrackball_, current);
    const float dot = std::clamp(QVector3D::dotProduct(dragStartTrackball_, current), -1.0F, 1.0F);
    if (axis.lengthSquared() > 1e-10F) {
      const float angle = std::acos(dot) * 180.0F / static_cast<float>(M_PI);
      orientation_ = (QQuaternion::fromAxisAndAngle(axis.normalized(), angle) *
                      dragStartOrientation_).normalized();
    }
  } else if (event->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
    // 平移速度按当前可视高度换算为世界尺度，远近视图的手感保持一致。
    const float worldPerPixel = 2.0F * distance_ * std::tan(22.5F * static_cast<float>(M_PI) / 180.0F) /
                                static_cast<float>(std::max(height(), 1));
    pan_ += QVector3D(delta.x() * worldPerPixel, -delta.y() * worldPerPixel, 0.0F);
  }
  if (event->buttons() & (Qt::LeftButton | Qt::RightButton | Qt::MiddleButton))
    Q_EMIT cameraStateChanged(orientation_, pan_, distance_, center_);
  update();
}

void PointCloudView::wheelEvent(QWheelEvent* event) {
  if (projectionSelectionEnabled_) {
    const QPointF before = projectionToWorld(screenToProjection(event->position().toPoint()));
    projectionHalfHeight_ = std::clamp(
        projectionHalfHeight_ * std::pow(0.999F, static_cast<float>(event->angleDelta().y())), 0.05F, 10000.0F);
    const QPointF after = projectionToWorld(screenToProjection(event->position().toPoint()));
    projectionCenter_ += QVector2D(static_cast<float>(before.x() - after.x()),
                                   static_cast<float>(before.y() - after.y()));
    update();
    event->accept();
    return;
  }
  distance_ *= std::pow(0.999F, static_cast<float>(event->angleDelta().y()));
  distance_ = std::clamp(distance_, 1.0F, 5000.0F);
  Q_EMIT cameraStateChanged(orientation_, pan_, distance_, center_);
  update();
}

void PointCloudView::mouseReleaseEvent(QMouseEvent* event) {
  if (!projectionSelectionEnabled_) {
    if (event->button() == Qt::LeftButton &&
        (event->pos() - mousePressPosition_).manhattanLength() <= 4) {
      Q_EMIT viewClicked(event->pos());
    }
    return;
  }
  if (event->button() == Qt::LeftButton && drawingSelection_) {
    selectionCurrentWorld_ = screenToProjection(event->pos());
    drawingSelection_ = false;
    const QRectF rectangle(selectionStartWorld_, selectionCurrentWorld_);
    const QRectF normalized = rectangle.normalized();
    if (normalized.width() > 1e-4 && normalized.height() > 1e-4) selectionRectangles_.push_back(normalized);
    rebuildSelectionVertices();
    Q_EMIT selectionRectanglesChanged(static_cast<int>(selectionRectangles_.size()));
    update();
  } else if (event->button() == Qt::RightButton || event->button() == Qt::MiddleButton) {
    projectionPanning_ = false;
    setCursor(Qt::CrossCursor);
  }
}

void PointCloudView::mouseDoubleClickEvent(QMouseEvent*) {
  if (projectionSelectionEnabled_) fitProjectionToPoints();
  else resetCamera();
  update();
}

}  // namespace groundextractor
