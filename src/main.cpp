#include "groundextractor/ui/main_window.hpp"

#include <QApplication>
#include <QFontDatabase>
#include <QSurfaceFormat>
#include <QMessageBox>

#include <xcb/xcb.h>

#include <cstdlib>
#include <cstring>
#include <exception>
#include <iostream>

namespace {

bool displayIsAvailable() {
  const char* platform = std::getenv("QT_QPA_PLATFORM");
  if (platform != nullptr && std::strcmp(platform, "xcb") != 0) return true;

  int screen = 0;
  xcb_connection_t* connection = xcb_connect(nullptr, &screen);
  const bool available = connection != nullptr && xcb_connection_has_error(connection) == 0;
  if (connection != nullptr) xcb_disconnect(connection);
  if (available) return true;

  const char* display = std::getenv("DISPLAY");
  std::cerr
      << "GroundExtractor 启动失败：当前用户无法连接图形显示 "
      << (display == nullptr || *display == '\0' ? "（DISPLAY 未设置）" : display) << "。\n"
      << "请在已登录桌面的普通用户终端运行 ./bin/groundextractor。\n"
      << "若必须以 root 运行，请先由桌面用户执行：xhost +SI:localuser:root，"
         "并保留 DISPLAY/XAUTHORITY。\n"
      << "无桌面或 SSH 环境请使用 X11 转发；批处理请改用 ./bin/groundextractor_cli。\n";
  return false;
}

}  // namespace

int main(int argc, char* argv[]) {
  // Qt 的 xcb 插件在连接显示失败时会直接 abort，异常处理无法接住。先做同样
  // 的连接探测，给出可执行的诊断并正常退出。
  if (!displayIsAvailable()) return 2;

  QCoreApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
  QCoreApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
  QSurfaceFormat format;
  format.setVersion(3, 3);
  format.setProfile(QSurfaceFormat::CoreProfile);
  format.setDepthBufferSize(24);
  format.setSamples(4);
  QSurfaceFormat::setDefaultFormat(format);

  QApplication application(argc, argv);
  application.setApplicationName(QStringLiteral("GroundExtractor"));
  application.setOrganizationName(QStringLiteral("Perception Engineering"));
  const QStringList preferredFonts{QStringLiteral("Noto Sans CJK SC"),
                                   QStringLiteral("Source Han Sans SC"),
                                   QStringLiteral("Microsoft YaHei"),
                                   QStringLiteral("WenQuanYi Micro Hei"),
                                   QStringLiteral("DejaVu Sans")};
  const QStringList installed = QFontDatabase().families();
  for (const QString& font : preferredFonts) {
    if (installed.contains(font)) { application.setFont(QFont(font, 10)); break; }
  }
  try {
    groundextractor::MainWindow window;
    window.show();
    return application.exec();
  } catch (const std::exception& exception) {
    QMessageBox::critical(nullptr, QStringLiteral("GroundExtractor 启动失败"),
                          QString::fromUtf8(exception.what()));
    return 1;
  }
}
