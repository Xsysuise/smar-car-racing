// Native RViz with an export of the Ogre viewport only. No desktop screenshots.
#include <QApplication>
#include <QBuffer>
#include <QCloseEvent>
#include <QDockWidget>
#include <QImage>
#include <QLabel>
#include <QStatusBar>
#include <QTimer>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <OgreCamera.h>
#include <OgreRenderWindow.h>
#include <GL/gl.h>
#include <OgreRenderTargetListener.h>
#include <functional>
#include <ros/ros.h>
#include <rviz/display_group.h>
#include <rviz/render_panel.h>
#include <rviz/view_manager.h>
#include <rviz/view_controller.h>
#include <rviz/visualization_frame.h>
#include <rviz/visualization_manager.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/String.h>
#include <tf2_ros/buffer.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <OgreTextureManager.h>
#include <OgreHardwarePixelBuffer.h>
#include <OgreRenderTexture.h>
#include <OgreViewport.h>
#include <GL/glx.h>

class Capture : public Ogre::RenderTargetListener {
 public:
  std::function<void()> copy;
  void postRenderTargetUpdate(const Ogre::RenderTargetEvent&) override { copy(); }
};

class RaceWindow : public rviz::VisualizationFrame {
 public:
  // Keep the shared render surface alive if the desktop window is dismissed.
  void closeEvent(QCloseEvent* event) override {
    event->ignore();
    hide();
    setAttribute(Qt::WA_DontShowOnScreen, true);
    show();
  }
};

int main(int argc, char** argv) {
  FILE* output = fdopen(dup(STDOUT_FILENO), "wb");
  dup2(STDERR_FILENO, STDOUT_FILENO);
  ros::init(argc, argv, "race_rviz", ros::init_options::AnonymousName);
  ros::NodeHandle node;
  QApplication app(argc, argv);
  RaceWindow window;
  window.setSplashPath("");
  window.initialize("/renderer/cockpit.rviz");
  window.setWindowTitle("Scorpio  |  RViz   -   SLAM   /   Local tools only[*]");
  if (!qEnvironmentVariableIsSet("RACE_WINDOW")) {
    window.setAttribute(Qt::WA_DontShowOnScreen, true);
    window.resize(1450, 810);
  }
  auto* label = new QLabel("Connecting to ROS mirror");
  window.statusBar()->addPermanentWidget(label, 1);
  auto* manager = window.getManager();
  auto* panel = manager->getRenderPanel();
  // With no saved Qt state, RViz can dock the wide Time controls on the
  // left, squeezing the map down to a strip. Give each panel its own area.
  for (auto* dock : window.findChildren<QDockWidget*>()) {
    if (dock->windowTitle() == "Time") {
      window.addDockWidget(Qt::BottomDockWidgetArea, dock);
      dock->setMaximumHeight(85);
    } else if (dock->windowTitle() == "Displays") {
      window.addDockWidget(Qt::LeftDockWidgetArea, dock);
      dock->setMaximumWidth(330);
    }
  }
  panel->setMinimumSize(620, 360);
  window.show();
  auto* views = manager->getViewManager();
  auto* group = manager->getRootDisplayGroup();
  auto buffer = manager->getTF2BufferPtr();
  bool centerOnce = true, map = true, local = false;
  QJsonObject localization;
  auto fitMap = [&](const QJsonObject& data) {
    auto extent = data["extent"].toArray();
    auto* v = views->getCurrent();
    if (extent.size() != 4 || !v || v->getClassId() != "rviz/TopDownOrtho") return;
    const double scale = .9 * std::min(panel->width() / extent[2].toDouble(),
                                       std::min(double(panel->height()), panel->width() * .45) /
                                           extent[3].toDouble());
    v->subProp("Scale")->setValue(std::clamp(scale, 1., 550.));
    v->subProp("Angle")->setValue(0.);
    v->subProp("X")->setValue(extent[0].toDouble());
    v->subProp("Y")->setValue(extent[1].toDouble());
    centerOnce = false;
  };
  auto mapState = node.subscribe<std_msgs::String>(
      "/race/localization", 2, [&](const std_msgs::String::ConstPtr& msg) {
        auto update = QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        if (update["attempt"] != localization["attempt"] ||
            update["id"] != localization["id"]) {
          local = update["mode"].toString() != "live";
          manager->setFixedFrame(local ? "local_map" : (map ? "map" : "odom"));
          for (int i = 0; i < group->numDisplays(); ++i) {
            auto* d = group->getDisplayAt(i);
            if (d->getClassId() == "rviz/LaserScan") d->reset();
          }
          centerOnce = true;
          auto* v = views->getCurrent();
          if (local && v && v->getClassId() == "rviz/TopDownOrtho") {
            v->subProp("Angle")->setValue(0.0);
            v->subProp("Scale")->setValue(update["mode"].toString() == "race" ? 58.0 : 82.0);
          }
        }
        if (update["id"] != localization["id"] && local) fitMap(update);
        localization = update;
      });
  std::string gpu;
  ros::WallTime next;
  double stamp = 0, heard = 0;
  int beams = 0;
  auto clock = []() { return ros::WallTime::now().toSec(); };
  auto age = [&]() {
    return heard ? std::max(clock() - heard, ros::Time::now().toSec() - stamp) : -1.;
  };
  auto scan = node.subscribe<sensor_msgs::LaserScan>(
      "/scan", 1, [&](const sensor_msgs::LaserScan::ConstPtr& msg) {
        stamp = msg->header.stamp.toSec();
        heard = clock();
        beams = std::count_if(msg->ranges.begin(), msg->ranges.end(), [&](float r) {
          return std::isfinite(r) && r >= msg->range_min && r <= msg->range_max;
        });
      });
  auto model = node.subscribe<std_msgs::String>(
      "/race/model", 1, [&](const std_msgs::String::ConstPtr&) {
        for (int i = 0; i < group->numDisplays(); ++i) {
          auto* robot = group->getDisplayAt(i);
          if (robot->getClassId() == "rviz/RobotModel" && robot->isEnabled()) {
            robot->setEnabled(false);
            robot->setEnabled(true);
          }
        }
      });
  // Heartbeats come only from visible web clients. The desktop can
  // continue rendering on the GPU with no export to system memory.
  ros::SteadyTime exportUntil;
  auto exporting = [&]() { return ros::SteadyTime::now() < exportUntil; };
  auto commands = node.subscribe<std_msgs::String>(
      "/race/view", 10, [&](const std_msgs::String::ConstPtr& msg) {
        std::istringstream in(msg->data);
        std::string action;
        double a = 0, b = 0;
        in >> action;
        if (action == "watch") {
          exportUntil = ros::SteadyTime::now() + ros::WallDuration(1.25);
          return;
        }
        in >> a >> b;
        if (action == "fit") {
          fitMap(localization);
          return;
        }
        if (action == "home") {
          views->setCurrentViewControllerType("rviz/TopDownOrtho");
          centerOnce = true;
        }
        auto* v = views->getCurrent();
        if (!v || v->getClassId() != "rviz/TopDownOrtho") return;
        auto* scale = v->subProp("Scale");
        double s = scale->getValue().toDouble();
        if (action == "home") {
          scale->setValue(82.0);
          v->subProp("Angle")->setValue(0.0);
        } else if (action == "zoom") {
          scale->setValue(std::clamp(s * a, 10., 550.));
        } else if (action == "pan" && s > 0) {
          centerOnce = false;
          const double angle = v->subProp("Angle")->getValue().toDouble();
          auto* x = v->subProp("X");
          auto* y = v->subProp("Y");
          double dx = -a * panel->width() / s, dy = b * panel->height() / s;
          x->setValue(x->getValue().toDouble() + dx * cos(angle) - dy * sin(angle));
          y->setValue(y->getValue().toDouble() + dx * sin(angle) + dy * cos(angle));
        }
        manager->queueRender();
      });
  QTimer timer;
  QObject::connect(&timer, &QTimer::timeout, [&]() {
    if (!ros::ok()) {
      app.quit();
      return;
    }
    ros::spinOnce();
    const bool has_map = buffer->canTransform("map", "base_footprint", ros::Time(0));
    const bool has_odom = buffer->canTransform("odom", "base_footprint", ros::Time(0));
    if (!local && has_map != map && (has_map || has_odom)) {
      map = has_map;
      manager->setFixedFrame(map ? "map" : "odom");
      centerOnce = true;
    }
    auto* v = views->getCurrent();
    if (centerOnce && v && v->getClassId() == "rviz/TopDownOrtho" &&
        (local ? localization["pose"].isArray() : has_map || has_odom)) {
      if (local) {
        auto p = localization["pose"].toArray();
        v->subProp("X")->setValue(p[0].toDouble());
        v->subProp("Y")->setValue(p[1].toDouble());
        centerOnce = false;
      } else
        try {
          const auto pose =
              buffer->lookupTransform(map ? "map" : "odom", "base_footprint", ros::Time(0));
          v->subProp("X")->setValue(pose.transform.translation.x);
          v->subProp("Y")->setValue(pose.transform.translation.y);
          centerOnce = false;
        } catch (const tf2::TransformException&) {
        }
    }
    const double lag = age();
    label->setText(QString("  %1  |  %2  |  %3  |  Local localization / Goal preview")
                       .arg(QString::fromStdString(gpu).section('/', 0, 0))
                       .arg(manager->getFixedFrame())
                       .arg(!heard ? "Waiting for scan"
                                   : QString("%1  %2 s")
                                         .arg(lag > 2 ? "Scan stalled" : "Scan age")
                                         .arg(lag, 0, 'f', 2)));
    if (exporting()) manager->queueRender();
  });
  timer.start(80);
  auto copyImage = [&](Ogre::RenderTarget* target, Ogre::RenderTarget::FrameBuffer buffer) {
    const int w = target->getWidth(), h = target->getHeight();
    QImage image(w, h, QImage::Format_RGBA8888);
    image.fill(Qt::black);
    Ogre::PixelBox pixels(w, h, 1, Ogre::PF_BYTE_RGBA, image.bits());
    target->copyContentsToMemory(pixels, buffer);
    if (w > 1680) image = image.scaledToWidth(1680, Qt::FastTransformation);
    QByteArray jpg;
    QBuffer stream(&jpg);
    stream.open(QIODevice::WriteOnly);
    image.save(&stream, "JPEG", 91);
    QJsonObject info = localization;
    auto* v = views->getCurrent();
    if (v && v->getClassId() == "rviz/TopDownOrtho") {
      // Ground-plane basis of this exact JPEG, including desktop rotation.
      auto* camera = target->getViewport(0)->getCamera();
      QJsonArray basis;
      for (auto uv : {std::pair<float, float>{0, 0}, {1, 0}, {0, 1}}) {
        auto ray = camera->getCameraToViewportRay(uv.first, uv.second);
        auto hit = ray.intersects(Ogre::Plane(Ogre::Vector3::UNIT_Z, 0));
        if (!hit.first) break;
        auto p = ray.getPoint(hit.second);
        basis.append(p.x);
        basis.append(p.y);
      }
      if (basis.size() == 6) info["basis"] = basis;
    }
    auto meta = QJsonDocument(info).toJson(QJsonDocument::Compact);
    fprintf(output, "%d %d %d %.4f %s|%s\n", jpg.size(), int(map || local), beams, age(),
            gpu.c_str(), meta.constData());
    fwrite(jpg.constData(), 1, jpg.size(), output);
    fflush(output);
  };

  auto hidden = [&]() {
    return window.testAttribute(Qt::WA_DontShowOnScreen) || window.isMinimized();
  };
  Capture capture;
  capture.copy = [&]() {
    if (ros::WallTime::now() < next) return;
    next = ros::WallTime::now() + ros::WallDuration(.105);
    if (gpu.empty()) {
      auto* renderer = glGetString(GL_RENDERER);
      if (!renderer) {
        app.exit(42);
        return;
      }
      gpu = reinterpret_cast<const char*>(renderer);
      fprintf(stderr, "RViz GL_RENDERER: %s\n", gpu.c_str());
      if (gpu.find("NVIDIA") == std::string::npos) {
        app.exit(42);
        return;
      }
    }
    if (!exporting() || hidden()) return;
    auto* target = panel->getRenderWindow();
    auto* dpy = glXGetCurrentDisplay();
    auto drawable = glXGetCurrentDrawable();
    if (!dpy || !drawable) return;
    unsigned width = 0, height = 0;
    glXQueryDrawable(dpy, drawable, GLX_WIDTH, &width);
    glXQueryDrawable(dpy, drawable, GLX_HEIGHT, &height);
    if (width != target->getWidth() || height != target->getHeight() || width < 32 ||
        height < 32)
      return;
    copyImage(target, Ogre::RenderTarget::FB_BACK);
  };
  // An unmapped GLX window may have a tiny backing store. Render the same
  // RViz camera to a GPU texture while the desktop window is not visible.
  Ogre::TexturePtr texture;
  QTimer offscreen;
  QObject::connect(&offscreen, &QTimer::timeout, [&]() {
    if (!exporting() || !hidden() || gpu.empty()) return;
    auto* view = panel->getRenderWindow()->getViewport(0);
    if (!view || !view->getCamera()) return;
    if (texture.isNull()) {
      texture = Ogre::TextureManager::getSingleton().createManual(
          "RaceView", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME,
          Ogre::TEX_TYPE_2D, panel->width(), panel->height(), 0, Ogre::PF_BYTE_RGBA,
          Ogre::TU_RENDERTARGET);
      auto* surface = texture->getBuffer()->getRenderTarget();
      surface->setAutoUpdated(false);
      surface->addViewport(view->getCamera());
    }
    auto* surface = texture->getBuffer()->getRenderTarget();
    auto* viewport = surface->getViewport(0);
    viewport->setCamera(view->getCamera());
    viewport->setBackgroundColour(view->getBackgroundColour());
    viewport->setVisibilityMask(view->getVisibilityMask());
    surface->update();
    copyImage(surface, Ogre::RenderTarget::FB_AUTO);
  });
  offscreen.start(125);
  panel->getRenderWindow()->addListener(&capture);
  int code = app.exec();
  panel->getRenderWindow()->removeListener(&capture);
  return code;
}
