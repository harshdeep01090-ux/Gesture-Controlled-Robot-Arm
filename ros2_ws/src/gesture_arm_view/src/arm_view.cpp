// RViz, but it closes at once instead of asking whether to save the view.
#include <memory>
#include <string>
#include <vector>

#include <QApplication>
#include <QEvent>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/ros_integration/ros_client_abstraction.hpp"
#include "rviz_common/visualization_frame.hpp"
#include "rviz_common/visualizer_app.hpp"

class CloseWithoutAsking : public QObject
{
public:
  bool eventFilter(QObject * object, QEvent * event) override
  {
    if (event->type() == QEvent::Close) {
      if (auto * window = qobject_cast<rviz_common::VisualizationFrame *>(object)) {
        window->setWindowModified(false);  // RViz only asks if this is set
      }
    }
    return false;
  }
};

int main(int argc, char ** argv)
{
  // Qt must not see the ROS options
  auto words = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char *> plain;
  for (auto & word : words) {plain.push_back(word.data());}
  int count = static_cast<int>(plain.size());
  plain.push_back(nullptr);
  QApplication app(count, plain.data());
  CloseWithoutAsking filter;
  app.installEventFilter(&filter);
  rviz_common::VisualizerApp rviz(
    std::make_unique<rviz_common::ros_integration::RosClientAbstraction>());
  rviz.setApp(&app);
  return rviz.init(argc, argv) ? app.exec() : 1;
}
