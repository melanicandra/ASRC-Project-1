// Short-lived notification over RViz's render viewport; no extra dock or window.
#include <algorithm>
#include <chrono>
#include <memory>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QMetaObject>
#include <QPointer>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/view_manager.hpp>
#include <std_msgs/msg/string.hpp>

namespace simulation
{
class CaptureNotification : public rviz_common::Display
{
public:
  ~CaptureNotification() override { subscription_.reset(); delete label_.data(); }
  void onInitialize() override
  {
    viewport_ = context_->getViewManager()->getRenderPanel();
    label_ = new QLabel(viewport_);
    label_->setObjectName("capture_saved_toast");
    label_->setAttribute(Qt::WA_NativeWindow);
    label_->setAttribute(Qt::WA_TransparentForMouseEvents);
    label_->setTextFormat(Qt::PlainText);
    label_->setMargin(15);
    label_->hide();
  }
  void onEnable() override
  {
    auto node = context_->getRosNodeAbstraction().lock();
    if (!node) {return;}
    // Volatile subscription intentionally ignores old transient-local events.
    subscription_ = node->get_raw_node()->create_subscription<std_msgs::msg::String>(
      "/camera/captures", rclcpp::QoS(10),
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        const auto object = QJsonDocument::fromJson(QByteArray::fromStdString(message->data)).object();
        const QString color = object.value("color").toString();
        if (object.value("event").toString() != "box_captured" ||
          (color != "blue" && color != "green") || object.value("image").toString().isEmpty())
        {return;}
        const QString title = color == "blue" ? "Foto kotak biru tersimpan" : "Foto kotak hijau tersimpan";
        const QString accent = color == "blue" ? "#5eb8ff" : "#72d49a";
        if (!label_) {return;}
        QMetaObject::invokeMethod(label_, [this, title, accent]() {
            if (!isEnabled() || !label_) {return;}
            label_->setStyleSheet("QLabel {background: #17232e; color: #f4f7fb; border: 1px solid #354654;"
              "border-left: 4px solid " + accent + "; border-radius: 8px; font: 14px 'Sans Serif';}");
            label_->setText(title + "\nJPG berhasil disimpan");
            label_->adjustSize();
            expires_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(3500);
            position(); label_->show(); label_->raise();
            RCLCPP_INFO(rclcpp::get_logger("capture_notification"), "%s", title.toStdString().c_str());
          }, Qt::QueuedConnection);
      });
  }
  void onDisable() override { subscription_.reset(); if (label_) {label_->hide();} }
  void update(float, float) override
  {
    if (!label_ || !label_->isVisible()) {return;}
    if (std::chrono::steady_clock::now() >= expires_) {label_->hide();} else {position();}
  }
private:
  void position()
  {
    if (viewport_ && label_) {
      label_->move(std::max(12, viewport_->width() - label_->width() - 20), 20);
    }
  }
  QPointer<QWidget> viewport_;
  QPointer<QLabel> label_;
  std::chrono::steady_clock::time_point expires_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};
}  // namespace simulation
PLUGINLIB_EXPORT_CLASS(simulation::CaptureNotification, rviz_common::Display)
