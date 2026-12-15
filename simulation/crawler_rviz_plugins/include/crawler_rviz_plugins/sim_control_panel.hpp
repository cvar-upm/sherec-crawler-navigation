// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QDoubleSpinBox>
#include <QTimer>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "crawler_sim_msgs/msg/sim_status.hpp"
#include "crawler_sim_msgs/msg/slip_state.hpp"
#include "crawler_sim_msgs/srv/set_contact.hpp"
#include "crawler_sim_msgs/srv/set_surface.hpp"
#include "crawler_sim_msgs/srv/step.hpp"
#include "crawler_sim_msgs/srv/teleport.hpp"

namespace crawler_rviz_plugins
{

/// rviz panel to run the crawler simulator: pause / step / reset, tilt the hull plate,
/// change friction and magnetic adhesion, and drive the robot with a button pad.
class SimControlPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SimControlPanel(QWidget* parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void togglePause();
  void step();
  void reset();
  void teleportHome();
  void applySurface();
  void applyContact();
  void publishDrive();

private:
  QPushButton* makeDriveButton(const QString& text, double v_sign, double w_sign);
  void publishTwist(double v, double w);
  void onStatus(const crawler_sim_msgs::msg::SimStatus& s);
  void onSlip(const crawler_sim_msgs::msg::SlipState& s);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<crawler_sim_msgs::msg::SimStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<crawler_sim_msgs::msg::SlipState>::SharedPtr slip_sub_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr pause_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  rclcpp::Client<crawler_sim_msgs::srv::Step>::SharedPtr step_client_;
  rclcpp::Client<crawler_sim_msgs::srv::Teleport>::SharedPtr teleport_client_;
  rclcpp::Client<crawler_sim_msgs::srv::SetSurface>::SharedPtr surface_client_;
  rclcpp::Client<crawler_sim_msgs::srv::SetContact>::SharedPtr contact_client_;

  QLabel* status_label_;
  QLabel* slip_label_;
  QPushButton* pause_button_;
  QSlider* inclination_slider_;
  QSlider* heading_slider_;
  QSlider* mu_slider_;
  QSlider* adhesion_slider_;
  QLabel* inclination_value_;
  QLabel* heading_value_;
  QLabel* mu_value_;
  QLabel* adhesion_value_;
  QDoubleSpinBox* speed_spin_;
  QDoubleSpinBox* turn_spin_;
  QTimer* drive_timer_;

  bool paused_{false};
  bool synced_{false};
  double drive_v_{0.0};
  double drive_w_{0.0};
  bool driving_{false};
};

}  // namespace crawler_rviz_plugins
