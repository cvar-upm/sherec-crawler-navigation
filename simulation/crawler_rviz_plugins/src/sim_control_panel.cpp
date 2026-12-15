// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_rviz_plugins/sim_control_panel.hpp"

#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QVBoxLayout>

#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace crawler_rviz_plugins
{

namespace
{
QSlider* makeSlider(int lo, int hi, int value)
{
  auto* s = new QSlider(Qt::Horizontal);
  s->setRange(lo, hi);
  s->setValue(value);
  return s;
}
}  // namespace

SimControlPanel::SimControlPanel(QWidget* parent) : rviz_common::Panel(parent)
{
  auto* layout = new QVBoxLayout(this);

  status_label_ = new QLabel("waiting for /sim/status ...");
  slip_label_ = new QLabel("-");
  slip_label_->setStyleSheet("font-weight: bold;");
  layout->addWidget(status_label_);
  layout->addWidget(slip_label_);

  // Run control.
  auto* run_row = new QHBoxLayout;
  pause_button_ = new QPushButton("Pause");
  auto* step_button = new QPushButton("Step 0.1 s");
  auto* reset_button = new QPushButton("Reset");
  auto* home_button = new QPushButton("Teleport home");
  run_row->addWidget(pause_button_);
  run_row->addWidget(step_button);
  run_row->addWidget(reset_button);
  run_row->addWidget(home_button);
  layout->addLayout(run_row);
  connect(pause_button_, &QPushButton::clicked, this, &SimControlPanel::togglePause);
  connect(step_button, &QPushButton::clicked, this, &SimControlPanel::step);
  connect(reset_button, &QPushButton::clicked, this, &SimControlPanel::reset);
  connect(home_button, &QPushButton::clicked, this, &SimControlPanel::teleportHome);

  // Hull plate orientation.
  auto* plate_box = new QGroupBox("Hull plate");
  auto* plate = new QGridLayout(plate_box);
  inclination_slider_ = makeSlider(0, 180, 90);
  heading_slider_ = makeSlider(-180, 180, 0);
  inclination_value_ = new QLabel("90 deg");
  heading_value_ = new QLabel("0 deg");
  plate->addWidget(new QLabel("inclination"), 0, 0);
  plate->addWidget(inclination_slider_, 0, 1);
  plate->addWidget(inclination_value_, 0, 2);
  plate->addWidget(new QLabel("heading"), 1, 0);
  plate->addWidget(heading_slider_, 1, 1);
  plate->addWidget(heading_value_, 1, 2);
  layout->addWidget(plate_box);
  connect(inclination_slider_, &QSlider::valueChanged, this,
          [this](int v) { inclination_value_->setText(QString("%1 deg").arg(v)); });
  connect(heading_slider_, &QSlider::valueChanged, this,
          [this](int v) { heading_value_->setText(QString("%1 deg").arg(v)); });
  connect(inclination_slider_, &QSlider::sliderReleased, this, &SimControlPanel::applySurface);
  connect(heading_slider_, &QSlider::sliderReleased, this, &SimControlPanel::applySurface);

  // Contact conditions.
  auto* contact_box = new QGroupBox("Contact (scale of nominal)");
  auto* contact = new QGridLayout(contact_box);
  mu_slider_ = makeSlider(0, 200, 100);
  adhesion_slider_ = makeSlider(0, 200, 100);
  mu_value_ = new QLabel("x1.00");
  adhesion_value_ = new QLabel("x1.00");
  contact->addWidget(new QLabel("friction"), 0, 0);
  contact->addWidget(mu_slider_, 0, 1);
  contact->addWidget(mu_value_, 0, 2);
  contact->addWidget(new QLabel("adhesion"), 1, 0);
  contact->addWidget(adhesion_slider_, 1, 1);
  contact->addWidget(adhesion_value_, 1, 2);
  layout->addWidget(contact_box);
  connect(mu_slider_, &QSlider::valueChanged, this,
          [this](int v) { mu_value_->setText(QString("x%1").arg(v / 100.0, 0, 'f', 2)); });
  connect(adhesion_slider_, &QSlider::valueChanged, this,
          [this](int v) { adhesion_value_->setText(QString("x%1").arg(v / 100.0, 0, 'f', 2)); });
  connect(mu_slider_, &QSlider::sliderReleased, this, &SimControlPanel::applyContact);
  connect(adhesion_slider_, &QSlider::sliderReleased, this, &SimControlPanel::applyContact);

  // Drive pad (press and hold).
  auto* drive_box = new QGroupBox("Drive (press and hold)");
  auto* drive = new QGridLayout(drive_box);
  speed_spin_ = new QDoubleSpinBox;
  speed_spin_->setRange(0.01, 0.4);
  speed_spin_->setSingleStep(0.05);
  speed_spin_->setValue(0.2);
  speed_spin_->setSuffix(" m/s");
  turn_spin_ = new QDoubleSpinBox;
  turn_spin_->setRange(0.05, 2.0);
  turn_spin_->setSingleStep(0.1);
  turn_spin_->setValue(0.5);
  turn_spin_->setSuffix(" rad/s");
  drive->addWidget(speed_spin_, 0, 0, 1, 2);
  drive->addWidget(turn_spin_, 0, 2, 1, 2);
  drive->addWidget(makeDriveButton("↺", 1.0, 1.0), 1, 0);
  drive->addWidget(makeDriveButton("▲", 1.0, 0.0), 1, 1);
  drive->addWidget(makeDriveButton("↻", 1.0, -1.0), 1, 2);
  drive->addWidget(makeDriveButton("◀", 0.0, 1.0), 2, 0);
  drive->addWidget(makeDriveButton("■", 0.0, 0.0), 2, 1);
  drive->addWidget(makeDriveButton("▶", 0.0, -1.0), 2, 2);
  drive->addWidget(makeDriveButton("▼", -1.0, 0.0), 3, 1);
  layout->addWidget(drive_box);
  layout->addStretch();

  drive_timer_ = new QTimer(this);
  connect(drive_timer_, &QTimer::timeout, this, &SimControlPanel::publishDrive);
}

void SimControlPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  cmd_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  status_sub_ = node_->create_subscription<crawler_sim_msgs::msg::SimStatus>(
      "/sim/status", 10, [this](const crawler_sim_msgs::msg::SimStatus& s) { onStatus(s); });
  slip_sub_ = node_->create_subscription<crawler_sim_msgs::msg::SlipState>(
      "/truth/slip", rclcpp::QoS(1), [this](const crawler_sim_msgs::msg::SlipState& s) { onSlip(s); });
  pause_client_ = node_->create_client<std_srvs::srv::SetBool>("/sim/pause");
  reset_client_ = node_->create_client<std_srvs::srv::Trigger>("/sim/reset");
  step_client_ = node_->create_client<crawler_sim_msgs::srv::Step>("/sim/step");
  teleport_client_ = node_->create_client<crawler_sim_msgs::srv::Teleport>("/sim/teleport");
  surface_client_ = node_->create_client<crawler_sim_msgs::srv::SetSurface>("/sim/set_surface");
  contact_client_ = node_->create_client<crawler_sim_msgs::srv::SetContact>("/sim/set_contact");
  drive_timer_->start(100);
}

QPushButton* SimControlPanel::makeDriveButton(const QString& text, double v_sign, double w_sign)
{
  auto* b = new QPushButton(text);
  b->setMinimumHeight(32);
  auto stop = [this]() {
    driving_ = false;
    publishTwist(0.0, 0.0);
  };
  if (v_sign == 0.0 && w_sign == 0.0) {
    connect(b, &QPushButton::clicked, this, stop);
  } else {
    connect(b, &QPushButton::pressed, this, [this, v_sign, w_sign]() {
      drive_v_ = v_sign * speed_spin_->value();
      drive_w_ = w_sign * turn_spin_->value();
      driving_ = true;
      publishDrive();
    });
    connect(b, &QPushButton::released, this, stop);
  }
  return b;
}

void SimControlPanel::publishDrive()
{
  // Only publish while a button is held, so an idle panel never overrides other command
  // sources (teleop_twist_keyboard, goal follower).
  if (driving_) {
    publishTwist(drive_v_, drive_w_);
  }
}

void SimControlPanel::publishTwist(double v, double w)
{
  if (!cmd_pub_) return;
  geometry_msgs::msg::Twist t;
  t.linear.x = v;
  t.angular.z = w;
  cmd_pub_->publish(t);
}

void SimControlPanel::togglePause()
{
  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = !paused_;
  pause_client_->async_send_request(req);
}

void SimControlPanel::step()
{
  auto req = std::make_shared<crawler_sim_msgs::srv::Step::Request>();
  req->duration = 0.1;
  step_client_->async_send_request(req);
}

void SimControlPanel::reset()
{
  reset_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  synced_ = false;
}

void SimControlPanel::teleportHome()
{
  auto req = std::make_shared<crawler_sim_msgs::srv::Teleport::Request>();
  req->x = 0.0;
  req->y = 0.0;
  req->yaw_deg = 90.0;
  teleport_client_->async_send_request(req);
}

void SimControlPanel::applySurface()
{
  auto req = std::make_shared<crawler_sim_msgs::srv::SetSurface::Request>();
  req->inclination_deg = inclination_slider_->value();
  req->heading_deg = heading_slider_->value();
  surface_client_->async_send_request(req);
}

void SimControlPanel::applyContact()
{
  auto req = std::make_shared<crawler_sim_msgs::srv::SetContact::Request>();
  req->mu_scale = mu_slider_->value() / 100.0;
  req->adhesion_scale = adhesion_slider_->value() / 100.0;
  contact_client_->async_send_request(req);
}

void SimControlPanel::onStatus(const crawler_sim_msgs::msg::SimStatus& s)
{
  paused_ = s.paused;
  pause_button_->setText(paused_ ? "Resume" : "Pause");
  status_label_->setText(QString("t = %1 s   RTF %2   %3   cmd: %4   CAN load %5 %")
                             .arg(s.sim_time, 0, 'f', 2)
                             .arg(s.real_time_factor, 0, 'f', 2)
                             .arg(paused_ ? "PAUSED" : "running")
                             .arg(QString::fromStdString(s.command_source))
                             .arg(100.0 * s.can_bus_load, 0, 'f', 1));
  // Take the simulator's values once (start-up / after reset) so sliders match it.
  if (!synced_ && !inclination_slider_->isSliderDown()) {
    synced_ = true;
    QSignalBlocker b1(inclination_slider_), b2(heading_slider_), b3(mu_slider_), b4(adhesion_slider_);
    inclination_slider_->setValue(static_cast<int>(std::lround(s.inclination_deg)));
    heading_slider_->setValue(static_cast<int>(std::lround(s.heading_deg)));
    mu_slider_->setValue(static_cast<int>(std::lround(100.0 * s.mu_scale)));
    adhesion_slider_->setValue(static_cast<int>(std::lround(100.0 * s.adhesion_scale)));
    inclination_value_->setText(QString("%1 deg").arg(inclination_slider_->value()));
    heading_value_->setText(QString("%1 deg").arg(heading_slider_->value()));
    mu_value_->setText(QString("x%1").arg(s.mu_scale, 0, 'f', 2));
    adhesion_value_->setText(QString("x%1").arg(s.adhesion_scale, 0, 'f', 2));
  }
}

void SimControlPanel::onSlip(const crawler_sim_msgs::msg::SlipState& s)
{
  QString text;
  if (s.detached) text += "DETACHED  ";
  if (s.sliding) text += "SLIDING  ";
  if (s.track_slip[0]) text += "LEFT TRACK SLIP  ";
  if (s.track_slip[1]) text += "RIGHT TRACK SLIP  ";
  if (s.lateral_slip) text += "SIDE SLIP  ";
  const bool ok = text.isEmpty();
  slip_label_->setText(ok ? QString("grip   (slip L %1 / R %2 m/s, N %3 N)")
                                .arg(s.slip_velocity[0], 0, 'f', 3)
                                .arg(s.slip_velocity[1], 0, 'f', 3)
                                .arg(s.normal_total, 0, 'f', 0)
                          : text);
  slip_label_->setStyleSheet(ok ? "font-weight: bold; color: #2a2;" : "font-weight: bold; color: #d22;");
}

}  // namespace crawler_rviz_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(crawler_rviz_plugins::SimControlPanel, rviz_common::Panel)
