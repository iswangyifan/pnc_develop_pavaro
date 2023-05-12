/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "simulation_panel.h"

#include <QButtonGroup>
#include <QLabel>
#include <QLineEdit>
#include <QRadioButton>
#include <QVBoxLayout>

#include "rviz_common/interaction/selection_manager.hpp"
#include "rviz_common/properties/property_tree_widget.hpp"
#include "rviz_common/visualization_manager.hpp"
#include "tf2/utils.h"

namespace deepway {
namespace simulator {

SimulationPanel::SimulationPanel(QWidget *parent) : rviz_common::Panel(parent) {
  auto layout = new QVBoxLayout();
  layout->setContentsMargins(0, 0, 0, 0);

  // auto text = new QLabel("This is a demo");
  // auto lineEdit = new QLineEdit();
  // auto radio = new QRadioButton();

  //   layout->addWidget(text);
  //   layout->addWidget(lineEdit);
  //   layout->addWidget(radio);

  //   setLayout(layout);

  QGridLayout *grid = new QGridLayout();

  // 0
  // grid->addWidget(new QLabel("test 1"), 0, 0);

  // // 1
  // auto add_or_modify_ = new QButtonGroup;
  // auto button_add_ = new QRadioButton;
  // button_add_->setText("Add");
  // connect(button_add_, SIGNAL(clicked()), this, SLOT(clickToAdd()));
  // auto button_modify_ = new QRadioButton;
  // button_modify_->setText("Modify");
  // connect(button_modify_, SIGNAL(clicked()), this, SLOT(clickToModify()));
  // add_or_modify_->addButton(button_add_);
  // add_or_modify_->addButton(button_modify_);
  // QVBoxLayout *vlayout_add_or_modify = new QVBoxLayout();
  // vlayout_add_or_modify->addWidget(button_add_);
  // vlayout_add_or_modify->addWidget(button_modify_);
  // grid->addLayout(vlayout_add_or_modify, 0, 1);

  // 0
  grid->addWidget(new QLabel("id:"), 0, 0);
  text_id_ = new QLineEdit();
  text_id_->setText(DEFALUT_OBJECT_ID);
  grid->addWidget(text_id_, 0, 1);
  grid->addWidget(new QLabel("v:"), 0, 2);
  text_v_ = new QLineEdit();
  text_v_->setText("0.0");
  grid->addWidget(text_v_, 0, 3);
  grid->addWidget(new QLabel("type:"), 0, 4);
  box_label_ = new QComboBox();
  connect(box_label_, SIGNAL(currentTextChanged(QString)), this,
          SLOT(SetDefalutParam(QString)));
  grid->addWidget(box_label_, 0, 5);

  // 1
  grid->addWidget(new QLabel("life_time:"), 1, 0);
  text_life_time_ = new QLineEdit();
  text_life_time_->setText("60.0");
  grid->addWidget(text_life_time_, 1, 1);
  grid->addWidget(new QLabel("start_time:"), 1, 2);
  text_start_time_ = new QLineEdit();
  text_start_time_->setText("0.0");
  grid->addWidget(text_start_time_, 1, 3);
  grid->addWidget(new QLabel("path_type:"), 1, 4);
  box_path_label_ = new QComboBox();
  grid->addWidget(box_path_label_, 1, 5);

  // 2
  grid->addWidget(new QLabel("length:"), 2, 0);
  text_length_ = new QLineEdit();
  grid->addWidget(text_length_, 2, 1);
  grid->addWidget(new QLabel("width:"), 2, 2);
  text_width_ = new QLineEdit();
  grid->addWidget(text_width_, 2, 3);
  grid->addWidget(new QLabel("height:"), 2, 4);
  text_height_ = new QLineEdit();
  grid->addWidget(text_height_, 2, 5);

  // 3
  grid->addWidget(new QLabel("x:"), 3, 0);
  text_x_ = new QLineEdit();
  text_x_->setText("0.0");
  grid->addWidget(text_x_, 3, 1);
  grid->addWidget(new QLabel("y:"), 3, 2);
  text_y_ = new QLineEdit();
  text_y_->setText("0.0");
  grid->addWidget(text_y_, 3, 3);
  grid->addWidget(new QLabel("heading:"), 3, 4);
  text_heading_ = new QLineEdit();
  text_heading_->setText("0.0");
  grid->addWidget(text_heading_, 3, 5);

  // 4
  add_object_ = new QPushButton();
  add_object_->setText("ADD");
  connect(add_object_, SIGNAL(clicked()), this, SLOT(ClickAddButton()));
  grid->addWidget(add_object_, 4, 0);

  grid->addWidget(new QLabel("object_list:"), 4, 1);
  box_object_list_ = new QComboBox();
  grid->addWidget(box_object_list_, 4, 2);

  delete_object_ = new QPushButton();
  delete_object_->setText("DEL");
  connect(delete_object_, SIGNAL(clicked()), this, SLOT(ClickDelButton()));
  grid->addWidget(delete_object_, 4, 3);

  // 5
  grid->addWidget(new QLabel("des_x:"), 5, 0);
  text_destination_x_ = new QLineEdit();
  text_destination_x_->setText("0.0");
  grid->addWidget(text_destination_x_, 5, 1);
  grid->addWidget(new QLabel("des_y:"), 5, 2);
  text_destination_y_ = new QLineEdit();
  text_destination_y_->setText("0.0");
  grid->addWidget(text_destination_y_, 5, 3);
  start_simulation_ = new QPushButton();
  start_simulation_->setText("START");
  connect(start_simulation_, SIGNAL(clicked()), this,
          SLOT(ClickStartSimulationButton()));
  grid->addWidget(start_simulation_, 5, 5);

  // 6
  checkbox_xy_chart_ = new QCheckBox;
  checkbox_xy_chart_->setText("xy_chart");
  connect(checkbox_xy_chart_, SIGNAL(clicked()), this,
          SLOT(ClickCheckBoxXYChart()));
  grid->addWidget(checkbox_xy_chart_, 6, 0);

  checkbox_ttheta_chart_ = new QCheckBox;
  checkbox_ttheta_chart_->setText("ttheta_chart");
  connect(checkbox_ttheta_chart_, SIGNAL(clicked()), this,
          SLOT(ClickCheckBoxTThetaChart()));
  grid->addWidget(checkbox_ttheta_chart_, 6, 1);

  setLayout(grid);

  box_label_->addItem(QString(DEFALUT_CAR_LABEL));
  box_label_->addItem(QString(DEFALUT_TRUCK_LABEL));
  box_label_->addItem(QString(DEFALUT_PEOPLE_LABEL));
  box_label_->addItem(QString(DEFALUT_BICYCLE_LABEL));
  box_label_->addItem(QString(DEFALUT_STATIC_LABEL));
  SetDefalutParam(QString(DEFALUT_CAR_LABEL));

  box_path_label_->addItem("line");   // 0
  box_path_label_->addItem("lane");   // 1
  box_path_label_->addItem("curve");  // 2
}

void SimulationPanel::onInitialize() {
  //  tree_widget_->setModel(getDisplayContext()->getSelectionManager()->getPropertyModel());
  node_ = rviz_common::Panel::getDisplayContext()
              ->getRosNodeAbstraction()
              .lock()
              ->get_raw_node();
  goal_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 1,
      std::bind(&SimulationPanel::GoalPoseCallback, this,
                std::placeholders::_1));

  pose_grabber_sub_ =
      node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/pose_grabber", 1,
          std::bind(&SimulationPanel::PoseGrabberCallback, this,
                    std::placeholders::_1));

  command_pub_ =
      node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "/rviz_deepway_panel/command", 1);

  object_preview_pub_ =
      node_->create_publisher<visualization_msgs::msg::MarkerArray>(
          "/rviz_deepway_panel/object_preview", 1);
}

void SimulationPanel::SetDefalutParam(const QString &label) {
  if (label == "car") {
    text_length_->setText(DEFALUT_CAR_LENGTH);
    text_width_->setText(DEFALUT_CAR_WIDTH);
    text_height_->setText(DEFALUT_CAR_HEIGHT);
    text_v_->setText(DEFALUT_CAR_SPEED);
  } else if (label == "truck") {
    text_length_->setText(DEFALUT_TRUCK_LENGTH);
    text_width_->setText(DEFALUT_TRUCK_WIDTH);
    text_height_->setText(DEFALUT_TRUCK_HEIGHT);
    text_v_->setText(DEFALUT_TRUCK_SPEED);
  } else if (label == "people") {
    text_length_->setText(DEFALUT_PEOPLE_LENGTH);
    text_width_->setText(DEFALUT_PEOPLE_WIDTH);
    text_height_->setText(DEFALUT_PEOPLE_HEIGHT);
    text_v_->setText(DEFALUT_PEOPLE_SPEED);
  } else if (label == "bicycle") {
    text_length_->setText(DEFALUT_BICYCLE_LENGTH);
    text_width_->setText(DEFALUT_BICYCLE_WIDTH);
    text_height_->setText(DEFALUT_BICYCLE_HEIGHT);
    text_v_->setText(DEFALUT_BICYCLE_SPEED);
  } else if (label == "static") {
    text_length_->setText(DEFALUT_STATIC_LENGTH);
    text_width_->setText(DEFALUT_STATIC_WIDTH);
    text_height_->setText(DEFALUT_STATIC_HEIGHT);
    text_v_->setText(DEFALUT_STATIC_SPEED);
  }
  // auto set id
  int id = QString(DEFALUT_OBJECT_ID).toInt();
  for (int i = 0; i < 10000; i++) {
    if (objects_.find(id) == objects_.end()) {
      break;
    }
    id++;
  }
  text_id_->setText(std::to_string(id).c_str());
}

void SimulationPanel::ClickCheckBoxXYChart() {
  geometry_msgs::msg::PoseWithCovarianceStamped psd_obj_cmd;
  psd_obj_cmd.header.frame_id = "chart_x_y";
  if (checkbox_xy_chart_->isChecked()) {
    psd_obj_cmd.pose.covariance[0] = 1;
  } else {
    psd_obj_cmd.pose.covariance[0] = -1;
  }
  command_pub_->publish(psd_obj_cmd);
}

void SimulationPanel::ClickCheckBoxTThetaChart() {
  geometry_msgs::msg::PoseWithCovarianceStamped psd_obj_cmd;
  psd_obj_cmd.header.frame_id = "chart_t_theta";
  if (checkbox_ttheta_chart_->isChecked()) {
    psd_obj_cmd.pose.covariance[0] = 1;
  } else {
    psd_obj_cmd.pose.covariance[0] = -1;
  }
  command_pub_->publish(psd_obj_cmd);
}

void SimulationPanel::ClickAddButton() {
  geometry_msgs::msg::PoseWithCovarianceStamped psd;
  psd.header.frame_id = "add_object";
  psd.pose.pose.position.x = text_x_->text().toDouble();
  psd.pose.pose.position.y = text_y_->text().toDouble();

  tf2::Quaternion temp_qua;
  temp_qua.setRPY(0.0, 0.0, text_heading_->text().toDouble());
  psd.pose.pose.orientation.x = temp_qua.x();
  psd.pose.pose.orientation.y = temp_qua.y();
  psd.pose.pose.orientation.z = temp_qua.z();
  psd.pose.pose.orientation.w = temp_qua.w();

  psd.pose.covariance[0] = text_id_->text().toInt();             // id
  psd.pose.covariance[1] = text_v_->text().toDouble();           // v
  psd.pose.covariance[2] = text_life_time_->text().toDouble();   // life_time
  psd.pose.covariance[3] = text_start_time_->text().toDouble();  // start_time
  psd.pose.covariance[4] = text_length_->text().toDouble();      // length
  psd.pose.covariance[5] = text_width_->text().toDouble();       // width
  psd.pose.covariance[6] = text_height_->text().toDouble();      // height
  psd.pose.covariance[7] = box_path_label_->currentIndex();      // path_type
  psd.pose.covariance[8] = box_label_->currentIndex();           // object_type

  // check if vaild
  if (objects_.find(psd.pose.covariance[0]) != objects_.end() ||
      psd.pose.covariance[1] < 0.0 || psd.pose.covariance[2] < 0.0 ||
      psd.pose.covariance[3] < 0.0 || psd.pose.covariance[4] < 0.001 ||
      psd.pose.covariance[5] < 0.001 || psd.pose.covariance[6] < 0.001) {
    QMessageBox::information(this, "", "add object error !");
    return;
  }
  objects_[psd.pose.covariance[0]] = psd;
  box_object_list_->addItem(text_id_->text());

  // publish object preview
  PublishObjectPreview(true);

  // publish add command
  command_pub_->publish(psd);
}

void SimulationPanel::ClickDelButton() {
  int del_index = box_object_list_->currentText().toInt();
  if (objects_.find(del_index) != objects_.end()) {
    // publish del command
    auto object = objects_[del_index];
    object.header.frame_id = "delete_object";
    command_pub_->publish(object);

    objects_.erase(del_index);
    box_object_list_->removeItem(box_object_list_->currentIndex());

    // publish object preview
    PublishObjectPreview(true);
  }
}

void SimulationPanel::ClickStartSimulationButton() {
  if (start_simulation_->text().toStdString() == "START") {
    start_simulation_->setText("STOP");
    text_id_->setEnabled(false);
    box_label_->setEnabled(false);
    box_path_label_->setEnabled(false);
    text_length_->setEnabled(false);
    text_width_->setEnabled(false);
    text_height_->setEnabled(false);
    text_v_->setEnabled(false);
    text_life_time_->setEnabled(false);
    text_start_time_->setEnabled(false);
    text_x_->setEnabled(false);
    text_y_->setEnabled(false);
    text_heading_->setEnabled(false);
    add_object_->setEnabled(false);
    delete_object_->setEnabled(false);
    box_object_list_->setEnabled(false);
    text_destination_x_->setEnabled(false);
    text_destination_y_->setEnabled(false);

    // publish obj cmd
    geometry_msgs::msg::PoseWithCovarianceStamped psd_obj_cmd;
    psd_obj_cmd.header.frame_id = "start_simulation";
    command_pub_->publish(psd_obj_cmd);

    // publish object preview
    PublishObjectPreview(false);
  } else {
    start_simulation_->setText("START");
    text_id_->setEnabled(true);
    box_label_->setEnabled(true);
    box_path_label_->setEnabled(true);
    text_length_->setEnabled(true);
    text_width_->setEnabled(true);
    text_height_->setEnabled(true);
    text_v_->setEnabled(true);
    text_life_time_->setEnabled(true);
    text_start_time_->setEnabled(true);
    text_x_->setEnabled(true);
    text_y_->setEnabled(true);
    text_heading_->setEnabled(true);
    add_object_->setEnabled(true);
    delete_object_->setEnabled(true);
    box_object_list_->setEnabled(true);
    text_destination_x_->setEnabled(true);
    text_destination_y_->setEnabled(true);

    // publish obj cmd
    geometry_msgs::msg::PoseWithCovarianceStamped psd_obj_cmd;
    psd_obj_cmd.header.frame_id = "stop_simulation";
    command_pub_->publish(psd_obj_cmd);

    // publish object preview
    PublishObjectPreview(true);
  }

  // TODO
  // publish start command
}

void SimulationPanel::GoalPoseCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  if (start_simulation_->text().toStdString() == "STOP") return;
  text_x_->setText(std::to_string(msg->pose.position.x).c_str());
  text_y_->setText(std::to_string(msg->pose.position.y).c_str());
  double heading = tf2::getYaw(msg->pose.orientation);
  text_heading_->setText(std::to_string(heading).c_str());
}

void SimulationPanel::PoseGrabberCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  if (start_simulation_->text().toStdString() == "STOP") return;
  text_destination_x_->setText(std::to_string(msg->pose.position.x).c_str());
  text_destination_y_->setText(std::to_string(msg->pose.position.y).c_str());
}

void SimulationPanel::PublishObjectPreview(bool flag) {
  visualization_msgs::msg::MarkerArray marker_array;
  // clear old marker
  visualization_msgs::msg::Marker delete_marker;
  delete_marker.action = 3;
  marker_array.markers.push_back(std::move(delete_marker));
  object_preview_pub_->publish(marker_array);

  if (flag) {
    marker_array.markers.clear();
    // object_box
    for (const auto &obj : objects_) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "map";
      marker.ns = "object_model";
      if (marker_array.markers.empty()) {
        marker.id = 0;
      } else {
        marker.id = marker_array.markers.back().id + 1;
      }
      marker.type = 1;
      marker.action = 0;
      marker.scale.x = obj.second.pose.covariance[4];
      marker.scale.y = obj.second.pose.covariance[5];
      marker.scale.z = obj.second.pose.covariance[6];
      marker.color.b = 0.0;
      marker.color.g = 0.0;
      marker.color.r = 1.0;
      marker.color.a = 0.5;
      marker.pose = obj.second.pose.pose;
      marker_array.markers.push_back(std::move(marker));
    }
    // object_info
    for (const auto &obj : objects_) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "map";
      marker.ns = "object_info";
      if (marker_array.markers.empty()) {
        marker.id = 0;
      } else {
        marker.id = marker_array.markers.back().id + 1;
      }

      marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.scale.z = 0.6;
      marker.color.r = 1.0;
      marker.color.g = 1.0;
      marker.color.b = 1.0;
      marker.color.a = 1.0;
      marker.pose.position.x = obj.second.pose.pose.position.x;
      marker.pose.position.y = obj.second.pose.pose.position.y;
      marker.pose.position.z = 0;
      std::stringstream ss;
      ss << "id:" << std::to_string((int)obj.second.pose.covariance[0]);
      ss << " type:";
      if ((int)obj.second.pose.covariance[8] == 0) {
        ss << "car";
      } else if ((int)obj.second.pose.covariance[8] == 1) {
        ss << "truck";
      } else if ((int)obj.second.pose.covariance[8] == 2) {
        ss << "people";
      } else if ((int)obj.second.pose.covariance[8] == 3) {
        ss << "bicycle";
      } else if ((int)obj.second.pose.covariance[8] == 4) {
        ss << "static";
      } else {
        // TODO
      }
      marker.text = ss.str();
      marker_array.markers.push_back(std::move(marker));
    }
  }
  object_preview_pub_->publish(marker_array);
}

}  // namespace simulator
}  // namespace deepway

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(deepway::simulator::SimulationPanel, rviz_common::Panel)
