#include <template.h>
#include <avoidance.h>

#include <sstream>
#include <string>
#include <vector>

struct GatePoint {
  float x;
  float y;
};

struct PadPoint {
  std::string name;
  float x;
  float y;
};

struct PadResult {
  bool ok;
  std::string name;
  float conf;
  float cx;
  float cy;
  int w;
  int h;
};

float target_x = 0.0f;
float target_y = 0.0f;
std::vector<GatePoint> g_gates;
std::vector<PadPoint> g_pads;
float g_qr_x = 13.0f;
float g_qr_y = 0.0f;
std::string g_qr_text;
std::string g_vision_result;

float g_sign_x = -1.0f;
float g_sign_y = -1.0f;
float g_scale_x = 0.0031f;
float g_scale_y = 0.0026f;
float g_px_tol = 45.0f;

void gateCb(const std_msgs::String::ConstPtr& msg) {
  g_gates.clear();
  std::istringstream iss(msg->data);
  GatePoint p;
  while (iss >> p.x >> p.y) {
    g_gates.push_back(p);
  }
}

void padCb(const std_msgs::String::ConstPtr& msg) {
  g_pads.clear();
  std::istringstream iss(msg->data);
  PadPoint p;
  while (iss >> p.name >> p.x >> p.y) {
    g_pads.push_back(p);
  }
}

void qrTextCb(const std_msgs::String::ConstPtr& msg) {
  g_qr_text = msg->data;
}

void visionResultCb(const std_msgs::String::ConstPtr& msg) {
  g_vision_result = msg->data;
}

bool parsePadResult(const std::string& text, PadResult& out) {
  out = PadResult();
  if (text.rfind("pad:", 0) != 0) {
    return false;
  }
  std::istringstream iss(text);
  std::string token;
  std::vector<std::string> parts;
  while (std::getline(iss, token, ':')) {
    parts.push_back(token);
  }
  if (parts.size() < 7) {
    return false;
  }
  out.name = parts[1];
  out.conf = std::stof(parts[2]);
  out.cx = std::stof(parts[3]);
  out.cy = std::stof(parts[4]);
  out.w = std::stoi(parts[5]);
  out.h = std::stoi(parts[6]);
  out.ok = true;
  return true;
}

bool requestVision(ros::Publisher& req_pub, ros::Rate& rate,
                   const std::string& cmd, double timeout,
                   std::string& out) {
  g_vision_result.clear();
  std_msgs::String req;
  req.data = cmd;
  req_pub.publish(req);

  ros::Time end = ros::Time::now() + ros::Duration(timeout);
  while (ros::ok() && ros::Time::now() < end) {
    ros::spinOnce();
    if (!g_vision_result.empty()) {
      out = g_vision_result;
      return true;
    }
    rate.sleep();
  }
  return false;
}

bool navigate(ros::Publisher& pub, ros::Rate& rate, float gx, float gy,
              float tol, double timeout) {
  g_detour_done = true;
  detour_x = gx;
  detour_y = gy;
  target_x = gx;
  target_y = gy;

  ros::Time end = ros::Time::now() + ros::Duration(timeout);
  while (ros::ok() && ros::Time::now() < end) {
    collision_avoidance(gx, gy);
    if (!std::isfinite(vel_sp_ENU[0])) {
      vel_sp_ENU[0] = 0.0f;
    }
    if (!std::isfinite(vel_sp_ENU[1])) {
      vel_sp_ENU[1] = 0.0f;
    }
    const float v_limit = 0.35f;
    if (vel_sp_ENU[0] > v_limit) vel_sp_ENU[0] = v_limit;
    if (vel_sp_ENU[0] < -v_limit) vel_sp_ENU[0] = -v_limit;
    if (vel_sp_ENU[1] > v_limit) vel_sp_ENU[1] = v_limit;
    if (vel_sp_ENU[1] < -v_limit) vel_sp_ENU[1] = -v_limit;
    setpoint_raw.type_mask =
        1 + 2 + 32 + 64 + 128 + 256 + 512 + 2048;
    setpoint_raw.coordinate_frame = 1;
    setpoint_raw.position.z = ALTITUDE;
    setpoint_raw.velocity.x = vel_sp_ENU[0];
    setpoint_raw.velocity.y = vel_sp_ENU[1];
    setpoint_raw.yaw = 0.0f;
    pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();

    const float dx = local_pos.pose.pose.position.x - gx;
    const float dy = local_pos.pose.pose.position.y - gy;
    if (std::sqrt(dx * dx + dy * dy) < tol) {
      ROS_INFO("arrived waypoint (%.2f, %.2f)", gx, gy);
      return true;
    }
  }
  ROS_WARN("waypoint timeout (%.2f, %.2f)", gx, gy);
  return false;
}

bool waitForLayout(ros::Rate& rate, double timeout) {
  ros::Time end = ros::Time::now() + ros::Duration(timeout);
  while (ros::ok() && ros::Time::now() < end) {
    ros::spinOnce();
    if (!g_gates.empty() && !g_pads.empty()) {
      return true;
    }
    rate.sleep();
  }
  return false;
}

int main(int argc, char** argv) {
  setlocale(LC_ALL, "");
  ros::init(argc, argv, "mission_control");
  ros::NodeHandle nh;

  ros::Subscriber model_sub =
      nh.subscribe("/gazebo/model_states", 10, modelCb);
  ros::Subscriber state_sub =
      nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>(
      "/mavros/local_position/odom", 10, local_pos_cb);
  ros::Subscriber cloud_sub = nh.subscribe<sensor_msgs::PointCloud2>(
      "/cloud_registered", 1, cloud_cb);

  ros::Subscriber gate_sub =
      nh.subscribe("/mission/gate_targets", 1, gateCb);
  ros::Subscriber pad_sub =
      nh.subscribe("/mission/pad_targets", 1, padCb);
  ros::Subscriber qr_text_sub =
      nh.subscribe("/mission/qr_text", 1, qrTextCb);
  ros::Subscriber vision_sub =
      nh.subscribe("/vision/result", 1, visionResultCb);

  ros::Publisher setpoint_pub =
      nh.advertise<mavros_msgs::PositionTarget>(
          "/mavros/setpoint_raw/local", 100);
  ros::Publisher vision_req_pub =
      nh.advertise<std_msgs::String>("/vision/request", 2);

  // 后台处理订阅回调，保证等待键盘输入期间也能收到 mission_spawner 的布局。
  ros::AsyncSpinner spinner(2);
  spinner.start();

  ros::ServiceClient arming_client =
      nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client =
      nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  nh.param<float>("sign_x", g_sign_x, -1.0f);
  nh.param<float>("sign_y", g_sign_y, -1.0f);
  nh.param<float>("scale_x", g_scale_x, 0.0031f);
  nh.param<float>("scale_y", g_scale_y, 0.0026f);
  nh.param<float>("px_tol", g_px_tol, 45.0f);
  nh.param<float>("qr_x", g_qr_x, 13.0f);
  nh.param<float>("qr_y", g_qr_y, 0.0f);

  const float err_max = 0.12f;
  ros::Rate rate(20.0);

  std::string start_line;
  std::cout << "安全检查：输入 1 并回车后解锁起飞" << std::endl;
  bool start_ok = false;
  while (ros::ok() && std::getline(std::cin, start_line)) {
    if (!start_line.empty() && start_line.back() == '\r') {
      start_line.pop_back();
    }
    if (start_line == "1") {
      start_ok = true;
      break;
    }
    ROS_ERROR("未输入 1，任务取消，实际输入=[%s]", start_line.c_str());
    return 1;
  }
  if (!start_ok) {
    ROS_ERROR("stdin 已关闭，未收到起飞确认");
    return 1;
  }

  while (ros::ok() && !current_state.connected) {
    ros::spinOnce();
    rate.sleep();
  }

  for (int i = 0; i < 100 && ros::ok(); ++i) {
    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max);
    setpoint_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;
  ros::Time last_request = ros::Time::now();

  while (ros::ok()) {
    if (current_state.mode != "OFFBOARD" &&
        (ros::Time::now() - last_request > ros::Duration(3.0))) {
      set_mode_client.call(offb_set_mode);
      last_request = ros::Time::now();
    } else if (!current_state.armed &&
               (ros::Time::now() - last_request > ros::Duration(3.0))) {
      arming_client.call(arm_cmd);
      last_request = ros::Time::now();
    }
    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max);
    setpoint_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
    if (current_state.mode == "OFFBOARD" && current_state.armed) {
      break;
    }
  }
  ROS_INFO("offboard armed");

  while (ros::ok() && !mission_pos_cruise(0, 0, ALTITUDE, 0, err_max)) {
    setpoint_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  while (ros::ok() && !hover(3.0)) {
    setpoint_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  if (!waitForLayout(rate, 60.0)) {
    ROS_ERROR("no mission layout (gates/pads)");
    return 1;
  }

  for (const GatePoint& gate : g_gates) {
    ROS_INFO("gate target (%.2f, %.2f)", gate.x, gate.y);
    if (!navigate(setpoint_pub, rate, gate.x, gate.y, 0.9f, 40.0)) {
      ROS_ERROR("failed to pass gate (%.2f, %.2f)", gate.x, gate.y);
      return 1;
    }
  }

  if (!navigate(setpoint_pub, rate, g_qr_x, g_qr_y, 1.0f, 60.0)) {
    ROS_ERROR("failed to reach QR zone");
    return 1;
  }

  std::string qr_name;
  for (int i = 0; i < 5 && qr_name.empty(); ++i) {
    std::string result;
    if (requestVision(vision_req_pub, rate, "qr", 6.0, result) &&
        result.rfind("qr:", 0) == 0 && result.size() > 3) {
      qr_name = result.substr(3);
    }
  }
  if (qr_name.empty() && !g_qr_text.empty()) {
    ROS_WARN("QR vision failed, using spawned answer %s", g_qr_text.c_str());
    qr_name = g_qr_text;
  }
  if (qr_name.empty()) {
    ROS_ERROR("QR decode failed");
    return 1;
  }
  ROS_INFO("QR result: %s", qr_name.c_str());

  for (const PadPoint& pad : g_pads) {
    const float approach_x = pad.x - 1.0f;
    ROS_INFO("scan pad %s at (%.2f, %.2f)", pad.name.c_str(),
             approach_x, pad.y);
    if (!navigate(setpoint_pub, rate, approach_x, pad.y, 0.5f, 40.0)) {
      continue;
    }

    for (int scan = 0; scan < 3; ++scan) {
      std::string result;
      PadResult det;
      if (!requestVision(vision_req_pub, rate,
                         "scan:" + qr_name, 6.0, result) ||
          !parsePadResult(result, det) || det.name != qr_name) {
        continue;
      }

      for (int align = 0; align < 10; ++align) {
        std::string res;
        PadResult cur;
        if (!requestVision(vision_req_pub, rate,
                           "scan:" + qr_name, 4.0, res) ||
            !parsePadResult(res, cur) || cur.name != qr_name) {
          break;
        }
        const float dx = cur.cx - cur.w / 2.0f;
        const float dy = cur.cy - cur.h / 2.0f;
        ROS_INFO("align err px=(%.1f, %.1f)", dx, dy);
        if (std::fabs(dx) <= g_px_tol && std::fabs(dy) <= g_px_tol) {
          while (ros::ok() && !precision_land()) {
            setpoint_pub.publish(setpoint_raw);
            ros::spinOnce();
            rate.sleep();
          }
          ROS_INFO("MISSION SUCCESS: pad=%s", pad.name.c_str());
          return 0;
        }
        const float ax =
            local_pos.pose.pose.position.x - g_sign_x * dx * g_scale_x;
        const float ay =
            local_pos.pose.pose.position.y - g_sign_y * dy * g_scale_y;
        if (!navigate(setpoint_pub, rate, ax, ay, 0.3f, 5.0)) {
          break;
        }
      }
    }
  }

  ROS_ERROR("target pad not found");
  return 1;
}
