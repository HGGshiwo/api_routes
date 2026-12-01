#include "api_routes/api_routes_engine.hpp"
#include "ros/node_handle.h"
#include "ros/publisher.h"
#include <fstream>
#include <geometry_msgs/Twist.h>
#include <iomanip>
#include <sstream>

void ApiRoutesEngine::on_start() {
  try {
    std::string str = ros::package::getPath(ROSNODE_NAME);
    fs::path p(str);
    target_file_ = p / "config" / "device_code.yaml";

    std::string mqtt_host =
        private_nh_.param("mqtt_host", std::string("localhost"));
    unsigned short mqtt_port = private_nh_.param("mqtt_port", 1883);

    // MQTT 用户名 / 密码认证：一般配置在 config/route.yaml 的 api_routes 段，
    // 留空则匿名连接（与旧行为一致）
    // 注意：NodeHandle::param 在类型不匹配时会静默返回默认值（例如密码写成
    // 纯数字未加引号会被解析成 int），这里显式读取并告警，避免认证静默失效。
    auto read_mqtt_string_param = [this](const std::string &key) -> std::string {
      if (!private_nh_.hasParam(key)) {
        return "";
      }
      std::string value;
      if (private_nh_.getParam(key, value)) {
        return value;
      }
      ROS_WARN_STREAM("[ApiRoutes] 参数 '"
                      << key
                      << "' 不是字符串类型（纯数字/布尔值请加引号），"
                         "已按空值处理，MQTT 认证可能不生效");
      return "";
    };

    dk::MqttClientConfig mqtt_cfg;
    mqtt_cfg.host = mqtt_host;
    mqtt_cfg.port = mqtt_port;
    mqtt_cfg.username = read_mqtt_string_param("mqtt_username");
    mqtt_cfg.password = read_mqtt_string_param("mqtt_password");

    load_param();

    mqtt_adapter_ =
        std::make_shared<MqttAdapter>(shared_from_this(), mqtt_cfg);
    // 打印实际加载到的凭据，便于排查 yaml 未生效 / 参数类型不匹配等问题
    if (mqtt_cfg.has_credentials()) {
      ROS_INFO_STREAM("[ApiRoutes] MQTT starting at "
                      << mqtt_host << ":" << mqtt_port << " (auth: username="
                      << mqtt_cfg.username << ", password="
                      << mqtt_cfg.password << ")");
    } else {
      ROS_INFO_STREAM("[ApiRoutes] MQTT starting at "
                      << mqtt_host << ":" << mqtt_port << " (auth: anonymous)");
    }

    int web_port = private_nh_.param("web_port", 8000);
    web_adapter_ = std::make_shared<WebAdapter>(
        shared_from_this(), static_cast<unsigned short>(web_port));
    ROS_INFO_STREAM("[ApiRoutes] Web starting at port " << web_port);

    telemetry_ = std::make_shared<MavlinkTelemetry>(nh_, private_nh_);
    state_diff_tracker_ = std::make_shared<StateDiffTracker>();

    std::string cloud_host =
        private_nh_.param("cloud_host", std::string("localhost"));
    int cloud_port = private_nh_.param("cloud_port", 8001);
    std::string abnormal_topic = private_nh_.param(
        "abnormal_report_topic", std::string("/abnormal/report"));
    std::string abnormal_path = private_nh_.param(
        "abnormal_report_uri", std::string("/abnormal/report"));

    AbnormalReporter::Config abnormal_cfg;
    abnormal_cfg.ros_topic = abnormal_topic;
    abnormal_cfg.cloud_host = cloud_host;
    abnormal_cfg.cloud_port = cloud_port;
    abnormal_cfg.remote_path = abnormal_path;

    // device_token：启动时校验一次类型并打脱敏日志；运行时每次上报现读（见
    // AbnormalReporter），这样 MQTT 动态注册 / 运维改参数后不用重启节点。
    // 注意不能用 param(key, std::string("")) 读取，类型不匹配时会静默返回空串。
    if (private_nh_.hasParam("device_token")) {
      std::string token_raw;
      if (private_nh_.getParam("device_token", token_raw)) {
        ROS_INFO_STREAM("[ApiRoutes] device_token loaded ("
                        << token_raw.size() << " chars) for abnormal report");
      } else {
        ROS_WARN("[ApiRoutes] 参数 'device_token' 不是字符串类型"
                 "（纯数字/布尔值请加引号），异常上报将不带 token header");
      }
    } else {
      ROS_WARN("[ApiRoutes] 参数 'device_token' 未配置，异常上报将不带 token header");
    }

    auto get_device_token_fn = [this]() -> std::string {
      if (!private_nh_.hasParam("device_token")) return "";
      std::string value;
      if (!private_nh_.getParam("device_token", value)) return "";
      return value;
    };

    abnormal_reporter_ = std::make_shared<AbnormalReporter>(
        nh_, telemetry_, [this]() { return device_code_.value_or(""); },
        get_device_token_fn, abnormal_cfg);
    abnormal_reporter_->start();

    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 10);
    action_pub_ = nh_.advertise<std_msgs::String>("dank/action", 10);
    routes_status_pub_ =
        nh_.advertise<std_msgs::String>("/api_routes/routes_status", 1);

    setup_mqtt();
    setup_http_service();
    setup_ws_state();
    setup_dynamic_mqtt_bridge();
  } catch (const std::exception &e) {
    ROS_ERROR_STREAM("[ApiRoutes] Exception in on_start: " << e.what());
  } catch (...) {
    ROS_ERROR("[ApiRoutes] Unknown exception in on_start!");
  }
}

void ApiRoutesEngine::on_event(const dk::MqttConnectEvent &event,
                               AppContext &ctx) {
  try {
    mqtt_connected_ = true;
    if (!device_code_.has_value())
      return;
    ROS_INFO("[ApiRoutes] MQTT connected, publishing full state telemetry...");

    publish_full_state();
    std::vector<std::function<void()>> cbs_to_call;
    {
      std::lock_guard<std::mutex> lock(callbacks_mutex_);
      for (const auto &pair : reconnect_callbacks_) {
        if (pair.second) {
          cbs_to_call.push_back(pair.second);
        }
      }
    }
    for (const auto &cb : cbs_to_call) {
      try {
        cb();
      } catch (const std::exception &e) {
        ROS_WARN_STREAM(
            "[ApiRoutes] Reconnect callback exception: " << e.what());
      } catch (...) {
      }
    }
  } catch (const std::exception &e) {
    ROS_WARN_STREAM(
        "[ApiRoutes] Exception in MqttConnectEvent handler: " << e.what());
  } catch (...) {
    ROS_WARN("[ApiRoutes] Unknown exception in MqttConnectEvent handler");
  }
}

void ApiRoutesEngine::on_event(const dk::MqttDisconnectEvent &event,
                               AppContext &ctx) {
  try {
    mqtt_connected_ = false;
    ROS_WARN_STREAM("[ApiRoutes] MQTT disconnected / connection lost: " << event.cause);
  } catch (const std::exception &e) {
    ROS_WARN_STREAM(
        "[ApiRoutes] Exception in MqttDisconnectEvent handler: " << e.what());
  } catch (...) {
    ROS_WARN("[ApiRoutes] Unknown exception in MqttDisconnectEvent handler");
  }
}

void ApiRoutesEngine::on_event(const dk::WsOpenEvent &event, AppContext &ctx) {
  try {
    ROS_INFO_STREAM("[ApiRoutes] WebSocket connection on path: " << event.path);
    std::lock_guard<std::mutex> lock(ws_open_callbacks_mutex_);
    auto it = ws_open_callbacks_.find(event.path);
    if (it != ws_open_callbacks_.end() && it->second) {
      it->second(event.conn);
    }
  } catch (const std::exception &e) {
    ROS_WARN_STREAM(
        "[ApiRoutes] Exception in WsOpenEvent handler: " << e.what());
  } catch (...) {
    ROS_WARN("[ApiRoutes] Unknown exception in WsOpenEvent handler");
  }
}

void ApiRoutesEngine::on_tick(double dt, AppContext &ctx) {
  try {
    publish_in_memory_state();

    if (is_hz(1.0)) {
      try {
        setup_all_topic();
      } catch (const std::exception &e) {
        ROS_WARN_STREAM("[ApiRoutes] setup_all_topic exception: " << e.what());
      } catch (...) {
      }

      if (routes_status_pub_ && routes_status_pub_.getNumSubscribers() > 0) {
        publish_routes_status();
      }

      if (telemetry_) {
        auto diag = telemetry_->getOdomDiag();
        std::ostringstream oss;
        oss << "[ApiRoutes Diag] loc_base_topic=" << diag.topic
            << " | pubs=" << diag.num_publishers
            << " | rx_cnt=" << diag.msg_count << " | age=";
        if (diag.age_sec >= 0) {
          oss << std::fixed << std::setprecision(2) << diag.age_sec << "s";
        } else {
          oss << "NONE";
        }
        oss << " | pos=[" << std::fixed << std::setprecision(3) << diag.pos_x
            << ", " << diag.pos_y << ", " << diag.pos_z << "]"
            << " | dev=" << device_code_.value_or("UNSET");
        ROS_INFO_STREAM_THROTTLE(10.0, oss.str());
      }
    }

    if (is_hz(0.5) && device_code_.has_value()) {
      // 定时全量心跳保底：即使机器人静止未产生差量，也定期上报一次全量状态
      publish_full_state();

      std::vector<std::function<void()>> cbs_to_call;
      {
        std::lock_guard<std::mutex> lock(callbacks_mutex_);
        for (const auto &pair : state_heartbeat_callbacks_) {
          if (pair.second) {
            cbs_to_call.push_back(pair.second);
          }
        }
      }
      for (const auto &cb : cbs_to_call) {
        try {
          cb();
        } catch (const std::exception &e) {
          ROS_WARN_STREAM(
              "[ApiRoutes] Heartbeat callback exception: " << e.what());
        } catch (...) {
        }
      }
    }
  } catch (const std::exception &e) {
    ROS_ERROR_STREAM("[ApiRoutes] Exception in on_tick: " << e.what());
  } catch (...) {
    ROS_ERROR("[ApiRoutes] Unknown fatal exception in on_tick!");
  }
}

nlohmann::json ApiRoutesEngine::handle_get_gps() {
  if (!telemetry_) {
    return nlohmann::json{{"error", "telemetry not ready"}};
  }
  return telemetry_->getGpsResponseJson();
}

nlohmann::json ApiRoutesEngine::handle_joystick(const OldJoystickEvent &event) {
  geometry_msgs::Twist twist;
  twist.linear.x = event.right_y;
  twist.linear.y = -event.right_x;
  twist.linear.z = event.left_y;
  twist.angular.z = -event.left_x;

  if (cmd_vel_pub_) {
    cmd_vel_pub_.publish(twist);
  }
  return nlohmann::json{{"status", "success"}};
}

nlohmann::json ApiRoutesEngine::handle_action(ActionType action_type) {

  std_msgs::String action;
  if (action_type == ActionType::STAND_UP) {
    action.data = "stand";
  } else if (action_type == ActionType::LIE_DOWN) {
    action.data = "lie";
  }

  if (action_pub_) {
    action_pub_.publish(action);
  }
  return nlohmann::json{{"status", "success"}};
}

void ApiRoutesEngine::setup_http_service() {
  web_adapter_->register_handler(boost::beast::http::verb::get, "/get_gps",
                                 &ApiRoutesEngine::handle_get_gps, this);
  ROS_INFO("[ApiRoutes] HTTP /get_gps endpoint registered.");

  web_adapter_->register_handler(boost::beast::http::verb::post,
                                 "/set_joystick",
                                 &ApiRoutesEngine::handle_joystick, this);
  ROS_INFO("[ApiRoutes] HTTP /set_joystick endpoints registered.");

  web_adapter_->register_handler(boost::beast::http::verb::post, "/takeoff",
                                 &ApiRoutesEngine::handle_action, this,
                                 ActionType::STAND_UP);
  ROS_INFO("[ApiRoutes] HTTP /takeoff endpoints registered.");

  web_adapter_->register_handler(boost::beast::http::verb::post, "/land",
                                 &ApiRoutesEngine::handle_action, this,
                                 ActionType::LIE_DOWN);
  ROS_INFO("[ApiRoutes] HTTP /land endpoints registered.");

  web_adapter_->register_handler(
      boost::beast::http::verb::get, "/vel_smoother/enable", [this]() -> nlohmann::json {
        bool enable = nh_.param<bool>("/cmd_vel_smoother/enable", false);
        return nlohmann::json{{"status", "success"}, {"msg", enable}};
      });

  web_adapter_->register_handler(
      boost::beast::http::verb::post, "/vel_smoother/enable", [this](const SetSmootherEvent& event) -> nlohmann::json {
        nh_.setParam("/cmd_vel_smoother/enable", event.enable);
        return nlohmann::json{{"status", "success"}};
      });

  ROS_INFO("[ApiRoutes] HTTP /vel_smoother/enable endpoints registered.");

  // 与 route.yaml 同一命名空间约定: bag.yaml 顶层键为 api_routes,
  // 按全局 /api_routes/record_topics 读取, 不随节点/launch 的 ns 漂移
  std::vector<std::string> record_topics;
  if (!nh_.param<std::vector<std::string>>(ROSNODE_NAME + "/record_topics",
                                           record_topics, {})) {
    // 兼容旧写法: 顶层平铺的 record_topics
    nh_.param<std::vector<std::string>>("record_topics", record_topics, {});
  }
  if (record_topics.empty()) {
    ROS_WARN("[ApiRoutes] record_topics is empty, /start_record will fail "
             "until config/bag.yaml is fixed.");
  }
  bag_recorder_ = std::make_shared<BagRecorder>(nh_);

  web_adapter_->register_handler(
      boost::beast::http::verb::post, "/start_record",
      [this, record_topics](const StartRecordEvent &event) -> nlohmann::json {
        std::string err = bag_recorder_->start(event.bag_name, "bags",
                                               record_topics, "lz4", 0);
        if (!err.empty()) {
          return nlohmann::json{{"status", "error"}, {"msg", err}};
        }
        return nlohmann::json{{"status", "success"},
                              {"msg", nlohmann::json::array({bag_recorder_->bag_path()})}};
      });
  ROS_INFO("[ApiRoutes] HTTP /start_record endpoint registered (%zu topics).",
           record_topics.size());

  web_adapter_->register_handler(
      boost::beast::http::verb::post, "/stop_record",
      [this]() -> nlohmann::json {
        std::string err = bag_recorder_->stop();
        if (!err.empty()) {
          return nlohmann::json{{"status", "error"}, {"msg", err}};
        }
        return nlohmann::json{{"status", "success"},
                              {"msg", nlohmann::json::array({"OK"})}};
      });
  ROS_INFO("[ApiRoutes] HTTP /stop_record endpoint registered.");
}

static const std::map<std::string, std::string> key_map{
    {"gpsLocation", "gps"},     {"xVel", "x_vel"},
    {"yVel", "y_vel"},          {"xVelBody", "x_vel_body"},
    {"yVelBody", "y_vel_body"}, {"relAlt", "rel_alt"},
    {"gpsNsats", "gps_nsats"},  {"mapLocation", "pos_enu"}};

static nlohmann::json convert_ws_keys(const nlohmann::json &input) {
  if (!input.is_object())
    return input;
  nlohmann::json output = nlohmann::json::object();
  for (auto &el : input.items()) {
    auto it = key_map.find(el.key());
    if (it != key_map.end()) {
      output[it->second] = el.value();
    } else {
      output[el.key()] = el.value();
    }
  }
  return output;
}

void ApiRoutesEngine::setup_ws_state() {
  std::string route_path = "/ws";
  {
    std::lock_guard<std::mutex> lock(ws_open_callbacks_mutex_);
    ws_open_callbacks_[route_path] =
        [this, route_path](std::shared_ptr<dk::WsConnection> conn) {
          if (!telemetry_)
            return;
          nlohmann::json last_state = telemetry_->getMergedState();
          if (!last_state.empty()) {
            last_state["deviceCode"] = device_code_.value_or("");
            last_state["timestamp"] =
                (uint64_t)(get_time_provider()->now() * 1000);
            last_state["type"] = "state";
            conn->send_state(route_path, convert_ws_keys(last_state));
          }
        };
  }

  web_adapter_->register_managed_ws_route(
      route_path,
      [](std::shared_ptr<dk::WsConnection> conn, std::string msg) {});
  ROS_INFO_STREAM("[ApiRoutes] Managed WebSocket route " << route_path
                                                         << " registered.");
}

void ApiRoutesEngine::publish_full_state() {
  if (!device_code_.has_value() || !telemetry_ || !mqtt_adapter_)
    return;
  nlohmann::json state = telemetry_->getMergedState();
  if (state.empty())
    return;
  state["deviceCode"] = device_code_.value_or("");
  state["timestamp"] = (uint64_t)(get_time_provider()->now() * 1000);
  state["type"] = "state";
  mqtt_adapter_->publish(resolve_topic("device/$/state"), state.dump(), 0,
                         false);
}

void ApiRoutesEngine::publish_in_memory_state() {
  try {
    if (!device_code_.has_value()) {
      ROS_WARN_THROTTLE(5.0, "[ApiRoutes Diag] publish_in_memory_state: "
                             "device_code_ is UNSET, skipping state upload!");
      return;
    }

    if (!telemetry_ || !state_diff_tracker_)
      return;

    nlohmann::json current_json = telemetry_->getMergedState();
    if (current_json.empty())
      return;

    nlohmann::json diff_json =
        state_diff_tracker_->update_and_get_diff(current_json);

    if (diff_json.empty()) {
      ROS_INFO_THROTTLE(10.0, "[Telemetry Diff] Suppressed: all telemetry "
                              "values delta < 0.01 (robot stationary).");
      return;
    }

    if (!diff_json.contains("mapLocation")) {
      ROS_INFO_THROTTLE(10.0, "[Telemetry Diff] Telemetry diff generated "
                              "without mapLocation (pos delta < 0.01m).");
    }

    diff_json["deviceCode"] = device_code_.value_or("");
    diff_json["timestamp"] = (uint64_t)(get_time_provider()->now() * 1000);
    diff_json["type"] = "state";

    std::string mqtt_topic = resolve_topic("device/$/state");
    if (mqtt_adapter_) {
      std::string dump_str = diff_json.dump();
      std::string preview = dump_str.substr(0, 100);
      ROS_INFO_THROTTLE(5.0, "[Telemetry Pub] Publishing to MQTT '%s': %s%s",
                        mqtt_topic.c_str(), preview.c_str(),
                        dump_str.size() > 100 ? "..." : "");
      mqtt_adapter_->publish(mqtt_topic, dump_str, 0, false);
    }
    if (web_adapter_) {
      web_adapter_->publish_state_to_path("/ws", "/ws",
                                          convert_ws_keys(diff_json));
    }
  } catch (const std::exception &e) {
    ROS_WARN_STREAM(
        "[ApiRoutes] Exception in publish_in_memory_state: " << e.what());
  } catch (...) {
    ROS_WARN("[ApiRoutes] Unknown exception in publish_in_memory_state");
  }
}

void ApiRoutesEngine::register_raw_handler_with_trace(
    const std::string &mqtt_topic,
    const std::function<void(const dk::MqttMessage &)> &cb, uint8_t qos) {
  if (!mqtt_adapter_)
    return;
  mqtt_adapter_->register_raw_handler(
      mqtt_topic,
      [this, cb](const dk::MqttMessage &msg) {
        try {
          auto data = nlohmann::json::parse(msg.payload, nullptr, false);
          if (data.is_object() && data.contains("traceId")) {
            nlohmann::json trace;
            trace["traceId"] = data["traceId"];
            trace["topic"] = msg.topic;
            mqtt_adapter_->publish(resolve_topic("device/$/trace"),
                                   trace.dump(), 0, false);
          }
        } catch (const std::exception &e) {
          ROS_WARN_STREAM("[ApiRoutes] traceId extract failed on topic '"
                          << msg.topic << "': " << e.what());
        } catch (...) {
        }
        if (cb)
          cb(msg);
      },
      qos);
}

void ApiRoutesEngine::setup_control_topic() {
  if (!device_code_.has_value() || !mqtt_adapter_)
    return;
  if (control_subscribed_.exchange(true))
    return;

  ROS_INFO_STREAM("[Mqtt] Subscribing control topic: "
                  << resolve_topic("device/$/control"));
  register_raw_handler_with_trace(
      resolve_topic("device/$/control"),
      [this](const dk::MqttMessage &msg) {
        try {
          auto data = nlohmann::json::parse(msg.payload, nullptr, false);
          if (data.is_object() && data.value("mode", "") == "emergency") {
            ROS_WARN("[ApiRoutes] Emergency control received, "
                     "publishing damp to dank/action");
            std_msgs::String action;
            action.data = "damp";
            if (action_pub_) {
              action_pub_.publish(action);
            }
          } else {
            ROS_INFO_STREAM("[ApiRoutes] Control message ignored (mode not "
                            "emergency): '"
                            << msg.payload.substr(0, 100) << "'");
          }
        } catch (const std::exception &e) {
          ROS_WARN_STREAM("[ApiRoutes] Control message parse failed: "
                          << e.what());
        } catch (...) {
        }
      },
      0);
}

void ApiRoutesEngine::setup_mqtt() {
  try {
    if (!mqtt_adapter_)
      return;
    if (device_code_.has_value()) {
      ROS_INFO_STREAM("[Mqtt] use existing code: " << device_code_.value());
      try {
        ros::param::set("/device_code", device_code_.value());
      } catch (...) {
      }
      mqtt_adapter_->connect(device_code_.value());
      setup_all_topic();
      setup_control_topic();
    } else {
      mqtt_adapter_->register_publish_handler<RegisterEvent>(
          "$exclusive/register", [this](const RegisterEvent &data) -> void {
            try {
              ROS_INFO_STREAM("[MqttLog] topic='$exclusive/register' payload='"
                              << data.deviceCode << "'");
              if (!device_code_.has_value()) {
                device_code_ = data.deviceCode;
                try {
                  ros::param::set("/device_code", device_code_.value());
                } catch (...) {
                }
                if (mqtt_adapter_) {
                  mqtt_adapter_->connect(device_code_.value());
                }
                setup_all_topic();
                setup_control_topic();

                private_nh_.setParam("device_code", device_code_.value());
                save_param("device_code", device_code_.value());

                for (const auto &raw_top : configured_dynamic_sub_topics_) {
                  subscribe_dynamic_mqtt_topic(raw_top, 0);
                }

                ROS_INFO_STREAM(
                    "[Mqtt] register with code: " << device_code_.value());
              }
            } catch (const std::exception &e) {
              ROS_WARN_STREAM(
                  "[ApiRoutes] Exception in register handler: " << e.what());
            } catch (...) {
            }
          });

      mqtt_adapter_->connect();
    }
  } catch (const std::exception &e) {
    ROS_WARN_STREAM("[ApiRoutes] Exception in setup_mqtt: " << e.what());
  } catch (...) {
    ROS_WARN("[ApiRoutes] Unknown exception in setup_mqtt");
  }
}

bool ApiRoutesEngine::parse_ros_msg(const std::string &ros_topic,
                                    std::string msg_data,
                                    nlohmann::json &current_json) {
  try {
    current_json = nlohmann::json::parse(msg_data);
  } catch (const std::exception &e) {
    ROS_WARN_STREAM_THROTTLE(5.0, "[ApiRoutes] parse_ros_msg JSON parse failed on topic '"
                                  << ros_topic << "': " << e.what());
    return false;
  } catch (...) {
    ROS_WARN_STREAM_THROTTLE(5.0, "[ApiRoutes] parse_ros_msg unknown parse exception on topic '"
                                  << ros_topic << "'");
    return false;
  }
  return current_json.is_object();
}

void ApiRoutesEngine::publish_mqtt_msg(nlohmann::json &data,
                                       const std::string &mqtt_topic,
                                       const int &qos, const bool &retain) {
  try {
    if (!mqtt_adapter_)
      return;
    data["deviceCode"] = device_code_.value_or("");
    data["timestamp"] = (uint64_t)(get_time_provider()->now() * 1000);
    data["type"] = "state";
    mqtt_adapter_->publish(resolve_topic(mqtt_topic), data.dump(), qos, retain);
  } catch (const std::exception &e) {
    ROS_WARN_STREAM("[ApiRoutes] Exception in publish_mqtt_msg: " << e.what());
  } catch (...) {
    ROS_WARN("[ApiRoutes] Unknown exception in publish_mqtt_msg");
  }
}

void ApiRoutesEngine::load_param() {
  try {
    if (!fs::exists(target_file_))
      return;
    YAML::Node config = YAML::LoadFile(target_file_.string());
    if (config["device_code"] && config["device_code"].IsDefined() &&
        !config["device_code"].IsNull()) {
      std::string code = config["device_code"].as<std::string>();
      if (!device_code_.has_value() || device_code_.value() != code) {
        ROS_INFO_STREAM("[ApiRoutes] Parameter 'device_code' loaded: " << code);
      }
      device_code_ = code;
      try {
        ros::param::set("/device_code", device_code_.value());
      } catch (...) {
      }
    } else {
      if (device_code_.has_value()) {
        ROS_INFO_STREAM("[ApiRoutes] Parameter 'device_code' removed");
      }
      device_code_ = std::nullopt;
    }
  } catch (const std::exception &e) {
    ROS_ERROR_STREAM("[ApiRoutes] Parameter parse error in " << target_file_ << ": " << e.what());
    device_code_ = std::nullopt;
  }
}

template <typename T>
void ApiRoutesEngine::save_param(const std::string &key, const T &value) {
  try {
    YAML::Node root;
    root[key] = value;
    fs::create_directories(target_file_.parent_path());
    std::ofstream fout(target_file_);
    if (fout.is_open()) {
      fout << root;
    }
  } catch (const std::exception &e) {
    ROS_WARN_STREAM("[ApiRoutes] save_param failed: " << e.what());
  } catch (...) {
  }
}

std::string ApiRoutesEngine::remove_slash(std::string str) {
  if (!str.empty() && str.front() == '/') {
    str.erase(0, 1);
  }
  return str;
}

std::string ApiRoutesEngine::resolve_topic(const std::string &topic) const {
  if (!device_code_.has_value())
    return topic;
  std::string result = topic;
  size_t pos = 0;
  while ((pos = result.find('$', pos)) != std::string::npos) {
    result.replace(pos, 1, device_code_.value());
    pos += device_code_.value().length();
  }
  return result;
}
