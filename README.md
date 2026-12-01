# api_routes

`api_routes` 是一个集成了 MAVLink/MAVROS 遥测数据处理、MQTT & WebSocket 状态实时推送、设备动态注册、HTTP API 接口、异常报告上报以及 ROS Parameter 动态路由扩展功能的 ROS 核心通信功能包。

## 核心功能

1. **MAVLink 遥测处理与坐标同步**
   - 自动订阅 MAVROS 状态与姿态/位置话题（`/mavros/state`、`/mavros/local_position/odom`、`/mavros/global_position/global` 等）。
   - 使用 `DatumSynchronizer` 算法对高频 ENU Odometry 与低频 GPS 进行时间戳插值对齐与稳态校验。

2. **MQTT & WebSocket 状态推送**
   - 内存级实时整理遥测状态与映射字段（`gpsLocation`, `mapLocation`, `xVel`, `yVel`, `relAlt` 等）。
   - 基于 `StateDiffTracker` 实时比对差量，自动附加 `deviceCode` 与 `timestamp` 后直接分发至 **MQTT**（主题 `/device/$/state`）和 **WebSocket**（路径 `/ws`）。
   - 支持网络断线重连全量重发与 0.5Hz 心跳全量推送。

3. **HTTP 接口服务**
   - `POST/GET /get_gps`：直接通过 HTTP 接口查询计算后的准确实时 GPS 坐标。

4. **异常报告上报 (`/abnormal/report`)**
   - 监听 ROS 话题 `/abnormal/report`（`std_msgs/String` JSON）。
   - 自动注入 `deviceCode`、`mapCoordinate` 与 `gpsLocation`。
   - 解析 `files` 字段：支持网络 URL（cURL 异步下载）与本地路径（读取内容后**自动删除本地源文件**）。
   - 组装 `multipart/form-data` HTTP POST 请求发送至云端上报接口。
   - 请求头附带 `token: Bearer <device_token>` 鉴权（值来自 rosparam `device_token`，每次上报现读；参数本身已带 `Bearer ` 前缀时不会重复添加）。

5. **设备注册与动态路由**
   - 支持通过 `config/device_code.yaml` 加载或通过 MQTT `$exclusive/register` 动态注册设备代码。
   - 支持通过 ROS Parameter 动态配置自定义 MQTT / WebSocket / HTTP Bridge / 图片上传路由。

6. **全量动态 MQTT 消息通道（免注册）**
   - 提供一对 ROS 话题用于通用的 MQTT 消息双向透传。
   - **ROS -> MQTT**：发布消息时在 JSON 中携带目标 `url`，自动复用 `$` 替换为 `deviceCode`，无需预先在 `rosparam` 注册。
   - **MQTT -> ROS**：订阅 MQTT 主题（支持通配符与 `$` 替换）并转发至 ROS 话题，消息体中直接携带来源真实 `url` 与原始 `data`。

---

## 动态路由配置 (rosparam 注册说明)

除了内置的遥测与异常上报以外，`api_routes` 可以解析 `/api_routes/api/` 命名空间下的 `rosparam` 字典参数，动态开启 ROS 话题与 MQTT/WebSocket/HTTP 之间的转发桥梁：

### 参数结构说明

在 YAML 或 launch 文件中，每个自定义路由任务配置在 `/api_routes/api/` 目录下：

```yaml
/api_routes:
  api:
    # 示例 1: ROS Topic -> MQTT 差量状态发布
    mqtt_state_task:
      protocol: "mqtt"         # 支持: mqtt | websocket (或 ws) | http | upload_image
      topic_type: "pub_state"  # 支持: pub (普通发布) | pub_state (差量状态发布) | sub (订阅转发至ROS)
      ros_topic: "/my/status"  # 本地 ROS 话题名称 (std_msgs/String JSON)
      remote_uri: "/device/$/my_state" # 远程 MQTT Topic ($ 将自动替换为 deviceCode)
      qos: 0                   # 可选, MQTT QoS (默认 0)
      retain: false            # 可选, MQTT Retain (默认 false)

    # 示例 2: MQTT -> ROS Topic 订阅转发
    mqtt_sub_task:
      protocol: "mqtt"
      topic_type: "sub"
      ros_topic: "/my/command"
      remote_uri: "/device/$/cmd"
      qos: 1

    # 示例 3: ROS Service -> HTTP Bridge 转换
    http_bridge_task:
      protocol: "http"
      ros_topic: "/my_service"  # 对应的 ROS 服务名称 (api_routes/StringSrv)
      remote_uri: "/api/my_service" # 对应的 HTTP 路由路径

    # 示例 4: ROS Image Topic 自动上传至 Web/Cloud
    upload_image_task:
      protocol: "upload_image"
      ros_topic: "/camera/image_raw/compressed" # 图像话题
      topic_type: "compressed" # compressed 或 raw
      remote_uri: "/upload/image" # 上传的目标 HTTP 路径
      form_field_name: "file" # multipart/form-data 字段名
      interval_ms: 1000      # 上传最小时间间隔 (毫秒)
```

---

## 动态全量 MQTT 消息通道（免注册）

无需预先在 `rosparam` 注册任务，通过一对固定的 ROS 话题即可实现带目标 URL 的动态发送与带来源 URL 的全量接收，且原生支持 JSON 结构：

### 1. 发布到 MQTT (ROS -> MQTT)
向话题 `/api_routes/mqtt/send`（消息类型：`std_msgs/String`，JSON 字符串）发布：
```json
{
  "url": "device/$/cmd",        // 目标 MQTT Topic（$ 自动替换为当前 deviceCode）
  "data": { "speed": 1.5 },      // 发送内容：可直接传 JSON 对象/数组，也可传字符串文本
  "qos": 0,                     // 可选，默认 0
  "retain": false               // 可选，默认 false
}
```
*注：若 `data` 为 JSON 对象/数组，系统会自动序列化为 JSON 字符串发送至 MQTT Broker；若为字符串则直接原样发送。*

### 2. 从 MQTT 接收并转发至 ROS (MQTT -> ROS)
在 launch 文件或参数中指定要订阅的 MQTT Topic（支持通配符与 `$` 替换）：
```xml
<!-- 单个或多个主题（用逗号隔开） -->
<param name="dynamic_mqtt_sub_topics" value="device/$/#,custom/topic"/>
```
订阅 ROS 话题 `/api_routes/mqtt/recv`（消息类型：`std_msgs/String`，JSON 字符串），即可收到带有真实来源 URL 的全量数据：
```json
{
  "url": "device/DOG-R-001/cmd",  // 来源真实的 MQTT Topic
  "data": { "speed": 1.5 }        // 若 MQTT Payload 为合法 JSON 则自动解析为 JSON 结构，否则为纯字符串
}
```

---

## 快速启动

```bash
roslaunch api_routes api_routes.launch
```

## 核心配置参数

| 参数名 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `publish_rate` | `20.0` | 遥测推送与主循环频率 (Hz) |
| `use_degrees` | `false` | 姿态角单位（true: 角度, false: 弧度） |
| `odom_topic` | `/mavros/local_position/odom` | 里程计话题路径 |
| `mqtt_host` / `mqtt_port` | `localhost` / `1883` | MQTT Broker 地址与端口 |
| `mqtt_username` / `mqtt_password` | 空 / 空 | MQTT 认证用户名与密码，留空则匿名连接；建议配置在 `config/route.yaml` 的 `api_routes` 段 |
| `web_port` | `8000` | HTTP 与 WebSocket 服务端口 |
| `cloud_host` / `cloud_port` | `localhost` / `8000` | 云端 HTTP 上报主机与端口 |
| `abnormal_report_topic` | `/abnormal/report` | 异常报告 ROS 监听话题 |
| `abnormal_report_uri` | `/abnormal/report` | 异常报告远程 HTTP 路径 |
| `device_token` | 无 | 异常上报 HTTP header `token: Bearer <值>` 的 token 部分；支持裸 token 或 `{"X-Device-Token": "..."}` 信封 JSON，每次上报现读 |
| `dynamic_mqtt_pub_topic` | `/api_routes/mqtt/send` | 全量动态 MQTT 发送话题（ROS -> MQTT） |
| `dynamic_mqtt_sub_topic` | `/api_routes/mqtt/recv` | 全量动态 MQTT 接收话题（MQTT -> ROS） |
| `dynamic_mqtt_sub_topics`| 无 | 订阅的 MQTT 主题列表（支持数组或逗号隔开，如 `device/$/#`） |

### MQTT 认证配置

用户名与密码通过 `config/route.yaml` 的 `api_routes` 段下发（`api_routes_real.launch` 会加载该文件）：

```yaml
api_routes:
  mqtt_username: 'your_user'
  mqtt_password: 'your_password'
```

注意事项：

- 两项留空时按**匿名**方式连接，与未做认证改造前行为一致。
- 密码若为纯数字或布尔值，**必须加引号**，否则会被 YAML 解析成 `int`/`bool`，节点会告警并按空值处理。
- 当前仅支持明文 `tcp://` 连接 + 用户名密码认证，**未启用 TLS**。信道与 payload 仍为明文，若需链路加密需另行接入 `ssl://` 与 CA 证书。




