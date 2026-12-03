#include "perse_mujoco/DepthCamera.hpp"

#include <algorithm>
#include <cstring>
#include <limits>

namespace perse_mujoco {

DepthCamera::DepthCamera(rclcpp::Node *node, const mjModel *m) : node_(node) {
  enable_ = node_->declare_parameter("depth_camera.enable", true);
  std::string topic =
      node_->declare_parameter("topics.depth_camera", rclcpp::PARAMETER_STRING)
          .get<std::string>();
  width_ = node_->declare_parameter("properties.camera.width",
                                    rclcpp::PARAMETER_INTEGER)
               .get<int>();
  height_ = node_->declare_parameter("properties.camera.height",
                                     rclcpp::PARAMETER_INTEGER)
                .get<int>();
  rate_hz_ =
      node_->declare_parameter("depth_camera.rate_hz", rclcpp::PARAMETER_DOUBLE)
          .get<double>();
  min_depth_ = node_->declare_parameter("depth_camera.min_depth",
                                        rclcpp::PARAMETER_DOUBLE)
                   .get<double>();
  max_depth_ = node_->declare_parameter("depth_camera.max_depth",
                                        rclcpp::PARAMETER_DOUBLE)
                   .get<double>();

  if (!enable_) {
    RCLCPP_INFO(node_->get_logger(), "DepthCamera desabilitada via parâmetro.");
    return;
  }

  camera_id_ = mj_name2id(m, mjOBJ_CAMERA, "depth_camera");
  if (camera_id_ < 0) {
    RCLCPP_WARN(node_->get_logger(),
                "Câmera 'depth_camera' não encontrada no modelo MuJoCo. "
                "Publicação de profundidade desabilitada.");
    enable_ = false;
    return;
  }

  pub_ = node_->create_publisher<sensor_msgs::msg::Image>(topic, 10);

  if (!initOffscreen(m)) {
    RCLCPP_WARN(node_->get_logger(),
                "Falha ao inicializar contexto OpenGL offscreen para "
                "DepthCamera. Publicação desabilitada.");
    enable_ = false;
    return;
  }

  depth_buffer_.resize(static_cast<size_t>(width_) * height_);
  msg_.header.frame_id = "camera_link";
  msg_.height = static_cast<uint32_t>(height_);
  msg_.width = static_cast<uint32_t>(width_);
  msg_.encoding = "32FC1";
  msg_.is_bigendian = 0;
  msg_.step = static_cast<uint32_t>(width_ * sizeof(float));
  msg_.data.resize(static_cast<size_t>(width_) * height_ * sizeof(float));

  RCLCPP_INFO(node_->get_logger(),
              "DepthCamera inicializada (%dx%d @ %.1f Hz) -> %s", width_,
              height_, rate_hz_, topic.c_str());
}

DepthCamera::~DepthCamera() { cleanupOffscreen(); }

bool DepthCamera::initOffscreen(const mjModel *m) {
  if (!glfwInit()) {
    return false;
  }

  glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  glfwWindowHint(GLFW_DOUBLEBUFFER, GLFW_FALSE);
  window_ = glfwCreateWindow(width_, height_, "perse_depth_offscreen", nullptr,
                             nullptr);
  if (!window_) {
    return false;
  }

  glfwMakeContextCurrent(window_);

  mjv_defaultScene(&scn_);
  mjv_defaultCamera(&cam_);
  mjv_defaultOption(&opt_);
  mjr_defaultContext(&con_);

  mjv_makeScene(m, &scn_, 2000);
  mjr_makeContext(m, &con_, mjFONTSCALE_100);
  mjr_setBuffer(mjFB_OFFSCREEN, &con_);

  cam_.type = mjCAMERA_FIXED;
  cam_.fixedcamid = camera_id_;

  initialized_ = true;
  return true;
}

void DepthCamera::cleanupOffscreen() {
  if (!initialized_) {
    return;
  }
  glfwMakeContextCurrent(window_);
  mjv_freeScene(&scn_);
  mjr_freeContext(&con_);
  glfwDestroyWindow(window_);
  window_ = nullptr;
  initialized_ = false;
}

void DepthCamera::publish(const mjModel *m, const mjData *d) {
  if (!enable_ || !initialized_ || !pub_ || rate_hz_ <= 0.0) {
    return;
  }

  const double period = 1.0 / rate_hz_;
  if (last_publish_sim_time_ >= 0.0 &&
      (d->time - last_publish_sim_time_) < period) {
    return;
  }
  last_publish_sim_time_ = d->time;

  renderAndPublish(m, d);
}

void DepthCamera::renderAndPublish(const mjModel *m, const mjData *d) {
  glfwMakeContextCurrent(window_);

  mjrRect viewport = {0, 0, width_, height_};
  mjv_updateScene(m, const_cast<mjData *>(d), &opt_, nullptr, &cam_,
                  mjCAT_ALL, &scn_);
  mjr_render(viewport, &scn_, &con_);
  mjr_readPixels(nullptr, depth_buffer_.data(), viewport, &con_);

  const float z_near = static_cast<float>(m->vis.map.znear * m->stat.extent);
  const float z_far = static_cast<float>(m->vis.map.zfar * m->stat.extent);
  const float min_d = static_cast<float>(min_depth_);
  const float max_d = static_cast<float>(max_depth_);
  const float nan_val = std::numeric_limits<float>::quiet_NaN();

  float *dst = reinterpret_cast<float *>(msg_.data.data());
  for (int y = 0; y < height_; ++y) {
    const int src_row = (height_ - 1 - y) * width_;
    const int dst_row = y * width_;
    for (int x = 0; x < width_; ++x) {
      const float d_norm = depth_buffer_[src_row + x];
      if (d_norm >= 1.0f) {
        dst[dst_row + x] = nan_val;
        continue;
      }
      const float depth_m =
          (z_near * z_far) / (z_far - d_norm * (z_far - z_near));
      if (depth_m < min_d || depth_m > max_d) {
        dst[dst_row + x] = nan_val;
      } else {
        dst[dst_row + x] = depth_m;
      }
    }
  }

  msg_.header.stamp = node_->now();
  pub_->publish(msg_);
}

} // namespace perse_mujoco
