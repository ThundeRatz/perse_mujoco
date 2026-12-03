#pragma once

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <string>
#include <vector>

namespace perse_mujoco {

/**
 * @brief Renderiza a câmera de profundidade do MuJoCo offscreen via OpenGL
 *        e publica imagens 32FC1 no tópico ROS configurado.
 */
class DepthCamera {
public:
  DepthCamera(rclcpp::Node *node, const mjModel *m);
  ~DepthCamera();

  DepthCamera(const DepthCamera &) = delete;
  DepthCamera &operator=(const DepthCamera &) = delete;

  /**
   * @brief Atualiza e publica a imagem de profundidade se o intervalo de taxa
   *        configurado tiver sido atingido.
   */
  void publish(const mjModel *m, const mjData *d);

private:
  bool initOffscreen(const mjModel *m);
  void cleanupOffscreen();
  void renderAndPublish(const mjModel *m, const mjData *d);

  rclcpp::Node *node_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;

  bool enable_{true};
  bool initialized_{false};
  int camera_id_{-1};
  int width_{0};
  int height_{0};
  double rate_hz_{0.0};
  double min_depth_{0.0};
  double max_depth_{0.0};
  double last_publish_sim_time_{-1.0};

  GLFWwindow *window_{nullptr};
  mjvScene scn_;
  mjvCamera cam_;
  mjvOption opt_;
  mjrContext con_;

  std::vector<float> depth_buffer_;
  sensor_msgs::msg::Image msg_;
};

} // namespace perse_mujoco
