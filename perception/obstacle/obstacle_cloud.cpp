#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace {

using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
constexpr char sensor_frame[] = "vanjee_lidar";
constexpr char base_frame[] = "nav_review_base";
constexpr std::size_t xyz_bytes = 3 * sizeof(float);
constexpr std::array<float, 3> body_min{-0.50F, -0.205F, 0.045F};
constexpr std::array<float, 3> body_max{-0.13F, 0.185F, 0.115F};

bool native_big_endian() {
  const std::uint16_t value = 1;
  return *reinterpret_cast<const unsigned char *>(&value) == 0;
}

float read_float(const std::uint8_t *bytes, bool swap_bytes) {
  float value;
  if (swap_bytes) {
    auto *native = reinterpret_cast<std::uint8_t *>(&value);
    std::reverse_copy(bytes, bytes + sizeof(float), native);
  } else {
    std::memcpy(&value, bytes, sizeof(float));
  }
  return value;
}

std::array<std::uint32_t, 3> xyz_offsets(const Cloud &cloud) {
  std::array<std::uint32_t, 3> offsets{};
  const std::array<std::string, 3> names{"x", "y", "z"};
  for (std::size_t axis = 0; axis < names.size(); ++axis) {
    const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
      [&](const Field &entry) { return entry.name == names[axis]; });
    if (field == cloud.fields.end() || field->datatype != Field::FLOAT32 ||
        field->count != 1 || std::size_t(field->offset) + sizeof(float) > cloud.point_step) {
      throw std::invalid_argument("missing or invalid XYZ field: " + names[axis]);
    }
    offsets[axis] = field->offset;
  }
  return offsets;
}

std::vector<Field> output_fields() {
  std::vector<Field> fields(3);
  fields[0].name = "x";
  fields[1].name = "y";
  fields[2].name = "z";
  for (std::size_t axis = 0; axis < fields.size(); ++axis) {
    fields[axis].offset = axis * sizeof(float);
    fields[axis].datatype = Field::FLOAT32;
    fields[axis].count = 1;
  }
  return fields;
}

class ObstacleCloud : public rclcpp::Node {
public:
  ObstacleCloud()
  : Node("wlr722_obstacle_cloud"), tf_(get_clock()), listener_(tf_, this, false),
    fields_(output_fields()) {
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    max_range_ = declare_parameter("max_range_m", 12.0, startup_only);
    front_only_ = declare_parameter("front_only", false, startup_only);
    if (!std::isfinite(max_range_) || max_range_ <= 0.0 || max_range_ > 70.0) {
      throw std::invalid_argument("max_range_m must be positive, finite, and at most 70 m");
    }
    publisher_ = create_publisher<Cloud>("/lite3_nav/obstacle_cloud", rclcpp::QoS(5).reliable());
    subscription_ = create_subscription<Cloud>(
      "/rslidar_points", rclcpp::QoS(1).reliable(),
      [this](Cloud::ConstSharedPtr cloud) { filter(*cloud); });
  }

private:
  void filter(const Cloud &input) {
    try {
      if (input.header.frame_id != sensor_frame) {
        throw std::invalid_argument("unexpected lidar frame " + input.header.frame_id);
      }
      const rclcpp::Time stamp(input.header.stamp);
      if (stamp.nanoseconds() <= 0) {
        throw std::invalid_argument("missing lidar acquisition stamp");
      }
      if (input.width == 0 || input.height == 0 || input.point_step == 0 ||
          std::size_t(input.width) * input.point_step > input.row_step ||
          std::size_t(input.height) * input.row_step > input.data.size()) {
        throw std::invalid_argument("invalid point cloud layout");
      }
      const auto offsets = xyz_offsets(input);
      const tf2::TimePoint acquisition_time{std::chrono::nanoseconds{stamp.nanoseconds()}};
      const auto mounting = tf_.lookupTransform(base_frame, sensor_frame, acquisition_time).transform;
      const auto &q = mounting.rotation;
      tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
      const auto &t = mounting.translation;
      if (!std::isfinite(orientation.length2()) || orientation.length2() < 1e-12 ||
          !std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z)) {
        throw std::invalid_argument("invalid lidar mounting transform");
      }
      const tf2::Matrix3x3 rotation(orientation.normalized());
      const tf2::Vector3 translation(t.x, t.y, t.z);
      publish_filtered(input, offsets, rotation, translation);
    } catch (const std::invalid_argument &error) {
      warn(error.what());
    } catch (const tf2::TransformException &error) {
      warn(error.what());
    }
  }

  void publish_filtered(
    const Cloud &input, const std::array<std::uint32_t, 3> &offsets,
    const tf2::Matrix3x3 &rotation, const tf2::Vector3 &translation)
  {
    Cloud output;
    output.header = input.header;
    output.fields = fields_;
    output.height = 1;
    output.point_step = xyz_bytes;
    output.is_dense = true;
    output.is_bigendian = native_big_endian();
    output.data.reserve(std::size_t(input.width) * input.height * xyz_bytes);
    const bool swap_bytes = input.is_bigendian != output.is_bigendian;
    const double range_sq = max_range_ * max_range_;

    for (std::uint32_t row = 0; row < input.height; ++row) {
      const auto *point = input.data.data() + std::size_t(row) * input.row_step;
      for (std::uint32_t index = 0; index < input.width; ++index, point += input.point_step) {
        const std::array<float, 3> xyz{
          read_float(point + offsets[0], swap_bytes), read_float(point + offsets[1], swap_bytes),
          read_float(point + offsets[2], swap_bytes)};
        const tf2::Vector3 laser(xyz[0], xyz[1], xyz[2]);
        const double distance_sq = laser.length2();
        if (!std::isfinite(distance_sq) || distance_sq == 0.0 || distance_sq > range_sq) {
          continue;
        }
        const auto relative = rotation * laser;
        if (front_only_ && relative.x() < 0.0) {
          continue;
        }
        const auto body = relative + translation;
        bool self_return = true;
        for (std::size_t axis = 0; axis < xyz.size(); ++axis) {
          self_return = self_return && body[axis] >= body_min[axis] && body[axis] <= body_max[axis];
        }
        if (!self_return) {
          const auto *bytes = reinterpret_cast<const std::uint8_t *>(xyz.data());
          output.data.insert(output.data.end(), bytes, bytes + xyz_bytes);
        }
      }
    }
    if (output.data.empty()) {
      warn("no obstacle points after filtering");
      return;
    }
    output.row_step = output.data.size();
    output.width = output.row_step / output.point_step;
    publisher_->publish(std::move(output));
  }

  void warn(const char *error) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Skipping obstacle cloud: %s", error);
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  const std::vector<Field> fields_;
  double max_range_;
  bool front_only_;
  rclcpp::Publisher<Cloud>::SharedPtr publisher_;
  rclcpp::Subscription<Cloud>::SharedPtr subscription_;
};

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleCloud>());
  rclcpp::shutdown();
}
