// ROS 2 sensor adapter for the bundled Livox Avia ODE multiray implementation.
// See assets/licenses/livox_laser_simulation-main/LICENSE (MIT).
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/PhysicsIface.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/sensors/Sensor.hh>
#include <gazebo_ros/node.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "livox_laser_simulation/livox_ode_multiray_shape.h"

namespace gazebo {
class WallLivox final : public SensorPlugin {
  using Vector = ignition::math::Vector3d;
  using Cloud = sensor_msgs::msg::PointCloud2;

 public:
  void Load(sensors::SensorPtr sensor, sdf::ElementPtr sdf) override {
    node_ = gazebo_ros::Node::Get(sdf);
    sensor_ = sensor;
    const auto path = sdf->Get<std::string>("csv_file_name");
    std::ifstream pattern(path);
    std::string line;
    std::getline(pattern, line);  // time, azimuth and zenith (degrees)
    while (std::getline(pattern, line)) {
      double time, azimuth, zenith;
      char comma;
      if (!(std::istringstream(line) >> time >> comma >> azimuth >> comma >> zenith)) continue;
      ignition::math::Quaterniond ray(0, (zenith - 90) * M_PI / 180, azimuth * M_PI / 180);
      directions_.push_back(ray * Vector::UnitX);
    }
    count_ = sdf->Get<unsigned int>("samples");
    if (directions_.empty() || !count_ || count_ > directions_.size()) {
      RCLCPP_ERROR(node_->get_logger(), "Invalid scan pattern or sample count: %s", path.c_str());
      return;
    }
    auto physics = physics::get_world(sensor->WorldName())->Physics();
    collision_ = physics->CreateCollision("multiray", sensor->ParentName());
    collision_->SetName("wall_livox_rays");
    collision_->SetRelativePose(sensor->Pose());
    collision_->SetInitialRelativePose(sensor->Pose());
    shape_.reset(new physics::LivoxOdeMultiRayShape(collision_));
    collision_->SetShape(shape_);
    shape_->Load(sdf);
    shape_->Init();
    const auto limits = sdf->GetElement("ray")->GetElement("range");
    min_ = limits->Get<double>("min");
    max_ = limits->Get<double>("max");
    const auto offset = collision_->RelativePose();
    for (const auto &direction : directions_) {
      axes_.push_back(offset.Rot() * direction);
    }
    for (size_t i = 0; i < count_; ++i) {
      shape_->AddRay(offset.Pos() + axes_[i] * min_, offset.Pos() + axes_[i] * max_);
    }
    pub_ = node_->create_publisher<Cloud>(sdf->Get<std::string>("ros_topic"), rclcpp::QoS(5));
    relay_ = node_->create_publisher<Cloud>("scan/livox2", rclcpp::QoS(5));
    update_ = sensor_->ConnectUpdated(std::bind(&WallLivox::scan, this));
    sensor_->SetActive(true);
    RCLCPP_INFO(node_->get_logger(), "Avia loaded: %zu directions, %zu samples/frame",
                directions_.size(), count_);
  }

 private:
  void scan() {
    const auto origin = collision_->RelativePose().Pos();
    auto &rays = shape_->RayShapes();
    for (size_t i = 0; i < count_; ++i) {
      const auto &axis = axes_[(cursor_ + i) % axes_.size()];
      rays[i]->SetPoints(origin + axis * min_, origin + axis * max_);
    }
    shape_->Update();

    Cloud cloud;
    const auto stamp = sensor_->LastMeasurementTime();
    cloud.header.stamp.sec = stamp.sec;
    cloud.header.stamp.nanosec = stamp.nsec;
    cloud.header.frame_id = "livox_base";
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier fields(cloud);
    fields.setPointCloud2FieldsByString(1, "xyz");
    fields.resize(count_);
    sensor_msgs::PointCloud2Iterator<float> xyz(cloud, "x");
    size_t hits = 0;
    for (size_t i = 0; i < count_; ++i) {
      const double distance = shape_->GetRange(i);
      if (!(distance > min_ && distance < max_)) continue;
      const auto point = directions_[(cursor_ + i) % directions_.size()] * distance;
      xyz[0] = point.X();
      xyz[1] = point.Y();
      xyz[2] = point.Z();
      ++xyz;
      ++hits;
    }
    cursor_ = (cursor_ + count_) % directions_.size();
    fields.resize(hits);
    pub_->publish(cloud);
    if (relay_->get_subscription_count()) relay_->publish(cloud);
  }

  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<Cloud>::SharedPtr pub_, relay_;
  sensors::SensorPtr sensor_;
  physics::CollisionPtr collision_;
  boost::shared_ptr<physics::LivoxOdeMultiRayShape> shape_;
  std::vector<Vector> directions_, axes_;
  size_t cursor_ = 0, count_ = 0;
  double min_, max_;
  event::ConnectionPtr update_;
};

GZ_REGISTER_SENSOR_PLUGIN(WallLivox)
}  // namespace gazebo
