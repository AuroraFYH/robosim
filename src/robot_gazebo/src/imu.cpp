#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <cmath>

namespace gazebo {
// Differentiate the velocity at the physical sensing point, not at the chassis centre.
class SampledImu : public ModelPlugin {
  using Vec = ignition::math::Vector3d;
  using Msg = sensor_msgs::msg::Imu;
  physics::LinkPtr link;
  ignition::math::Pose3d mount;
  common::Time last;
  double period;
  Vec velocity;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<Msg>::SharedPtr pub;
  event::ConnectionPtr connection;

  void Reset() override {
    last = link->GetWorld()->SimTime();
    velocity = link->WorldLinearVel(mount.Pos());
  }

  void Load(physics::ModelPtr model, sdf::ElementPtr cfg) override {
    link = model->GetLink("base_link");
    mount = cfg->Get<ignition::math::Pose3d>("mount");
    period = 1.0 / cfg->Get<double>("rate");
    node = gazebo_ros::Node::Get(cfg);
    pub = node->create_publisher<Msg>("/sim/imu", 100);
    Reset();
    connection = event::Events::ConnectWorldUpdateEnd([this]{ sample(); });
  }

  void sample() {
    const auto world = link->GetWorld();
    const auto now = world->SimTime();
    const double dt = (now - last).Double();
    if (dt < 0) { Reset(); return; }
    if (dt + 1e-9 < period) return;
    const Vec v = link->WorldLinearVel(mount.Pos());
    const auto rotation = link->WorldPose().Rot() * mount.Rot();
    const Vec a = rotation.RotateVectorReverse((v-velocity)/dt - world->Gravity());
    const Vec g = rotation.RotateVectorReverse(link->WorldAngularVel());
    velocity = v;
    last = now;
    Msg msg;
    msg.header.frame_id = "camera_imu_frame";
    msg.header.stamp.sec = now.sec;
    msg.header.stamp.nanosec = now.nsec;
    msg.orientation_covariance[0] = -1;
    msg.orientation.w = 1;
    auto copy = [](auto &dst, const Vec &src) {
      dst.x = src.X(); dst.y = src.Y(); dst.z = src.Z();
    };
    copy(msg.linear_acceleration, a);
    copy(msg.angular_velocity, g);
    pub->publish(msg);
  }
};
GZ_REGISTER_MODEL_PLUGIN(SampledImu)
}
