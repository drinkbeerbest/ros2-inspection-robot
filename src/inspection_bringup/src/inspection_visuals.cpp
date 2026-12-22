// Gazebo Classic rendering updates only. No joints, collisions or forces are changed.
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/color_rgba.hpp>

namespace gazebo
{
class InspectionVisuals : public ModelPlugin
{
  struct Limb
  {
    uint32_t id;
    ignition::math::Pose3d rest;
    double amplitude;
  };

  using Color = std_msgs::msg::ColorRGBA;

public:
  void Load(physics::ModelPtr model, sdf::ElementPtr config) override
  {
    if (config->HasElement("walking") && config->Get<bool>("walking")) {
      link_ = model->GetLink("pedestrian");
      if (!link_) {
        gzerr << "Missing pedestrian link\n";
        return;
      }
      start_y_ = link_->WorldPose().Pos().Y();
      for (const auto & [id, visual] : link_->Visuals()) {
        const auto & name = visual.name();
        const bool arm = name.find("arm_") != std::string::npos;
        if (!arm && name.find("leg_") == std::string::npos) {
          continue;
        }
        const double side = name.find("_left") != std::string::npos ? 1.0 : -1.0;
        limbs_.push_back({id, msgs::ConvertIgn(visual.pose()), side * (arm ? -0.34 : 0.21)});
      }
      update_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo & info) { Walk(info.simTime.Double()); });
      return;
    }

    // URDF fixed-joint reduction prefixes the visual with the surviving link name.
    for (const auto & link : model->GetLinks()) {
      for (const auto & [id, visual] : link->Visuals()) {
        if (visual.name().find("status_led") == std::string::npos) {
          continue;
        }
        node_ = gazebo_ros::Node::Get(config);
        transport_.reset(new transport::Node());
        transport_->Init(model->GetWorld()->Name());
        auto pub = transport_->Advertise<msgs::Visual>("~/visual");
        msgs::Visual msg;
        msg.set_id(id);
        msg.set_name(visual.name());
        msg.set_parent_name(link->GetScopedName());
        msg.set_parent_id(link->GetId());
        light_ = node_->create_subscription<Color>(
          "/inspection/led", 1, [pub, msg](Color::ConstSharedPtr rgba) {
            auto update = msg;
            ignition::math::Color c(rgba->r, rgba->g, rgba->b, 1.0f);
            auto * material = update.mutable_material();
            msgs::Set(material->mutable_emissive(), c);
            msgs::Set(material->mutable_diffuse(), c);
            msgs::Set(material->mutable_ambient(), c);
            pub->Publish(update);
          });
        return;
      }
    }
    gzerr << "Inspection LED visual was not found\n";
  }

private:
  void Walk(double now)
  {
    if (now >= previous_ && now - previous_ < 0.05) {
      return;
    }
    previous_ = now;
    // Two full stride cycles over the 1.70 m crossing, neutral at both ends.
    const double phase = (link_->WorldPose().Pos().Y() - start_y_) * 4.0 * M_PI / 1.70;
    for (const auto & limb : limbs_) {
      auto pose = limb.rest;
      pose.Rot().Euler(limb.amplitude * std::sin(phase), 0, 0);
      link_->SetVisualPose(limb.id, pose);
    }
  }

  gazebo_ros::Node::SharedPtr node_;
  transport::NodePtr transport_;
  rclcpp::Subscription<Color>::SharedPtr light_;
  physics::LinkPtr link_;
  std::vector<Limb> limbs_;
  double start_y_{0.0};
  double previous_{0.0};
  event::ConnectionPtr update_;
};
GZ_REGISTER_MODEL_PLUGIN(InspectionVisuals)
}  // namespace gazebo
