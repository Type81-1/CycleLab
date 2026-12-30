#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/common/Events.hh>
namespace gazebo {
class Cross : public ModelPlugin {
 event::ConnectionPtr conn;
 public:
 void Load(physics::ModelPtr model,sdf::ElementPtr sdf) override {
  auto v=sdf->Get<ignition::math::Vector3d>("velocity");
  conn=event::Events::ConnectWorldUpdateBegin([model,v](const common::UpdateInfo&){model->SetLinearVel(v);});
 }
};
GZ_REGISTER_MODEL_PLUGIN(Cross)
}
