// sim の人（見えない person モデル）の位置と腰の高さに，人のメッシュ（Gazebo の actor）を合わせて動かす．
//
// person モデルは sim_person が動かす（/person/cmd_vel で移動，/person/hip で腰の高さ）．
// actor は Gazebo が腰の位置を <pose> に固定して脚だけを動かすので，次のように合わせる．
//   - <pose>：person の位置と向き，高さは hip_height + 腰の下がった量（hip 関節の値．負）
//   - 腰が下がっていれば sit_down（腰の下がった量から進み具合を決める．しゃがみかけて止まればそこで止まる）
//   - 動いていれば walk（進んだ距離に合わせて進める），止まっていれば stand
// 床に座り込む動きは無いので，座った姿勢のまま下げる（脚は床に沈む）．
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include <ignition/gazebo/Actor.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/Actor.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/plugin/Register.hh>

namespace chair_gazebo
{
using namespace ignition;
using namespace gazebo;

class PersonActor : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
                 EntityComponentManager &, EventManager &) override
  {
    actor_ = Actor(entity);
    target_ = sdf->Get<std::string>("target", "person").first;
    joint_name_ = sdf->Get<std::string>("hip_joint", "hip").first;
    hip_height_ = sdf->Get<double>("hip_height", 1.0).first;    // actor の立った腰の高さ [m]
    seated_drop_ = sdf->Get<double>("seated_drop", 0.42).first;  // sim_person の座ったときの腰の下がり [m]
  }

  void PreUpdate(const UpdateInfo & info, EntityComponentManager & ecm) override
  {
    if (info.paused) {
      return;
    }
    if (model_ == kNullEntity) {
      model_ = ecm.EntityByComponents(components::Model(), components::Name(target_));
      if (model_ == kNullEntity) {
        return;
      }
      joint_ = Model(model_).JointByName(ecm, joint_name_);
      if (joint_ != kNullEntity && !ecm.Component<components::JointPosition>(joint_)) {
        ecm.CreateComponent(joint_, components::JointPosition());
      }
    }
    const auto * pose_c = ecm.Component<components::Pose>(model_);
    if (!pose_c) {
      return;
    }
    const math::Pose3d pose = pose_c->Data();  // 最上位のモデルなので world 座標
    double hip = 0.0;
    if (joint_ != kNullEntity) {
      const auto * jp = ecm.Component<components::JointPosition>(joint_);
      if (jp && !jp->Data().empty()) {
        hip = jp->Data()[0];
      }
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    const double moved = has_last_ ? (pose.Pos() - last_.Pos()).Length() : 0.0;
    const double turned = has_last_ ? std::abs(math::Angle(pose.Rot().Yaw() - last_.Rot().Yaw()).Normalized().Radian()) : 0.0;
    last_ = pose;
    has_last_ = true;

    const double drop = std::max(0.0, -hip);
    std::string anim;
    double t = 0.0;
    if (drop > 0.02) {
      anim = "sit_down";
      t = SitTime(std::min(1.0, drop / seated_drop_));
    } else if (dt > 0.0 && (moved / dt > 0.05 || turned / dt > 0.3)) {
      anim = "walk";
      walk_t_ += moved * kWalkCycle / kWalkDistance + turned * 0.25 * kWalkCycle / kWalkDistance;
      t = std::fmod(walk_t_, kWalkCycle);
    } else {
      anim = "stand";
      stand_t_ += dt;
      t = std::fmod(stand_t_, kStandCycle);
    }

    actor_.SetTrajectoryPose(ecm, math::Pose3d(pose.Pos().X(), pose.Pos().Y(), hip_height_ - drop,
                                               0.0, 0.0, pose.Rot().Yaw()));
    if (anim != anim_) {
      actor_.SetAnimationName(ecm, anim);
      anim_ = anim;
    }
    actor_.SetAnimationTime(ecm, std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                   std::chrono::duration<double>(t)));
    // 変わったことを知らせないと，GUI（別プロセス）には送られない（サーバー側のカメラには効く）
    const Entity e = actor_.Entity();
    ecm.SetChanged(e, components::TrajectoryPose::typeId, ComponentState::OneTimeChange);
    ecm.SetChanged(e, components::AnimationName::typeId, ComponentState::OneTimeChange);
    ecm.SetChanged(e, components::AnimationTime::typeId, ComponentState::OneTimeChange);
  }

private:
  // sit_down.dae の「腰の下がった割合 0, 0.1, …, 1」に当たる時刻 [s]（0 は前かがみが始まるところ）
  static double SitTime(double frac)
  {
    static const std::vector<double> kTimes = {1.8, 2.208, 2.542, 2.75, 2.958, 3.208, 3.5, 3.833, 4.167, 4.417, 5.5};
    const double x = std::clamp(frac, 0.0, 1.0) * 10.0;
    const auto i = std::min<size_t>(9, static_cast<size_t>(x));
    return kTimes[i] + (kTimes[i + 1] - kTimes[i]) * (x - i);
  }

  static constexpr double kWalkCycle = 5.79;     // walk.dae の長さ [s]
  static constexpr double kWalkDistance = 1.37;  // その間に進む距離 [m]
  static constexpr double kStandCycle = 8.29;    // stand.dae の長さ [s]

  Actor actor_;
  Entity model_{kNullEntity};
  Entity joint_{kNullEntity};
  std::string target_, joint_name_, anim_;
  double hip_height_{1.0}, seated_drop_{0.42};
  double walk_t_{0.0}, stand_t_{0.0};
  math::Pose3d last_;
  bool has_last_{false};
};
}  // namespace chair_gazebo

IGNITION_ADD_PLUGIN(chair_gazebo::PersonActor, ignition::gazebo::System,
                    chair_gazebo::PersonActor::ISystemConfigure,
                    chair_gazebo::PersonActor::ISystemPreUpdate)
