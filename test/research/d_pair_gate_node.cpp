#include <array>
#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include "d_pair_gate.hpp"

namespace eskf_localizer {
class DPairGateNode : public rclcpp::Node
{
  using O = DPairGate::O;
  using H = DPairGate::H;

public:
  DPairGateNode() : Node("eskf_d_pair_gate")
  {
    const auto raw = declare_parameter<std::string>(
        "raw_topic", "/localization/pose_twist_fusion_filter/kinematic_state");
    const auto d = declare_parameter<std::string>("d_topic", "shadow/D");
    const auto h = declare_parameter<std::string>("health_topic", "shadow/D_health");
    // No topic carrying this unknown covariance is a formal/control input.
    out_ = create_publisher<O>("shadow/D_checked", 10);
    health_ = create_publisher<H>("shadow/D_checked_health", 10);
    raw_ =
        create_subscription<O>(raw, 32, [this](O::ConstSharedPtr m, const rclcpp::MessageInfo& i) {
          if (source(0, i)) {
            put(m, {}, {});
          }
        });
    d_ = create_subscription<O>(d, 32, [this](O::ConstSharedPtr m, const rclcpp::MessageInfo& i) {
      if (source(1, i)) {
        put({}, m, {});
      }
    });
    h_ = create_subscription<H>(h, 32, [this](H::ConstSharedPtr m, const rclcpp::MessageInfo& i) {
      if (source(2, i)) {
        put({}, {}, m);
      }
    });
    timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] {
      const auto t = now().nanoseconds();
      const auto wall = DPairGate::Clock::now();
      auto pair = gate_.takeReady(t, wall);
      if (pair) {
        deliver(*pair);
      } else if (last_valid_ && !gate_.valid()) {
        invalid("PAIR_EXPIRED");
      }
    });
  }

private:
  using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;

  bool source(size_t channel, const rclcpp::MessageInfo& info)
  {
    if (blocked_) {
      return false;
    }
    Gid gid{};
    const auto& in = info.get_rmw_message_info().publisher_gid;
    std::copy_n(in.data, gid.size(), gid.begin());
    if (ids_[channel] && *ids_[channel] != gid) {
      // No common publisher epoch in the current wire protocol. Fail closed on
      // a process restart; an explicit research consumer restart is required.
      blocked_ = true;
      gate_.revoke();
      invalid("PUBLISHER_EPOCH_CHANGED");
      return false;
    }
    ids_[channel] = gid;
    return true;
  }

  void put(O::ConstSharedPtr a, O::ConstSharedPtr b, H::ConstSharedPtr h)
  {
    auto pair = gate_.put(
        std::move(a), std::move(b), std::move(h), now().nanoseconds(), DPairGate::Clock::now());
    if (pair) {
      deliver(*pair);
    } else if (last_valid_ && !gate_.valid()) {
      invalid("PAIR_REVOKED");
    }
  }

  void deliver(const DPairGate::Result& pair)
  {
    out_->publish(*pair.sample);
    health_->publish(*pair.health);
    last_valid_ = true;
  }

  void invalid(const char* why)
  {
    H m;
    m.header.stamp = now();
    auto& s = m.status.emplace_back();
    s.name = "d_pair_gate";
    s.hardware_id = "research";
    s.level = s.ERROR;
    s.message = why;
    health_->publish(m);
    last_valid_ = false;
  }

  DPairGate gate_;
  std::array<std::optional<Gid>, 3> ids_{};
  bool blocked_ = false, last_valid_ = false;
  rclcpp::Subscription<O>::SharedPtr raw_, d_;
  rclcpp::Subscription<H>::SharedPtr h_;
  rclcpp::Publisher<O>::SharedPtr out_;
  rclcpp::Publisher<H>::SharedPtr health_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace eskf_localizer

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<eskf_localizer::DPairGateNode>());
  rclcpp::shutdown();
}
