// Copyright 2026 Manifold Tech Ltd. (ROS 1 unitree_control) and Datamentors (ROS 2 port).
// Licensed under the Apache License, Version 2.0.
//
// The real SportApi: Unitree SDK2 (unitree::robot::go2::SportClient) over the SDK's own CycloneDDS
// 0.10.2 (domain 0, robot network interface). Built only when find_package(unitree_sdk2) succeeds.
#include "sdk_sport_api.hpp"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

namespace go2_leg_bridge
{

// Same resolution order as ROS 1 unitree_vel_controller.cpp resolve_network_interface():
//   1) UNITREE_NETWORK_INTERFACE environment variable
//   2) interface holding a 192.168.123.0/24 IPv4 address (Unitree SDK subnet)
//   3) eth0 -> eth10 -> fallback eth0
std::string ResolveNetworkInterface(const std::string & requested)
{
  if (!requested.empty() && requested != "auto") {
    return requested;
  }
  const char * env = std::getenv("UNITREE_NETWORK_INTERFACE");
  if (env && *env) {
    return env;
  }
  std::string found;
  struct ifaddrs * ifs = nullptr;
  if (getifaddrs(&ifs) == 0) {
    for (struct ifaddrs * p = ifs; p; p = p->ifa_next) {
      if (!p->ifa_addr || p->ifa_addr->sa_family != AF_INET) {continue;}
      auto * sin = reinterpret_cast<struct sockaddr_in *>(p->ifa_addr);
      const uint32_t ip = ntohl(sin->sin_addr.s_addr);
      if ((ip & 0xFFFFFF00u) == 0xC0A87B00u) {  // 192.168.123.0/24
        found = p->ifa_name;
        break;
      }
    }
    freeifaddrs(ifs);
  }
  if (found.empty() && if_nametoindex("eth0") > 0) {found = "eth0";}
  if (found.empty() && if_nametoindex("eth10") > 0) {found = "eth10";}
  if (found.empty()) {found = "eth0";}
  return found;
}

struct SdkSportApi::Impl
{
  // Declared first so it is destroyed last: the SDK thread calls it until state_sub is gone.
  StateCallback state_cb;
  // Created in Init(), AFTER ChannelFactory::Init: constructing a SportClient before the factory is initialised
  // segfaults inside the SDK (found with the real SDK2 in Docker; ROS 1 initialised the factory first in main).
  std::unique_ptr<unitree::robot::go2::SportClient> client;
  std::unique_ptr<unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>> state_sub;
};

SdkSportApi::SdkSportApi(const std::string & network_interface, double timeout_sec)
: impl_(new Impl), iface_(ResolveNetworkInterface(network_interface)), timeout_sec_(timeout_sec)
{
}

SdkSportApi::~SdkSportApi() = default;

bool SdkSportApi::Init()
{
  try {
    // Domain 0 = the Go2's own DDS domain (SDK2 examples and ROS 1 bridge). Independent of ROS_DOMAIN_ID.
    unitree::robot::ChannelFactory::Instance()->Init(0, iface_);
    impl_->client = std::make_unique<unitree::robot::go2::SportClient>();
    impl_->client->SetTimeout(static_cast<float>(timeout_sec_));
    impl_->client->Init();
    impl_->state_sub = std::make_unique<
      unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>>("rt/sportmodestate");
    impl_->state_sub->InitChannel([this](const void * msg) {
        if (!impl_->state_cb) {return;}
        const auto * s = static_cast<const unitree_go::msg::dds_::SportModeState_ *>(msg);
        // Layout (ROS 1): [0]error_code [1]mode [2]gait_type [3..5]velocity [6]yaw_speed
        //                 [7..10]foot_force [11..14]range_obstacle [15..18]foot_z
        std::vector<float> out;
        out.reserve(19);
        out.push_back(static_cast<float>(s->error_code()));
        out.push_back(static_cast<float>(s->mode()));
        out.push_back(static_cast<float>(s->gait_type()));
        out.push_back(s->velocity()[0]);
        out.push_back(s->velocity()[1]);
        out.push_back(s->velocity()[2]);
        out.push_back(s->yaw_speed());
        for (int i = 0; i < 4; ++i) {out.push_back(static_cast<float>(s->foot_force()[i]));}
        for (int i = 0; i < 4; ++i) {out.push_back(s->range_obstacle()[i]);}
        for (int i = 0; i < 4; ++i) {out.push_back(s->foot_position_body()[i * 3 + 2]);}
        impl_->state_cb(out);
      });
  } catch (const std::exception & e) {
    std::fprintf(stderr, "[go2_leg_bridge] SDK2 init on %s failed: %s\n", iface_.c_str(), e.what());
    return false;
  }
  return true;
}

int32_t SdkSportApi::StandUp() {return impl_->client ? impl_->client->StandUp() : -1;}
int32_t SdkSportApi::BalanceStand() {return impl_->client ? impl_->client->BalanceStand() : -1;}
int32_t SdkSportApi::FreeWalk() {return impl_->client ? impl_->client->FreeWalk() : -1;}
int32_t SdkSportApi::FreeAvoid(bool f) {return impl_->client ? impl_->client->FreeAvoid(f) : -1;}
int32_t SdkSportApi::ClassicWalk(bool f) {return impl_->client ? impl_->client->ClassicWalk(f) : -1;}
int32_t SdkSportApi::Move(float vx, float vy, float vyaw) {return impl_->client ? impl_->client->Move(vx, vy, vyaw) : -1;}
int32_t SdkSportApi::StopMove() {return impl_->client ? impl_->client->StopMove() : -1;}
int32_t SdkSportApi::StandDown() {return impl_->client ? impl_->client->StandDown() : -1;}
void SdkSportApi::SetStateCallback(StateCallback cb) {impl_->state_cb = std::move(cb);}

}  // namespace go2_leg_bridge
