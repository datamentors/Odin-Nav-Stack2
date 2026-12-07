// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
#include "g1_sonic_nav_bridge/wire.hpp"

#include <cstring>
#include <string>

namespace g1_sonic_nav
{

namespace
{
// Same bytes as json.dumps(header, separators=(",", ":")) in zmq_planner_sender.py.
const char kPlannerHeader[] =
  "{\"v\":1,\"endian\":\"le\",\"count\":1,\"fields\":["
  "{\"name\":\"mode\",\"dtype\":\"i32\",\"shape\":[1]},"
  "{\"name\":\"movement\",\"dtype\":\"f32\",\"shape\":[3]},"
  "{\"name\":\"facing\",\"dtype\":\"f32\",\"shape\":[3]},"
  "{\"name\":\"speed\",\"dtype\":\"f32\",\"shape\":[1]},"
  "{\"name\":\"height\",\"dtype\":\"f32\",\"shape\":[1]}]}";

const char kCommandHeader[] =
  "{\"v\":1,\"endian\":\"le\",\"count\":1,\"fields\":["
  "{\"name\":\"start\",\"dtype\":\"u8\",\"shape\":[1]},"
  "{\"name\":\"stop\",\"dtype\":\"u8\",\"shape\":[1]},"
  "{\"name\":\"planner\",\"dtype\":\"u8\",\"shape\":[1]}]}";

void Append(std::vector<uint8_t> & out, const std::string & topic, const char * header)
{
  out.insert(out.end(), topic.begin(), topic.end());
  const std::size_t n = std::strlen(header);
  out.insert(out.end(), header, header + n);
  out.insert(out.end(), kHeaderSize - n, 0);  // NUL padding up to 1280 bytes
}

template<typename T>
void Put(std::vector<uint8_t> & out, T v)
{
  // The Jetson (aarch64) and x86 are little-endian, as is the header's "endian":"le".
  uint8_t b[sizeof(T)];
  std::memcpy(b, &v, sizeof(T));
  out.insert(out.end(), b, b + sizeof(T));
}
}  // namespace

std::vector<uint8_t> BuildPlannerFrame(const PlannerCommand & c)
{
  std::vector<uint8_t> out;
  out.reserve(7 + kHeaderSize + 36);
  Append(out, "planner", kPlannerHeader);
  Put<int32_t>(out, c.mode);
  for (float v : c.movement) {Put<float>(out, v);}
  for (float v : c.facing) {Put<float>(out, v);}
  Put<float>(out, c.speed);
  Put<float>(out, c.height);
  return out;
}

std::vector<uint8_t> BuildCommandFrame(bool start, bool stop, bool planner)
{
  std::vector<uint8_t> out;
  out.reserve(7 + kHeaderSize + 3);
  Append(out, "command", kCommandHeader);
  Put<uint8_t>(out, start ? 1 : 0);
  Put<uint8_t>(out, stop ? 1 : 0);
  Put<uint8_t>(out, planner ? 1 : 0);
  return out;
}

}  // namespace g1_sonic_nav
