// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
//
// Where finished SONIC frames go. The core never knows: demo mode feeds the motion server's relay
// (ZMQ PUSH, the motion server republishes on its :5556 PUB, the single `command`/`planner` owner);
// the MuJoCo sim and a later ardia-mode adapter can bind a PUB themselves.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace g1_sonic_nav
{

class FrameSink
{
public:
  virtual ~FrameSink() = default;
  // Non-blocking. Returns false when the frame could not be handed over (no peer, queue full).
  virtual bool Send(const std::vector<uint8_t> & frame) = 0;
};

// Keeps the frames in memory (tests, dry runs).
class RecordingSink : public FrameSink
{
public:
  bool Send(const std::vector<uint8_t> & frame) override
  {
    frames.push_back(frame);
    return true;
  }
  std::vector<std::vector<uint8_t>> frames;
};

enum class ZmqKind
{
  kPush,  // connect(endpoint): relay into the motion server (demo mode)
  kPub,   // bind(endpoint): SONIC (or the sim) connects as SUB
};

// nullptr (and *error set) when built without libzmq or the socket could not be set up.
std::unique_ptr<FrameSink> MakeZmqSink(ZmqKind kind, const std::string & endpoint, std::string * error);

}  // namespace g1_sonic_nav
