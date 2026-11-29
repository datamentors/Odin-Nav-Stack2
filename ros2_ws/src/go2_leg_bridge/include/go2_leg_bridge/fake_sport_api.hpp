// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
//
// Fake SportApi for tests: moves nothing, records every call (in memory and, optionally, one line
// per call in a file: "<steady seconds> <call>"), so a test can check what the legs would have got.
#pragma once

#include <chrono>
#include <cstdio>
#include <mutex>
#include <string>
#include <vector>

#include "go2_leg_bridge/sport_api.hpp"

namespace go2_leg_bridge
{

class FakeSportApi : public SportApi
{
public:
  explicit FakeSportApi(const std::string & log_path = "", bool init_ok = true)
  : init_ok_(init_ok)
  {
    if (!log_path.empty()) {
      file_ = std::fopen(log_path.c_str(), "a");
    }
  }
  ~FakeSportApi() override
  {
    if (file_) {std::fclose(file_);}
  }

  bool Init() override {Record("Init"); return init_ok_;}
  int32_t StandUp() override {return Record("StandUp");}
  int32_t BalanceStand() override {return Record("BalanceStand");}
  int32_t FreeWalk() override {return Record("FreeWalk");}
  int32_t FreeAvoid(bool f) override {return Record(std::string("FreeAvoid ") + (f ? "1" : "0"));}
  int32_t ClassicWalk(bool f) override {return Record(std::string("ClassicWalk ") + (f ? "1" : "0"));}
  int32_t Move(float vx, float vy, float vyaw) override
  {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "Move %.3f %.3f %.3f", vx, vy, vyaw);
    return Record(buf);
  }
  int32_t StopMove() override {return Record("StopMove");}
  int32_t StandDown() override {return Record("StandDown");}

  std::vector<std::string> calls() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return calls_;
  }
  int32_t next_ret = 0;  // return code for the following calls (simulate SDK failures)

private:
  int32_t Record(const std::string & call)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    calls_.push_back(call);
    if (file_) {
      const double t = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      std::fprintf(file_, "%.6f %s\n", t, call.c_str());
      std::fflush(file_);
    }
    return next_ret;
  }
  bool init_ok_;
  mutable std::mutex mtx_;
  std::vector<std::string> calls_;
  std::FILE * file_ = nullptr;
};

}  // namespace go2_leg_bridge
