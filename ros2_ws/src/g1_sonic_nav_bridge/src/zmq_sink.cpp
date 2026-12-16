// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
#include "g1_sonic_nav_bridge/frame_sink.hpp"

#ifdef G1_NAV_HAVE_ZMQ
#include <zmq.h>
#endif

namespace g1_sonic_nav
{

#ifdef G1_NAV_HAVE_ZMQ
namespace
{
class ZmqSink : public FrameSink
{
public:
  ~ZmqSink() override
  {
    if (sock_) {zmq_close(sock_);}
    if (ctx_) {zmq_ctx_term(ctx_);}
  }

  bool Open(ZmqKind kind, const std::string & endpoint, std::string * error)
  {
    ctx_ = zmq_ctx_new();
    if (!ctx_) {
      *error = "zmq_ctx_new failed";
      return false;
    }
    sock_ = zmq_socket(ctx_, kind == ZmqKind::kPub ? ZMQ_PUB : ZMQ_PUSH);
    if (!sock_) {
      *error = "zmq_socket failed";
      return false;
    }
    const int linger = 0;
    const int hwm = 2;   // a stale planner frame must never be replayed after a stall
    zmq_setsockopt(sock_, ZMQ_LINGER, &linger, sizeof linger);
    zmq_setsockopt(sock_, ZMQ_SNDHWM, &hwm, sizeof hwm);
    const int rc = kind == ZmqKind::kPub ? zmq_bind(sock_, endpoint.c_str()) :
      zmq_connect(sock_, endpoint.c_str());
    if (rc != 0) {
      *error = std::string(kind == ZmqKind::kPub ? "bind " : "connect ") + endpoint + ": " +
        zmq_strerror(zmq_errno());
      return false;
    }
    return true;
  }

  bool Send(const std::vector<uint8_t> & frame) override
  {
    return zmq_send(sock_, frame.data(), frame.size(), ZMQ_DONTWAIT) == static_cast<int>(frame.size());
  }

private:
  void * ctx_ = nullptr;
  void * sock_ = nullptr;
};
}  // namespace

std::unique_ptr<FrameSink> MakeZmqSink(ZmqKind kind, const std::string & endpoint, std::string * error)
{
  auto s = std::make_unique<ZmqSink>();
  if (!s->Open(kind, endpoint, error)) {return nullptr;}
  return s;
}
#else
std::unique_ptr<FrameSink> MakeZmqSink(ZmqKind, const std::string &, std::string * error)
{
  *error = "built without libzmq (install libzmq3-dev and rebuild)";
  return nullptr;
}
#endif

}  // namespace g1_sonic_nav
