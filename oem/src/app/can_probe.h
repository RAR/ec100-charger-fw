// oem/src/app/can_probe.h: a one-shot look for modules at any address (HR 134, firmware 3.15). The rectifier drivers
// only ever ask addresses 1 and 2, so a module that came up on another address looks the same as a dead one. The
// probe sends one read of the slot ID register (0x0006) to address 0, which every module answers
// (docs/history/notes/register-map.md), and keeps who replied. It reads only: no module setting is touched.
#pragma once
#include <cstdint>

#include "app/can_port.h"
#include "nasn_rectifier/nasn_protocol.h"

namespace oem {

constexpr uint16_t PROBE_REG = 0x0006;        // info: slot ID (top pin, bottom pin)
constexpr uint32_t PROBE_QUEUE_MS = 2000;     // give up if the TX queue never takes the request
constexpr uint32_t PROBE_LISTEN_MS = 1000;    // replies are collected this long after the request was queued
constexpr int PROBE_REPLIES = 3;              // replies kept (the charger has two slots)

class CanProbe {
 public:
  struct Reply {
    uint8_t addr;   // the address in the reply's ID
    uint16_t slot;  // the first two value bytes: top pin, bottom pin
  };

  explicit CanProbe(CanPort &can) : can_(can) {}

  // Start a probe; the results of the last one are dropped. A probe already under way starts again.
  void request(uint32_t now) {
    state_ = State::QUEUING;
    since_ = now;
    count_ = 0;
    ran_ = true;
  }

  // Call every main-loop pass.
  void loop(uint32_t now) {
    if (state_ == State::QUEUING) {
      if (can_.send(nasn::read_id(0), nasn::read_request(PROBE_REG).data())) {
        state_ = State::LISTENING;
        since_ = now;
      } else if (now - since_ >= PROBE_QUEUE_MS) {
        state_ = State::IDLE;
      }
    } else if (state_ == State::LISTENING && now - since_ >= PROBE_LISTEN_MS) {
      state_ = State::IDLE;
    }
  }

  // Every received frame. Only good slot ID replies during the listening window count.
  void on_frame(const CanFrame &f) {
    if (state_ != State::LISTENING) return;
    const auto reply = nasn::parse_reply(f.id, true, f.data, f.len);
    if (!reply || reply->cmd != nasn::CMD_READ || reply->reg != PROBE_REG || reply->status != 0) return;
    if (count_ < PROBE_REPLIES) replies_[count_] = {reply->addr, uint16_t(reply->value >> 32)};
    if (count_ < 0xFFFE) count_++;
  }

  bool ran() const { return ran_; }                       // a probe was asked for since boot
  bool busy() const { return state_ != State::IDLE; }
  uint16_t count() const { return count_; }               // replies to the last probe, also those not kept
  const Reply &reply(int i) const { return replies_[i]; }  // valid for i < min(count(), PROBE_REPLIES)

 private:
  enum class State : uint8_t { IDLE, QUEUING, LISTENING };

  CanPort &can_;
  State state_ = State::IDLE;
  uint32_t since_ = 0;
  uint16_t count_ = 0;
  bool ran_ = false;
  Reply replies_[PROBE_REPLIES] = {};
};

}  // namespace oem
