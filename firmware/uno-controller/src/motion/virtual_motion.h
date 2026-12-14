#pragma once
// There are no motors yet. Moves are virtual: the position follows the requested feed rate so the
// ESP32, the bridge and Gazebo can all see motion. Version 1 has constant speed and no acceleration.
#include <stdint.h>

namespace tokos {

struct Move {
  float target[4];  // X Y Z E in millimetres
  float feed_mm_s;
};

class VirtualMotion {
 public:
  static const uint8_t kDepth = 2;

  VirtualMotion();
  bool queue_full() const { return count_ >= kDepth; }
  bool idle() const { return !has_current_ && count_ == 0; }
  bool enqueue(const Move& m);  // false if full
  void enqueue_force(const Move& m);
  void quickstop();
  void advance(float dt_s);
  const float* position() const { return pos_; }
  const float* planned() const { return plan_; }
  void set_position(const float p[4]);

 private:
  float pos_[4];
  float plan_[4];
  Move queue_[kDepth];
  uint8_t head_, count_;
  Move current_;
  bool has_current_;
};

}  // namespace tokos
