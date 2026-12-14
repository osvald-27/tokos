#include "virtual_motion.h"

#include <math.h>

namespace tokos {

VirtualMotion::VirtualMotion() : head_(0), count_(0), has_current_(false) {
  for (int i = 0; i < 4; i++) pos_[i] = plan_[i] = 0.0f;
  current_.feed_mm_s = 0.0f;
  for (int i = 0; i < 4; i++) current_.target[i] = 0.0f;
}

bool VirtualMotion::enqueue(const Move& m) {
  if (queue_full()) return false;
  enqueue_force(m);
  return true;
}

void VirtualMotion::enqueue_force(const Move& m) {
  uint8_t slot = (uint8_t)((head_ + count_) % kDepth);
  if (count_ >= kDepth) {  // internal moves may replace the newest slot
    slot = (uint8_t)((head_ + count_ - 1) % kDepth);
  } else {
    count_++;
  }
  queue_[slot] = m;
  for (int i = 0; i < 4; i++) plan_[i] = m.target[i];
}

void VirtualMotion::quickstop() {
  count_ = 0;
  has_current_ = false;
  for (int i = 0; i < 4; i++) plan_[i] = pos_[i];
}

void VirtualMotion::set_position(const float p[4]) {
  for (int i = 0; i < 4; i++) pos_[i] = plan_[i] = p[i];
}

void VirtualMotion::advance(float dt_s) {
  while (dt_s > 1e-6f) {
    if (!has_current_) {
      if (count_ == 0) return;
      current_ = queue_[head_];
      head_ = (uint8_t)((head_ + 1) % kDepth);
      count_--;
      has_current_ = true;
    }
    float dx = current_.target[0] - pos_[0];
    float dy = current_.target[1] - pos_[1];
    float dz = current_.target[2] - pos_[2];
    float de = fabsf(current_.target[3] - pos_[3]);
    float dxyz = sqrtf(dx * dx + dy * dy + dz * dz);
    float length = dxyz > 1e-6f ? dxyz : de;
    float feed = current_.feed_mm_s > 1e-3f ? current_.feed_mm_s : 1e-3f;
    if (length <= 1e-6f) {
      for (int i = 0; i < 4; i++) pos_[i] = current_.target[i];
      has_current_ = false;
      continue;
    }
    float need = length / feed;
    if (need <= dt_s) {
      for (int i = 0; i < 4; i++) pos_[i] = current_.target[i];
      has_current_ = false;
      dt_s -= need;
    } else {
      float frac = (feed * dt_s) / length;
      for (int i = 0; i < 4; i++) pos_[i] += (current_.target[i] - pos_[i]) * frac;
      dt_s = 0.0f;
    }
  }
}

}  // namespace tokos
