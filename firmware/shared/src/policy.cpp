// SPDX-License-Identifier: MIT
#include "penguin/policy.h"

#include <cmath>
#include <cstring>

#include "penguin/crc.h"

namespace penguin {
namespace {
bool finite(const float* p, size_t n) {
  for (size_t i = 0; i < n; ++i)
    if (!std::isfinite(p[i])) return false;
  return true;
}
float clip(float v, float m) { return v > m ? m : v < -m ? -m : v; }
}  // namespace

const char* Policy::load(const uint8_t* data, size_t size) {
  layers_ = 0;
  if (reinterpret_cast<uintptr_t>(data) % 4) return "data is not aligned";
  if (size < 24 || memcmp(data, "PGPL", 4)) return "not a policy file";
  uint16_t h[6];
  memcpy(h, data + 4, sizeof h);
  if (h[0] != 1) return "unknown version";
  if (h[1] != inputs_ || h[2] != outputs_) return "wrong number of inputs or outputs";
  if (h[3] < 1 || h[3] > kMaxLayers) return "wrong number of layers";
  if (h[4] > 2) return "unknown activation";
  if (h[5] > 1) return "unknown mark";

  // Walk through the file, checking every size. The partition may be larger than
  // the file, so the end is found from the layers.
  size_t at = 16;
  auto take = [&](size_t n) -> const float* {
    if (n > (size - at) / 4) return nullptr;
    const float* p = reinterpret_cast<const float*>(data + at);
    at += 4 * n;
    return p;
  };
  const float* head = take(1 + 2 * outputs_ + 2 * inputs_);
  if (!head) return "file is cut short";
  Layer ls[kMaxLayers];
  int width = inputs_;
  for (int i = 0; i < h[3]; ++i) {
    if (size - at < 4) return "file is cut short";
    uint16_t d[2];
    memcpy(d, data + at, 4);
    at += 4;
    if (d[0] != width || d[1] < 1 || d[1] > kMaxWidth) return "layer sizes don't match";
    ls[i] = {d[0], d[1], take(size_t(d[0]) * d[1]), nullptr};
    ls[i].b = take(d[1]);
    if (!ls[i].w || !ls[i].b) return "file is cut short";
    width = d[1];
  }
  if (width != outputs_) return "layer sizes don't match";
  const float* test = take(inputs_ + outputs_);
  if (!test || size - at < 4) return "file is cut short";
  uint32_t want;
  memcpy(&want, data + at, 4);
  if (crc32(data, at) != want) return "checksum is wrong";
  if (!finite(head, 1 + 2 * outputs_ + 2 * inputs_)) return "bad number in the header";
  gait_hz_ = head[0];
  scale_ = head + 1;
  pose_ = scale_ + outputs_;
  mean_ = pose_ + outputs_;
  std_ = mean_ + inputs_;
  if (gait_hz_ < 0 || gait_hz_ > 5) return "gait frequency is out of range";
  for (int i = 0; i < inputs_; ++i)
    if (std_[i] < 1e-6f) return "a normalisation value is zero";
  memcpy(layer_, ls, sizeof ls);
  activation_ = h[4];
  cleared_ = h[5] == 1;
  layers_ = h[3];

  // The training computer stored one worked example. We must get the same answer.
  float out[kMoveAct];
  bool same = run(test, out);
  for (int i = 0; same && i < outputs_; ++i)
    same = std::fabs(out[i] - test[inputs_ + i]) < 1e-3f;
  if (!same) {
    layers_ = 0;
    return "worked example gave a different answer";
  }
  return nullptr;
}

bool Policy::run(const float* obs, float* act) const {
  if (!ok()) return false;
  const float* x = buf_[0];
  for (int i = 0; i < inputs_; ++i) buf_[0][i] = clip((obs[i] - mean_[i]) / std_[i], 5.f);
  for (int l = 0; l < layers_; ++l) {
    const Layer& L = layer_[l];
    float* y = buf_[(l + 1) & 1];
    for (int o = 0; o < L.out; ++o) {
      const float* w = L.w + size_t(o) * L.in;
      float s = L.b[o];
      for (int i = 0; i < L.in; ++i) s += w[i] * x[i];
      if (l + 1 < layers_)
        s = activation_ == 0 ? tanhf(s)
          : activation_ == 1 ? (s > 0 ? s : expm1f(s))
                             : (s > 0 ? s : 0.f);
      y[o] = s;
    }
    x = y;
  }
  if (!finite(x, outputs_)) return false;
  for (int i = 0; i < outputs_; ++i) act[i] = clip(x[i], 1.f);
  return true;
}

}  // namespace penguin
