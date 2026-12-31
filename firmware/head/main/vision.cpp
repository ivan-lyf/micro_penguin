// SPDX-License-Identifier: MIT
// Camera to "a person, slightly to the left".
//
// People are found by a small neural network from Espressif. The red ball is found
// by its colour. The camera only does work when the brain is looking for something.
#include <atomic>

#include "esp_camera.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "head.h"
#include "pedestrian_detect.hpp"
#include "penguin_config.h"

using namespace penguin;
namespace pin = cfg::head;

namespace head {
namespace {
const char* TAG = "vision";
std::atomic<bool> picture_wanted{false};

Sighting find_person(PedestrianDetect* net, const camera_fb_t* fb) {
  dl::image::img_t img = {};
  img.data = fb->buf;
  img.width = uint16_t(fb->width);
  img.height = uint16_t(fb->height);
  img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565BE;
  Sighting best;
  for (const auto& r : net->run(img)) {
    const float size = float(r.box[3] - r.box[1]) / float(fb->height);
    if (size <= best.size) continue;  // follow the nearest one
    best.what = Sighting::kPerson;
    best.size = size;
    best.x = float(r.box[0] + r.box[2]) / float(fb->width) - 1.f;
  }
  return best;
}

void vision_task(void*) {
  auto* net = new PedestrianDetect();
  for (;;) {
    const auto want = BrainLock()->looking_for();
    const bool picture = picture_wanted.exchange(false);
    if (want == Sighting::kNothing && !picture) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { ESP_LOGW(TAG, "No picture"); vTaskDelay(pdMS_TO_TICKS(500)); continue; }
    if (picture) {
      uint8_t* jpg = nullptr;
      size_t len = 0;
      if (frame2jpg(fb, 60, &jpg, &len)) pc_send('J', jpg, uint32_t(len));
      free(jpg);
    }
    Sighting s;
    if (want == Sighting::kPerson) s = find_person(net, fb);
    if (want == Sighting::kBall) s = find_red_ball(fb->buf, int(fb->width), int(fb->height));
    esp_camera_fb_return(fb);
    if (s.what != Sighting::kNothing) BrainLock()->on_sighting(s, now_ms());
    vTaskDelay(pdMS_TO_TICKS(20));  // leave time for the voice
  }
}
}  // namespace

void ask_for_picture() { picture_wanted = true; }

void vision_start() {
  camera_config_t c = {};
  c.pin_pwdn = c.pin_reset = -1;
  c.pin_xclk = pin::kCamXclk;
  c.pin_sccb_sda = pin::kCamSda;
  c.pin_sccb_scl = pin::kCamScl;
  c.pin_d0 = pin::kCamD[0]; c.pin_d1 = pin::kCamD[1]; c.pin_d2 = pin::kCamD[2]; c.pin_d3 = pin::kCamD[3];
  c.pin_d4 = pin::kCamD[4]; c.pin_d5 = pin::kCamD[5]; c.pin_d6 = pin::kCamD[6]; c.pin_d7 = pin::kCamD[7];
  c.pin_vsync = pin::kCamVsync;
  c.pin_href = pin::kCamHref;
  c.pin_pclk = pin::kCamPclk;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size = FRAMESIZE_QVGA;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;  // the newest picture, never a queue of old ones
  if (esp_camera_init(&c) != ESP_OK) {
    ESP_LOGE(TAG, "Camera not found. Voice still works.");
    return;
  }
  xTaskCreatePinnedToCore(vision_task, "vision", 12288, nullptr, 3, nullptr, 1);
}

}  // namespace head
