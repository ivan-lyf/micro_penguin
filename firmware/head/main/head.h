// SPDX-License-Identifier: MIT
#pragma once
#include <cstdint>

#include "penguin/brain.h"

namespace head {

// The brain is shared by several tasks. Hold this while using it.
struct BrainLock {
  BrainLock();
  ~BrainLock();
  penguin::Brain* operator->();
};
uint32_t now_ms();

void audio_start();                 // microphone, wake word, phrases, speaker
void vision_start();                // camera and object spotting
void ask_for_picture();             // send one picture to the PC

void pc_start();                    // does nothing until Wi-Fi details are stored
bool pc_connected();
bool pc_send(char type, const void* data, uint32_t len);
void pc_save(const char* ssid, const char* password, const char* address);
void pc_forget();

}  // namespace head
