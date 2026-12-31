// SPDX-License-Identifier: MIT
// Microphone to words, and recorded lines or chirps to speaker.
//
//   microphone -> clean-up (AFE) -> wake word (WakeNet) -> phrase (MultiNet) -> brain
//
// All of it runs on this chip. Nothing is recorded or sent anywhere unless a PC has
// been set up, and then only what was said after the wake word if no phrase matched.
#include <atomic>
#include <cstring>

#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"
#include "esp_afe_sr_models.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "head.h"
#include "model_path.h"
#include "penguin_config.h"

using namespace penguin;
namespace pin = cfg::head;

namespace head {
namespace {
const char* TAG = "audio";
constexpr int kRate = 16000, kListenMs = 6000;
i2s_chan_handle_t mic, speaker;
const esp_afe_sr_iface_t* afe;
esp_afe_sr_data_t* afe_data;
std::atomic<uint32_t> deaf_until{0};  // ignore the microphone while we make a sound

void i2s_setup() {
  i2s_chan_config_t mc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  ESP_ERROR_CHECK(i2s_new_channel(&mc, nullptr, &mic));
  i2s_pdm_rx_config_t m = {
      .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(kRate),
      .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
      .gpio_cfg = {.clk = gpio_num_t(pin::kMicClk), .din = gpio_num_t(pin::kMicData),
                   .invert_flags = {.clk_inv = false}}};
  ESP_ERROR_CHECK(i2s_channel_init_pdm_rx_mode(mic, &m));
  ESP_ERROR_CHECK(i2s_channel_enable(mic));

  i2s_chan_config_t sc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  sc.auto_clear = true;  // silence, not a buzz, if we are ever late
  ESP_ERROR_CHECK(i2s_new_channel(&sc, &speaker, nullptr));
  i2s_std_config_t s = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(kRate),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
      .gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = gpio_num_t(pin::kAmpBclk),
                   .ws = gpio_num_t(pin::kAmpLrc), .dout = gpio_num_t(pin::kAmpDin),
                   .din = I2S_GPIO_UNUSED, .invert_flags = {}}};
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(speaker, &s));
}

extern const uint8_t voice_start[] asm("_binary_voice_bin_start");
extern const uint8_t voice_end[] asm("_binary_voice_bin_end");

void speaker_task(void*) {
  Chirper chirper;
  Voice voice;
  if (!voice.load(voice_start, voice_end - voice_start)) ESP_LOGW(TAG, "Voice file is damaged. Chirping instead.");
  int16_t mono[160], both[320];
  for (;;) {
    const Sound s = BrainLock()->next_sound();
    if (s == Sound::kNone) { vTaskDelay(pdMS_TO_TICKS(30)); continue; }
    const bool spoken = voice.start(s);
    if (!spoken) chirper.start(s);
    if (!spoken && !chirper.playing()) continue;
    deaf_until = now_ms() + 1000;
    i2s_channel_enable(speaker);
    // A little silence at the end, so the last note leaves the buffers.
    for (int tail = 0; tail < 12; tail += !(spoken ? voice.playing() : chirper.playing())) {
      deaf_until = now_ms() + 1000;
      if (spoken) voice.fill(mono, 160, cfg::kVoiceVolume);
      else chirper.fill(mono, 160, cfg::kSpeakerVolume);
      for (int i = 0; i < 160; ++i) both[2 * i] = both[2 * i + 1] = mono[i];
      size_t done;
      i2s_channel_write(speaker, both, sizeof both, &done, 1000);
    }
    i2s_channel_disable(speaker);
    deaf_until = now_ms() + 200;  // let the echo in the shell die away
  }
}

void mic_task(void*) {
  const int n = afe->get_feed_chunksize(afe_data) * afe->get_feed_channel_num(afe_data);
  auto* buf = static_cast<int16_t*>(malloc(n * sizeof(int16_t)));
  for (;;) {
    size_t got = 0;
    if (i2s_channel_read(mic, buf, n * sizeof(int16_t), &got, 1000) != ESP_OK) continue;
    if (int32_t(deaf_until - now_ms()) > 0) memset(buf, 0, n * sizeof(int16_t));
    afe->feed(afe_data, buf);
  }
}

void listen_task(void* arg) {
  auto* models = static_cast<srmodel_list_t*>(arg);
  char* name = esp_srmodel_filter(models, ESP_MN_PREFIX, ESP_MN_ENGLISH);
  if (!name) { ESP_LOGE(TAG, "No phrase model in flash"); vTaskDelete(nullptr); return; }
  esp_mn_iface_t* mn = esp_mn_handle_from_name(name);
  model_iface_data_t* model = mn->create(name, kListenMs);
  esp_mn_commands_alloc(mn, model);
  esp_mn_commands_clear();
  for (int i = 0; i < kNumPhrases; ++i) esp_mn_commands_add(int(kPhrases[i].id), kPhrases[i].text);
  if (esp_mn_error_t* bad = esp_mn_commands_update())
    for (int i = 0; i < bad->num; ++i) ESP_LOGE(TAG, "Phrase not accepted: %s", bad->phrases[i]->string);
  const int chunk = afe->get_fetch_chunksize(afe_data);
  if (mn->get_samp_chunksize(model) != chunk) {
    ESP_LOGE(TAG, "The two speech models use different block sizes");
    vTaskDelete(nullptr);
    return;
  }
  // What was said after the wake word, in case the PC should have a go at it.
  constexpr int kMaxHeard = kRate * (kListenMs + 1000) / 1000;
  auto* heard = static_cast<int16_t*>(heap_caps_malloc(kMaxHeard * 2, MALLOC_CAP_SPIRAM));
  int heard_n = 0;
  bool awake = false, overhearing = false;
  ESP_LOGI(TAG, "Listening for: Hi ESP");
  for (;;) {
    afe_fetch_result_t* r = afe->fetch(afe_data);
    if (!r || r->ret_value == ESP_FAIL) continue;
    if (r->wakeup_state == WAKENET_DETECTED) {
      BrainLock()->on_wake(now_ms());
      mn->clean(model);
      awake = true;
      overhearing = false;
      heard_n = 0;
    }
    // While walking, "stop" works without the wake word. Nothing else does.
    if (!awake) {
      const bool want = BrainLock()->always_listen();
      if (want && !overhearing) mn->clean(model);
      overhearing = want;
      if (!want) continue;
    }
    if (awake && heard && heard_n + chunk <= kMaxHeard) {
      memcpy(heard + heard_n, r->data, chunk * 2);
      heard_n += chunk;
    }
    const esp_mn_state_t st = mn->detect(model, r->data);
    if (st == ESP_MN_STATE_DETECTED) {
      const esp_mn_results_t* res = mn->get_results(model);
      const Phrase p = res->num > 0 ? Phrase(res->command_id[0]) : Phrase::kNone;
      if (p > Phrase::kNone && p < Phrase::kCount && (awake || p == Phrase::kStop)) {
        ESP_LOGI(TAG, "Heard \"%s\" (%.2f)", res->string, double(res->prob[0]));
        BrainLock()->on_phrase(p, now_ms());
        awake = false;
      }
      mn->clean(model);
      overhearing = false;
    } else if (st == ESP_MN_STATE_TIMEOUT) {
      if (awake && !(pc_connected() && heard && pc_send('A', heard, heard_n * 2)))
        BrainLock()->on_not_understood(now_ms());
      awake = overhearing = false;
      mn->clean(model);
    }
  }
}
}  // namespace

void audio_start() {
  i2s_setup();
  xTaskCreatePinnedToCore(speaker_task, "speaker", 4096, nullptr, 7, nullptr, 0);

  srmodel_list_t* models = esp_srmodel_init("model");
  afe_config_t* c = models ? afe_config_init("M", models, AFE_TYPE_SR, AFE_MODE_LOW_COST) : nullptr;
  if (!c) { ESP_LOGE(TAG, "Speech models are missing. Flash the whole project."); return; }
  c->memory_alloc_mode = AFE_MEMORY_ALLOC_MORE_PSRAM;
  afe = esp_afe_handle_from_config(c);
  afe_data = afe ? afe->create_from_config(c) : nullptr;
  afe_config_free(c);
  if (!afe_data) { ESP_LOGE(TAG, "Could not start speech recognition"); return; }
  xTaskCreatePinnedToCore(mic_task, "mic", 4096, nullptr, 8, nullptr, 0);
  xTaskCreatePinnedToCore(listen_task, "listen", 8192, models, 6, nullptr, 1);
}

}  // namespace head
