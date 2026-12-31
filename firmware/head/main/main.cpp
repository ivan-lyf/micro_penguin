// SPDX-License-Identifier: MIT
// Head chip: hear, see, chirp, and tell the body chip what to do.
// If this program crashes, the body chip stops walking and keeps the penguin upright.
#include <cstdio>
#include <cstring>

#include "driver/uart.h"
#include "esp_console.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "head.h"
#include "nvs_flash.h"
#include "penguin_config.h"

using namespace penguin;

namespace head {
namespace {
Brain brain;
SemaphoreHandle_t brain_mutex;
}  // namespace
BrainLock::BrainLock() { xSemaphoreTake(brain_mutex, portMAX_DELAY); }
BrainLock::~BrainLock() { xSemaphoreGive(brain_mutex); }
Brain* BrainLock::operator->() { return &brain; }
uint32_t now_ms() { return uint32_t(esp_timer_get_time() / 1000); }

namespace {
constexpr uart_port_t kUart = UART_NUM_1;
Status last_status;
uint32_t last_status_at;

void body_task(void*) {
  LinkParser parser;
  uint32_t sent = 0, told = 0;
  for (;;) {
    uint8_t b[64];
    const int n = uart_read_bytes(kUart, b, sizeof b, pdMS_TO_TICKS(10));
    for (int i = 0; i < n; ++i)
      if (parser.feed(b[i]) == LinkParser::kStatus) {
        last_status = parser.status();
        last_status_at = now_ms();
        BrainLock()->on_status(last_status, last_status_at);
      }
    if (now_ms() - sent >= 100) {
      sent = now_ms();
      const Command c = BrainLock()->tick(sent);
      uint8_t m[kLinkMax];
      uart_write_bytes(kUart, m, encode(c, m));
    }
    if (pc_connected() && now_ms() - told >= 1000) {
      told = now_ms();
      char t[128];
      const int k = snprintf(t, sizeof t, "{\"state\":%d,\"faults\":%u,\"volts\":%.2f,\"hottest\":%.0f}",
                             int(last_status.state), unsigned(last_status.faults),
                             double(last_status.volts), double(last_status.hottest));
      pc_send('S', t, uint32_t(k));
    }
  }
}

int cmd_say(int n, char** a) {
  char text[64] = "";
  for (int i = 1; i < n; ++i) {
    if (i > 1) strlcat(text, " ", sizeof text);
    strlcat(text, a[i], sizeof text);
  }
  for (int i = 0; i < kNumPhrases; ++i)
    if (!strcmp(text, kPhrases[i].text)) {
      BrainLock()->on_phrase(kPhrases[i].id, now_ms());
      return 0;
    }
  printf("Phrases:\n");
  for (int i = 0; i < kNumPhrases; ++i) printf("  %s\n", kPhrases[i].text);
  return 1;
}
int cmd_status(int, char**) {
  const uint32_t ago = now_ms() - last_status_at;
  if (last_status_at) printf("body chip: state %d, problems 0x%x, %.2f V, heard %u ms ago\n", int(last_status.state),
                             unsigned(last_status.faults), double(last_status.volts), unsigned(ago));
  else printf("body chip: nothing heard yet\n");
  printf("PC: %s\n", pc_connected() ? "connected" : "not connected");
  printf("free memory: %u KB inside, %u KB outside\n", unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
         unsigned(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
  return 0;
}
int cmd_pc(int n, char** a) {
  if (n == 2 && !strcmp(a[1], "off")) pc_forget();
  else if (n == 4) pc_save(a[1], a[2], a[3]);
  else { printf("pc <wifi name> <wifi password> <PC's IP address>, or: pc off\n"); return 1; }
  printf("Saved. Restarting.\n");
  esp_restart();
}

void start_console() {
  esp_console_repl_t* repl;
  esp_console_repl_config_t rc = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
  rc.prompt = "head>";
  rc.max_history_len = 1;  // the Wi-Fi password is typed here
  esp_console_dev_usb_serial_jtag_config_t dc = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&dc, &rc, &repl));
  const struct { const char *name, *help; esp_console_cmd_func_t fn; } list[] = {
      {"say", "Act as if a phrase was heard, for example: say stand up", cmd_say},
      {"status", "Show the body chip, PC link and memory", cmd_status},
      {"pc", "Set up the optional PC link, or: pc off", cmd_pc}};
  for (const auto& c : list) {
    esp_console_cmd_t d = {};
    d.command = c.name;
    d.help = c.help;
    d.func = c.fn;
    ESP_ERROR_CHECK(esp_console_cmd_register(&d));
  }
  ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
}  // namespace
}  // namespace head

extern "C" void app_main() {
  using namespace head;
  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    e = nvs_flash_init();
  }
  ESP_ERROR_CHECK(e);
  brain_mutex = xSemaphoreCreateMutex();

  uart_config_t c = {};
  c.baud_rate = cfg::kLinkBaud;
  c.data_bits = UART_DATA_8_BITS;
  c.stop_bits = UART_STOP_BITS_1;
  c.source_clk = UART_SCLK_DEFAULT;
  ESP_ERROR_CHECK(uart_driver_install(kUart, 512, 0, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(kUart, &c));
  ESP_ERROR_CHECK(uart_set_pin(kUart, cfg::head::kLinkTx, cfg::head::kLinkRx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

  xTaskCreatePinnedToCore(body_task, "body", 4096, nullptr, 9, nullptr, 0);
  vision_start();  // before audio, because the camera needs memory inside the chip
  audio_start();
  pc_start();
  start_console();
}
