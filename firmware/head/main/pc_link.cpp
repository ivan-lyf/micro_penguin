// SPDX-License-Identifier: MIT
// Optional helper PC on the same Wi-Fi. The penguin works without it.
//
// The penguin calls the PC, never the other way round, so it opens no door on the
// network. Messages are: type (1 byte), length (4 bytes, low first), data.
//   to the PC    'A' 16 kHz 16-bit sound   'J' JPEG picture   'S' status text
//   from the PC  'M' forward m/s, turn rad/s (two floats), milliseconds (uint32)
//                'P' please send a picture
// There is no password or encryption. Use it on a home network you trust.
#include <atomic>
#include <cstring>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "head.h"
#include "lwip/sockets.h"
#include "nvs.h"

namespace head {
namespace {
const char* TAG = "pc";
constexpr int kPort = 5055;
char address[64];
std::atomic<int> sock{-1};
std::atomic<bool> online{false};
SemaphoreHandle_t sending;

void on_wifi(void*, esp_event_base_t base, int32_t id, void*) {
  if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) online = true;
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) esp_wifi_connect();
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) online = false;
}

bool send_all(int s, const void* data, size_t n) {
  auto* p = static_cast<const char*>(data);
  while (n) {
    const int k = send(s, p, n, 0);
    if (k <= 0) return false;
    p += k;
    n -= size_t(k);
  }
  return true;
}
bool read_all(int s, void* data, size_t n) {
  auto* p = static_cast<char*>(data);
  while (n) {
    const int k = recv(s, p, n, 0);
    if (k <= 0) return false;
    p += k;
    n -= size_t(k);
  }
  return true;
}

void pc_task(void*) {
  for (int wait = 0;; vTaskDelay(pdMS_TO_TICKS(3000))) {
    if (!online) {
      if (++wait % 4 == 0) esp_wifi_connect();  // keep trying, gently
      continue;
    }
    sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_port = htons(kPort);
    if (inet_pton(AF_INET, address, &to.sin_addr) != 1) { ESP_LOGE(TAG, "Bad PC address"); break; }
    const int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) continue;
    const timeval limit = {5, 0};
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &limit, sizeof limit);
    const int on = 1, idle = 5, every = 2, times = 3;  // notice a PC that vanished
    setsockopt(s, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof on);
    setsockopt(s, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
    setsockopt(s, IPPROTO_TCP, TCP_KEEPINTVL, &every, sizeof every);
    setsockopt(s, IPPROTO_TCP, TCP_KEEPCNT, &times, sizeof times);
    if (connect(s, reinterpret_cast<sockaddr*>(&to), sizeof to) == 0) {
      ESP_LOGI(TAG, "Connected to the PC");
      sock = s;
      for (;;) {
        char type;
        uint32_t len;
        if (!read_all(s, &type, 1) || !read_all(s, &len, 4)) break;
        if (type == 'M' && len == 12) {
          struct { float forward, turn; uint32_t ms; } m;
          if (!read_all(s, &m, sizeof m)) break;
          BrainLock()->on_remote(m.forward, m.turn, m.ms, now_ms());
        } else if (type == 'P' && len == 0) {
          ask_for_picture();
        } else {
          ESP_LOGW(TAG, "Message not understood");
          break;
        }
      }
      xSemaphoreTake(sending, portMAX_DELAY);  // nobody may be using it when it closes
      sock = -1;
      xSemaphoreGive(sending);
      ESP_LOGI(TAG, "PC disconnected");
    }
    close(s);
  }
  vTaskDelete(nullptr);
}
}  // namespace

bool pc_connected() { return sock >= 0; }

bool pc_send(char type, const void* data, uint32_t len) {
  if (!pc_connected()) return false;
  xSemaphoreTake(sending, portMAX_DELAY);
  const int s = sock;
  const bool ok = s >= 0 && send_all(s, &type, 1) && send_all(s, &len, 4) && send_all(s, data, len);
  if (!ok && s >= 0) shutdown(s, SHUT_RDWR);  // half a message would confuse the PC
  xSemaphoreGive(sending);
  return ok;
}

void pc_save(const char* ssid, const char* password, const char* pc) {
  nvs_handle_t h;
  if (nvs_open("pc", NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_str(h, "ssid", ssid);
  nvs_set_str(h, "pass", password);
  nvs_set_str(h, "addr", pc);
  nvs_commit(h);
  nvs_close(h);
}

void pc_forget() {
  nvs_handle_t h;
  if (nvs_open("pc", NVS_READWRITE, &h) != ESP_OK) return;
  nvs_erase_all(h);
  nvs_commit(h);
  nvs_close(h);
}

void pc_start() {
  nvs_handle_t h;
  wifi_config_t w = {};
  size_t a = sizeof w.sta.ssid, b = sizeof w.sta.password, c = sizeof address;
  if (nvs_open("pc", NVS_READONLY, &h) != ESP_OK) return;
  const bool ok = nvs_get_str(h, "ssid", reinterpret_cast<char*>(w.sta.ssid), &a) == ESP_OK &&
                  nvs_get_str(h, "pass", reinterpret_cast<char*>(w.sta.password), &b) == ESP_OK &&
                  nvs_get_str(h, "addr", address, &c) == ESP_OK;
  nvs_close(h);
  if (!ok) return;
  sending = xSemaphoreCreateMutex();
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_sta();
  const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init));
  ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, nullptr));
  ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi, nullptr));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &w));
  ESP_ERROR_CHECK(esp_wifi_start());
  xTaskCreatePinnedToCore(pc_task, "pc", 4096, nullptr, 4, nullptr, 0);
}

}  // namespace head
