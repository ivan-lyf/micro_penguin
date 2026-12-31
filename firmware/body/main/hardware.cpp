// SPDX-License-Identifier: MIT
#include "hardware.h"

#include <cmath>
#include <cstring>
#include <initializer_list>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "penguin_config.h"

using namespace penguin;
namespace pin = cfg::body;

namespace hw {
namespace {
const char* TAG = "hw";
constexpr uart_port_t kServoUart = UART_NUM_1, kLinkUart = UART_NUM_2;
i2c_master_bus_handle_t i2c_bus;
i2c_master_dev_handle_t imu;
adc_oneshot_unit_handle_t adc;
adc_cali_handle_t adc_cali;

void uart_setup(uart_port_t port, int baud, int tx, int rx) {
  uart_config_t c = {};
  c.baud_rate = baud;
  c.data_bits = UART_DATA_8_BITS;
  c.parity = UART_PARITY_DISABLE;
  c.stop_bits = UART_STOP_BITS_1;
  c.source_clk = UART_SCLK_DEFAULT;
  ESP_ERROR_CHECK(uart_driver_install(port, 512, 0, 0, nullptr, 0));
  ESP_ERROR_CHECK(uart_param_config(port, &c));
  ESP_ERROR_CHECK(uart_set_pin(port, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
  ESP_ERROR_CHECK(gpio_set_pull_mode(gpio_num_t(rx), GPIO_PULLUP_ONLY));
}

// Sends one message, and removes our own echo from the one-wire bus.
bool send(const uint8_t* p, size_t n) {
  uart_flush_input(kServoUart);
  uart_write_bytes(kServoUart, p, n);
  if (!cfg::kServoBusEcho) return uart_wait_tx_done(kServoUart, pdMS_TO_TICKS(4)) == ESP_OK;
  uint8_t echo[scs::kMaxPacket];
  const int got = uart_read_bytes(kServoUart, echo, n, pdMS_TO_TICKS(4));
  return got == int(n) && !memcmp(echo, p, n);  // a mismatch means a bus fault
}

bool transact(const uint8_t* p, size_t n, uint8_t* reply, size_t want) {
  if (!send(p, n)) return false;
  return uart_read_bytes(kServoUart, reply, want, pdMS_TO_TICKS(3)) == int(want);
}

bool imu_write(uint8_t reg, uint8_t v) {
  const uint8_t b[2] = {reg, v};
  return i2c_master_transmit(imu, b, 2, 5) == ESP_OK;
}
}  // namespace

void power_pin_off() {
  const auto p = gpio_num_t(pin::kServoPower);
  gpio_set_level(p, 0);
  gpio_config_t c = {};
  c.pin_bit_mask = 1ULL << p;
  c.mode = GPIO_MODE_OUTPUT;
  c.pull_down_en = GPIO_PULLDOWN_ENABLE;
  gpio_config(&c);
  gpio_set_level(p, 0);
}

void servo_power(bool on) { gpio_set_level(gpio_num_t(pin::kServoPower), on); }

void init() {
  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    e = nvs_flash_init();
  }
  ESP_ERROR_CHECK(e);
  uart_setup(kServoUart, cfg::kServoBaud, pin::kServoTx, pin::kServoRx);
  // Hand over every byte at once. The default waits for 120, or a pause.
  ESP_ERROR_CHECK(uart_set_rx_full_threshold(kServoUart, 1));
  uart_setup(kLinkUart, cfg::kLinkBaud, pin::kLinkTx, pin::kLinkRx);

  adc_oneshot_unit_init_cfg_t u = {};
  u.unit_id = ADC_UNIT_1;
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&u, &adc));
  adc_oneshot_chan_cfg_t ch = {};
  ch.atten = ADC_ATTEN_DB_12;
  ch.bitwidth = ADC_BITWIDTH_DEFAULT;
  const auto chan = adc_channel_t(pin::kBattAdc - 1);  // on this chip GPIO n is channel n-1
  ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, chan, &ch));
  adc_cali_curve_fitting_config_t cal = {};
  cal.unit_id = ADC_UNIT_1;
  cal.chan = chan;
  cal.atten = ADC_ATTEN_DB_12;
  cal.bitwidth = ADC_BITWIDTH_DEFAULT;
  ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cal, &adc_cali));
}

// ---------------------------------------------------------------- servos
bool servo_read(uint8_t id, scs::Feedback* out) {
  uint8_t p[16], r[scs::reply_size(scs::kFeedbackLen)];
  return transact(p, scs::read(id, scs::kRegPosition, scs::kFeedbackLen, p), r, sizeof r) &&
         scs::parse_feedback(r, sizeof r, id, scs::type_of(id), out);
}

static bool get(uint8_t id, uint8_t reg, uint8_t* data, uint8_t n) {
  uint8_t p[16], r[scs::reply_size(4)];
  return n <= 4 && transact(p, scs::read(id, reg, n, p), r, scs::reply_size(n)) &&
         scs::parse_reply(r, scs::reply_size(n), id, data, n, nullptr);
}
// A servo may say yes to something it ignores, so callers read the value back.
static void put(uint8_t id, uint8_t reg, const uint8_t* data, uint8_t n) {
  uint8_t p[16], r[scs::reply_size(0)];
  transact(p, scs::write(id, reg, data, n, p), r, sizeof r);
}

bool servo_ping(uint8_t id) {
  uint8_t p[8], r[scs::reply_size(0)];
  return transact(p, scs::ping(id, p), r, sizeof r) &&
         scs::parse_reply(r, sizeof r, id, nullptr, 0, nullptr);
}

void servo_goals(const int* steps, const bool* hold) {
  uint8_t p[scs::kMaxPacket];
  int joint[cfg::kNumServos], goal[cfg::kNumServos], n = 0;
  for (int i = 0; i < cfg::kNumServos; ++i)
    if (hold[i]) { joint[n] = i; goal[n++] = steps[i]; }
  if (n) send(p, scs::sync_goals(joint, goal, n, p));
}

void servo_torque(const bool* on) {
  uint8_t ids[cfg::kNumServos], p[scs::kMaxPacket];
  for (int i = 0; i < cfg::kNumServos; ++i) ids[i] = cfg::kJoints[i].id;
  send(p, scs::sync_torque(ids, on, cfg::kNumServos, p));
}

void servo_all_limp() {
  uint8_t p[16];
  const uint8_t v = 0;
  send(p, scs::write(scs::kBroadcast, scs::kRegTorque, &v, 1, p));
}

const cfg::ServoType* servo_kind(uint8_t id) {
  uint8_t d[2];
  if (get(id, scs::kRegModel, d, 2))
    for (const auto* t : {&cfg::kScs0009, &cfg::kHd1910})
      if (d[0] == t->model[0] && d[1] == t->model[1]) return t;
  return nullptr;
}

bool servo_set_id(uint8_t from, uint8_t to) {
  if (to < 1 || to > 250 || !servo_ping(from) || (from != to && servo_ping(to))) return false;
  const cfg::ServoType& want = scs::type_of(to);  // the lock is somewhere else in each kind
  const cfg::ServoType* kind = servo_kind(from);
  if (kind && kind != &want) {
    printf("Number %d is meant for the %s, but this is the %s.\n", to, want.name, kind->name);
    return false;
  }
  uint8_t v = 0;
  put(from, want.reg_lock, &v, 1);
  put(from, scs::kRegId, &to, 1);
  vTaskDelay(pdMS_TO_TICKS(20));  // time to store it
  v = 1;
  put(to, want.reg_lock, &v, 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  return servo_ping(to);
}

bool servo_gains(uint8_t id, uint8_t* gain, uint8_t* damping) {
  uint8_t d[2];
  if (!get(id, scs::type_of(id).reg_gain, d, 2)) return false;
  *gain = d[0];
  *damping = d[1];
  return true;
}

// Not yet tried on a real servo.
bool servo_set_gain(uint8_t id, uint8_t gain) {
  const cfg::ServoType& t = scs::type_of(id);
  const uint8_t locked = 1;
  uint8_t now, damping;
  if (t.gain_is_stored) put(id, t.reg_lock, &locked, 1);
  put(id, t.reg_gain, &gain, 1);
  return servo_gains(id, &now, &damping) && now == gain;
}

bool servo_protection(uint8_t id, uint8_t* three, uint8_t* switches) {
  return get(id, scs::kRegProtection, three, 3) && get(id, scs::kRegProtectionOn, switches, 1);
}

bool servo_prepare(uint8_t id) {
  const cfg::ServoType& t = scs::type_of(id);
  if (t.limit) {
    uint8_t d[2];
    scs::put16(t, t.limit, d);
    put(id, t.reg_limit, d, 2);
    if (!get(id, t.reg_limit, d, 2) || scs::get16(t, d) != t.limit) return false;
  }
  return !t.gain || servo_set_gain(id, t.gain);
}

// ---------------------------------------------------------------- balance sensor, MPU-6050
bool imu_start() {
  if (!i2c_bus) {
    i2c_master_bus_config_t b = {};
    b.i2c_port = I2C_NUM_0;
    b.sda_io_num = gpio_num_t(pin::kSda);
    b.scl_io_num = gpio_num_t(pin::kScl);
    b.clk_source = I2C_CLK_SRC_DEFAULT;
    b.glitch_ignore_cnt = 7;
    b.flags.enable_internal_pullup = true;
    ESP_ERROR_CHECK(i2c_new_master_bus(&b, &i2c_bus));
    i2c_device_config_t d = {};
    d.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    d.device_address = pin::kImuAddr;
    d.scl_speed_hz = 400000;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &d, &imu));
  }
  const uint8_t who = 0x75;
  uint8_t id = 0;
  if (i2c_master_transmit_receive(imu, &who, 1, &id, 1, 5) != ESP_OK) return false;
  if (id != 0x68) ESP_LOGW(TAG, "balance sensor says id 0x%02x, expected 0x68: a copy?", id);
  const bool ok = imu_write(0x6B, 0x80);  // reset
  vTaskDelay(pdMS_TO_TICKS(100));
  return ok && imu_write(0x6B, 0x01)      // wake, clock from the gyro
         && imu_write(0x1A, 0x02)         // smooth out buzz above about 94 Hz
         && imu_write(0x1B, 0x10)         // gyro range 1000 degrees/s
         && imu_write(0x1C, 0x10);        // accelerometer range 8 g
}

bool imu_read(Vec3* gyro, Vec3* accel) {
  const uint8_t reg = 0x3B;
  uint8_t b[14];
  if (i2c_master_transmit_receive(imu, &reg, 1, b, sizeof b, 3) != ESP_OK) return false;
  float v[7];
  bool all_zero = true;
  for (int i = 0; i < 7; ++i) {
    v[i] = int16_t(b[2 * i] << 8 | b[2 * i + 1]);
    all_zero &= v[i] == 0;
  }
  if (all_zero) return false;  // the sensor restarted and is asleep
  const auto turn = [](const float* s, float k) {
    const auto& m = pin::kImuMount;
    return Vec3{k * (m[0][0] * s[0] + m[0][1] * s[1] + m[0][2] * s[2]),
                k * (m[1][0] * s[0] + m[1][1] * s[1] + m[1][2] * s[2]),
                k * (m[2][0] * s[0] + m[2][1] * s[1] + m[2][2] * s[2])};
  };
  *accel = turn(v, 1.f / 4096.f);
  *gyro = turn(v + 4, cfg::kDeg / 32.8f);
  return true;
}

// ---------------------------------------------------------------- the rest
float battery_volts() {
  int raw, mv;
  if (adc_oneshot_read(adc, adc_channel_t(pin::kBattAdc - 1), &raw) != ESP_OK ||
      adc_cali_raw_to_voltage(adc_cali, raw, &mv) != ESP_OK)
    return NAN;
  return float(mv) * 0.001f * cfg::kBattDivider;
}

int link_read(uint8_t* buf, int size) { return uart_read_bytes(kLinkUart, buf, size, 0); }
void link_write(const uint8_t* buf, int size) { uart_write_bytes(kLinkUart, buf, size); }

// The saved mark includes kImuMount, so changing that asks for the check again.
namespace {
uint32_t mount_mark() {
  uint32_t mark = 1;
  for (const auto& row : pin::kImuMount)
    for (float v : row) mark = mark * 3 + uint32_t(lroundf(v) + 1);
  return mark;
}
}  // namespace

bool tilt_check_saved() {
  nvs_handle_t h;
  uint32_t v = 0;
  if (nvs_open("body", NVS_READONLY, &h) != ESP_OK) return false;
  const bool ok = nvs_get_u32(h, "tilt_ok", &v) == ESP_OK && v == mount_mark();
  nvs_close(h);
  return ok;
}

void tilt_check_save(bool passed) {
  nvs_handle_t h;
  ESP_ERROR_CHECK(nvs_open("body", NVS_READWRITE, &h));
  ESP_ERROR_CHECK(nvs_set_u32(h, "tilt_ok", passed ? mount_mark() : 0));
  ESP_ERROR_CHECK(nvs_commit(h));
  nvs_close(h);
}

float saved(const char* name) {
  nvs_handle_t h;
  int32_t v = 0;  // hundredths
  if (nvs_open("body", NVS_READONLY, &h) != ESP_OK) return 0;
  if (nvs_get_i32(h, name, &v) != ESP_OK) v = 0;
  nvs_close(h);
  return float(v) / 100;
}

void save(const char* name, float value) {
  nvs_handle_t h;
  ESP_ERROR_CHECK(nvs_open("body", NVS_READWRITE, &h));
  ESP_ERROR_CHECK(nvs_set_i32(h, name, int32_t(lroundf(value * 100))));
  ESP_ERROR_CHECK(nvs_commit(h));
  nvs_close(h);
}

const uint8_t* policy_data(const char* area, size_t* size) {
  const esp_partition_t* p =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, area);
  const void* data = nullptr;
  esp_partition_mmap_handle_t h;
  if (!p || esp_partition_mmap(p, 0, p->size, ESP_PARTITION_MMAP_DATA, &data, &h) != ESP_OK)
    return nullptr;
  *size = p->size;
  return static_cast<const uint8_t*>(data);
}

}  // namespace hw
