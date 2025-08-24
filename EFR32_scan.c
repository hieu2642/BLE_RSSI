#include "sl_bt_api.h"
#include "sl_main_init.h"
#include "app_assert.h"
#include "app.h"
#include "sl_simple_led_instances.h"
#include "sl_bluetooth.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "sl_iostream.h"
#include "sl_iostream_init_instances.h"
#include "sl_iostream_handles.h"
#include <math.h>

/* ----------------- Cấu hình ----------------- */
#define NUM_BEACONS      3

/* Tham số riêng cho từng beacon */
static const float TX_POWER_AT_1M[NUM_BEACONS] = {
  -53.0f,  // Beacon 0
  -54.0f,  // Beacon 1 (ví dụ khác 1dBm)
  -55.0f   // Beacon 2
};
static const float PATH_LOSS_EXP[NUM_BEACONS] = {
  3.3f,    // Beacon 0
  3.4f,    // Beacon 1
  3.2f     // Beacon 2
};

/* ----------------- Kalman Filter ----------------- */
typedef struct {
  float x;           // Giá trị ước lượng
  float P;           // Sai số ước lượng
  float Q;           // Nhiễu quá trình
  float R;           // Nhiễu đo
  bool initialized;  // Cờ khởi tạo
} KalmanFilter;

typedef struct {
  KalmanFilter kf;
  bool valid;
} beacon_entry_t;

static beacon_entry_t beacons[NUM_BEACONS];

/* Tham số Kalman riêng cho từng beacon */
static const struct {
  float Q;
  float R;
  float P0;
} kalman_params[NUM_BEACONS] = {
  {1.0f, 20.0f, 6.0f},   // Beacon 0
  {1.0f, 20.0f, 6.0f},   // Beacon 1
  {1.0f, 20.0f, 6.0f}    // Beacon 2
};

/* ----------------- Hàm Kalman ----------------- */
static inline void kalman_init(KalmanFilter *f, float init_x, float Q, float R, float P0)
{
  f->x = init_x;
  f->P = P0;
  f->Q = Q;
  f->R = R;
  f->initialized = true;
}

static inline float kalman_update(KalmanFilter *f, float z_meas)
{
  if (!f->initialized) {
    return z_meas; // fallback nếu chưa init
  }
  float K = f->P / (f->P + f->R);
  f->x = f->x + K * (z_meas - f->x);
  f->P = (1.0f - K) * f->P + f->Q;
  return f->x;
}

/* ----------------- Hàm tính khoảng cách ----------------- */
float rssi_to_distance(float rssi, int idx) {
  return powf(10.0f, (TX_POWER_AT_1M[idx] - rssi) / (10.0f * PATH_LOSS_EXP[idx]));
}

/* ----------------- Danh sách thiết bị (LE byte-order) ----------------- */
static const bd_addr devs_le[NUM_BEACONS] = {
  {{0x86, 0xC5, 0x03, 0x5C, 0x33, 0x14}}, // 14:33:5C:03:C5:86
  {{0x2E, 0x19, 0x92, 0x40, 0xC8, 0x6C}}, // 6C:C8:40:92:19:2E
  {{0xAB, 0x46, 0xA9, 0xB4, 0x25, 0x34}}, // 34:25:B4:A9:46:AB
};

static bool addr_equal_le(const bd_addr *a, const bd_addr *b)
{
  return (memcmp(a->addr, b->addr, sizeof(a->addr)) == 0);
}

/* ----------------- Hàm phụ ----------------- */
static void add_devices_to_filter_accept_list(void);
static bool all_valid(void);

/* ----------------- App init ----------------- */
void app_init(void)
{
  sl_led_turn_off(SL_SIMPLE_LED_INSTANCE(0));
//  sl_iostream_set_default(sl_iostream_vcom_handle);
  add_devices_to_filter_accept_list();
  printf("App init done, waiting for BLE scan...\r\n");

  for (int i = 0; i < NUM_BEACONS; i++) {
    beacons[i].valid = false;
    beacons[i].kf.initialized = false;
  }
}

void app_process_action(void)
{
  // Không làm gì, chỉ xử lý trong sự kiện
}

/* ----------------- Bluetooth events ----------------- */
void sl_bt_on_event(sl_bt_msg_t *evt)
{
  sl_status_t sc;
  switch (SL_BT_MSG_ID(evt->header)) {
    case sl_bt_evt_system_boot_id:
      printf("BLE system boot, starting scan...\r\n");
      sc = sl_bt_scanner_set_parameters_and_filter(
            sl_bt_scanner_scan_mode_passive,
            160, 80, 0,
            sl_bt_scanner_filter_policy_basic_filtered);
      app_assert_status(sc);
      sc = sl_bt_scanner_start(
            sl_bt_scanner_scan_phy_1m,
            sl_bt_scanner_discover_observation);
      app_assert_status(sc);
      break;

    case sl_bt_evt_scanner_legacy_advertisement_report_id:
    {
      const struct sl_bt_evt_scanner_legacy_advertisement_report_s *adv_report =
        &evt->data.evt_scanner_legacy_advertisement_report;

      int idx = -1;
      for (int i = 0; i < NUM_BEACONS; i++) {
        if (addr_equal_le(&adv_report->address, &devs_le[i])) {
          idx = i;
          break;
        }
      }
      if (idx < 0) break;

      float rssi = (float)adv_report->rssi;

      if (!beacons[idx].kf.initialized) {
        kalman_init(&beacons[idx].kf, rssi,
                    kalman_params[idx].Q,
                    kalman_params[idx].R,
                    kalman_params[idx].P0);
      } else {
        kalman_update(&beacons[idx].kf, rssi);
      }

      beacons[idx].valid = true;

      // Nếu cả 3 beacon đều có dữ liệu thì in ra
      if (all_valid()) {
        char str1[50];
//        char str2[50];

        sprintf(str1, "%.2f, %.2f, %.2f\r\n",
               beacons[0].kf.x,
               beacons[1].kf.x,
               beacons[2].kf.x);
//        sprintf("Distances (m): %.2f, %.2f, %.2f\r\n",
//                       rssi_to_distance(beacons[0].kf.x, 0),
//                       rssi_to_distance(beacons[1].kf.x, 1),
//                       rssi_to_distance(beacons[2].kf.x, 2));
//        sl_iostream_write(sl_iostream_vcom_handle, str2, strlen(str2));
        sl_iostream_write(sl_iostream_exp_handle, str1, strlen(str1));
        sl_led_turn_on(SL_SIMPLE_LED_INSTANCE(0));
      }
    }
    break;

    default:
      break;
  }
}

/* ----------------- Helper funcs ----------------- */
static void add_devices_to_filter_accept_list(void)
{
  sl_status_t sc;
  for (int i = 0; i < NUM_BEACONS; i++) {
    sc = sl_bt_accept_list_add_device_by_address(devs_le[i], sl_bt_gap_public_address);
    app_assert_status(sc);
  }
  printf("Added %d devices to accept list.\r\n", NUM_BEACONS);
}

static bool all_valid(void) {
  for (int i = 0; i < NUM_BEACONS; i++) {
    if (!beacons[i].valid) return false;
  }
  return true;
}
