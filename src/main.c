
/* main.c - Magnetic shaft position/direction sensor
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shaft carries 2 magnets spaced 180 degrees apart. Two hall-effect sensors
 * (P0.08 = HALL_A, P0.11 = HALL_B) are mounted so that each passing magnet
 * triggers them in sequence rather than at the same instant. Each pair of
 * edges from the two sensors is one count; the sensor that fires first gives
 * the direction. A pulse is held until its second sensor fires, so pauses in
 * shaft movement do not lose counts.
 *
 * Direction reference: the default direction is CW, meaning motion from the
 * closed position (CAL_MIN, 0%) toward the open position (CAL_MAX, 100%).
 * HALL_B leads for CW and HALL_A leads for CCW. The first pulse after a
 * CAL_MIN press counts up and the first pulse after a CAL_MAX press counts
 * down; that pulse fixes the sensor-to-direction mapping, so no direction
 * button is needed. Direction is set on each hall event and reverts to
 * DIRECTION_STOPPED after the stop timeout.
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/dt-bindings/gpio/gpio.h>
#include <errno.h>
#include <zephyr/kernel.h>
#include <stddef.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/kvss/nvs.h>
#include <string.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/util.h>
#include <zephyr/types.h>

#if defined(CONFIG_ADC_CONFIGURABLE_INPUTS)
#include <nrfx_saadc.h>
#endif
#include <hal/nrf_ficr.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/gatt.h>

#define DEVICE_NAME CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

#define GPIO0_NODE DT_NODELABEL(gpio0)
#define ADC_NODE DT_NODELABEL(adc)

#define HALL_A_PIN 8  /* leading sensor for counter-clockwise rotation */
#define HALL_B_PIN 11 /* leading sensor for clockwise rotation */

#define CAL_MIN_BUTTON_PIN 7 /* press at the 0% end of travel */
#define CAL_MAX_BUTTON_PIN 6 /* press at the 100% end of travel */

/* Hold at power-up to open a connectable firmware update window. */
#define OTA_BUTTON_PIN 12
#define OTA_WINDOW_MS (3 * 60 * MSEC_PER_SEC)
/* Holding OTA_BUTTON_PIN this long while running reboots into OTA mode. */
#define OTA_RESET_HOLD_MS 2000

/* One magnet pass fires both Hall sensors. A pending edge is held until the
 * other sensor fires or HALL_PAIR_TIMEOUT_MS passes without it. */
#define HALL_PAIR_MIN_MS 1
#define HALL_PAIR_TIMEOUT_MS 1000
/* Closed-stop reset: an opening stroke whose duration is within
 * FULL_STROKE_TOLERANCE_PCT of the last FULL_STROKE_HISTORY full openings is a
 * full stroke. If the next closing stops within CLOSED_MARGIN_COUNTS of 0%,
 * the count is set to 0%. */
#define FULL_STROKE_HISTORY 5
#define FULL_STROKE_TOLERANCE_PCT 2
#define CLOSED_MARGIN_COUNTS 1
#define ADV_BURST_DURATION_MS 400
#define ADV_HEARTBEAT_INTERVAL_MS (60 * MSEC_PER_SEC) /* heartbeat interval full update once per minute */
#define ADV_REPEAT_COUNT 2
#define ADV_REPEAT_INTERVAL_MS 500
#define POSITION_SAVE_DELAY_MS (60 * MSEC_PER_SEC) /* save position every 60 seconds to prevent rapid fire saves */
#define POSITION_STATE_NVS_ID 1U
#define POSITION_STATE_MAGIC 0x47524D50U
/* Initial gap between counts: 2 m in 14 s on a 50 mm pulley (about 143 mm/s)
 * with 2 counts per revolution (78.5 mm per count) is about 550 ms. */
#define STOP_GAP_INITIAL_MS 550
#define STOP_GAP_MULTIPLIER 2
#define STOP_GAP_MIN_TIMEOUT_MS 150
#define STOP_GAP_NVS_ID 2U
#define CAL_STROKE_NVS_ID 3U
#define CAL_CLOSE_NVS_ID 4U
/* A one-direction stroke within this of the calibrated stroke time is full. */
#define CAL_STROKE_TOLERANCE_MS 1000
/* Index into the per-direction stop gap: 0 for up (opening), 1 for down
 * (closing). Closing is faster under gravity, so the two need separate gaps. */
#define STOP_GAP_IDX(dir) ((dir) > 0 ? 0 : 1)

/* CR2032 has no external divider; sample VDD directly via the internal SAADC
 * input. */
#define BATTERY_SAMPLE_INTERVAL_MS (5 * 60 * MSEC_PER_SEC)

/* Bench calibration offset added to the SAADC conversion to match a
 * multimeter reading. */
#define BATTERY_CAL_OFFSET_MV 440

static const struct device *battery_adc = DEVICE_DT_GET(ADC_NODE);
static const struct adc_channel_cfg battery_adc_cfg = {
    .gain = ADC_GAIN_1_6,
    .reference = ADC_REF_INTERNAL,
    .acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_MICROSECONDS, 40),
    .channel_id = 0,
#if defined(CONFIG_ADC_CONFIGURABLE_INPUTS)
    /* NRFX_ANALOG_INTERNAL_VDD (nrfx_analog_common.h) replaces the old raw
     * NRF_SAADC_INPUT_VDD register constant - the nrfx SAADC driver now maps
     * ADC inputs through the generic nrfx_analog_input_t enum instead of
     * chip register values, and only recognizes the new enum. */
    .input_positive = NRFX_ANALOG_INTERNAL_VDD,
#endif
};

static const struct gpio_dt_spec hall_a = {
    .port = DEVICE_DT_GET(GPIO0_NODE),
    .pin = HALL_A_PIN,
    .dt_flags = (GPIO_ACTIVE_LOW),
};
static const struct gpio_dt_spec hall_b = {
    .port = DEVICE_DT_GET(GPIO0_NODE),
    .pin = HALL_B_PIN,
    .dt_flags = (GPIO_ACTIVE_LOW),
};
static const struct gpio_dt_spec cal_min_button = {
    .port = DEVICE_DT_GET(GPIO0_NODE),
    .pin = CAL_MIN_BUTTON_PIN,
    .dt_flags = (GPIO_PULL_DOWN | GPIO_ACTIVE_HIGH),
};
static const struct gpio_dt_spec cal_max_button = {
    .port = DEVICE_DT_GET(GPIO0_NODE),
    .pin = CAL_MAX_BUTTON_PIN,
    .dt_flags = (GPIO_PULL_DOWN | GPIO_ACTIVE_HIGH),
};
static const struct gpio_dt_spec ota_button = {
    .port = DEVICE_DT_GET(GPIO0_NODE),
    .pin = OTA_BUTTON_PIN,
    .dt_flags = (GPIO_PULL_DOWN | GPIO_ACTIVE_HIGH),
};

enum shaft_direction {
  DIRECTION_CCW = -1,
  DIRECTION_STOPPED = 0,
  DIRECTION_CW = 1,
};

enum hall_event {
  HALL_EVENT_NONE = 0,
  HALL_EVENT_A = 1,
  HALL_EVENT_B = 2,
};

struct __packed rot_adv_packet {
  uint16_t company_id;
  int32_t position_count;
  uint8_t position_percent;
  int8_t direction;
  uint16_t battery_mv;
  uint8_t button_state;
};

struct position_state {
  uint32_t magic;
  int32_t position_count;
  int32_t cal_min_position;
  int32_t cal_max_position;
  int32_t cal_dir_position;
};

static struct rot_adv_packet adv_packet = {
    .company_id = 0x5AFE,
};

/* Read-only device info: the BLE MAC, set in configure_static_ble_identity(). */
static char ble_mac_str[BT_ADDR_STR_LEN];

static const struct bt_uuid_128 device_info_svc_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0xa0e0c000, 0x1d2b, 0x4f5a, 0x9c3e,
                                        0x6d4b8a2f1e01));
static const struct bt_uuid_128 ble_mac_chrc_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0xa0e0c001, 0x1d2b, 0x4f5a, 0x9c3e,
                                        0x6d4b8a2f1e01));

static ssize_t read_ble_mac(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                            void *buf, uint16_t len, uint16_t offset) {
  return bt_gatt_attr_read(conn, attr, buf, len, offset, ble_mac_str,
                           strlen(ble_mac_str));
}

BT_GATT_SERVICE_DEFINE(device_info_svc,
                       BT_GATT_PRIMARY_SERVICE(&device_info_svc_uuid),
                       BT_GATT_CHARACTERISTIC(&ble_mac_chrc_uuid.uuid,
                                              BT_GATT_CHRC_READ,
                                              BT_GATT_PERM_READ, read_ble_mac,
                                              NULL, NULL));

/* Set Advertisement data */
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_NO_BREDR),
  BT_DATA(BT_DATA_MANUFACTURER_DATA, &adv_packet, sizeof(adv_packet)),
};

/* Set Scan Response data */
static const struct bt_data sd[] = {
  BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static struct gpio_callback hall_a_irq_cb;
static struct gpio_callback hall_b_irq_cb;
static struct gpio_callback cal_button_irq_cb;
static struct k_work adv_update_work;
static struct k_work_delayable adv_stop_work;
static struct k_work_delayable adv_heartbeat_work;
static struct k_work_delayable adv_repeat_work;
static atomic_t adv_repeats_left;
static struct k_work_delayable ota_window_end_work;
static struct k_work ota_restart_work;
/* Set while a 3 minute connectable update window is open. */
static atomic_t ota_window_open;
/* Latched at power-up from the OTA_BUTTON_PIN hold. */
static bool ota_requested;
static struct gpio_callback ota_button_irq_cb;
static struct k_work_delayable ota_reset_work;
static struct k_work_delayable position_save_work;
static struct nvs_fs position_nvs;
static atomic_t position_count;
static atomic_t last_direction = ATOMIC_INIT(DIRECTION_STOPPED);
static atomic_t stop_gap_ms[2] = {ATOMIC_INIT(STOP_GAP_INITIAL_MS),
                                  ATOMIC_INIT(STOP_GAP_INITIAL_MS)};
static struct k_work_delayable direction_stop_work;
static struct k_work stop_gap_save_work;
/* Set on calibration presses; the stop gap is only learned until the next stop. */
static atomic_t stop_gap_learning = ATOMIC_INIT(0);
static atomic_t bluetooth_ready;
static atomic_t cal_min_position;
static atomic_t cal_max_position;
/* 0 = normal pulse direction, 1 = inverted. Set automatically from the first
 * pulse after a calibration press. */
static atomic_t cal_dir_position;
/* +1 after CAL_MIN (next pulse counts up), -1 after CAL_MAX (next pulse counts
 * down), 0 once cal_dir_position has been confirmed. */
static atomic_t cal_expect_dir = ATOMIC_INIT(0);
/* Consecutive pairs that must agree on raw direction before cal_dir_position
 * is latched; one jiggle at motion start must not invert every later count. */
#define CAL_CONFIRM_PAIRS 2
/* Only accessed from the serialized GPIO ISR context. */
static int8_t cal_confirm_raw;
static int cal_confirm_count;
static int16_t battery_sample_buffer;
static uint16_t battery_mv;
static int64_t last_battery_sample_ms = INT64_MIN;
static struct rot_adv_packet last_adv_packet;
static bool have_last_adv_packet;
static bool adv_active;

/* Only accessed from the serialized GPIO ISR context. */
static enum hall_event pending_event = HALL_EVENT_NONE;
static int64_t pending_event_ms;
static bool have_last_count;
static int64_t last_count_ms;
/* Direction (+1 up, -1 down) of the last count; 0 after a bounce undo. */
/* Current stroke: from its first count until the direction stop. */
static bool stroke_active;
static int64_t stroke_start_ms;
static int8_t stroke_dir_active;
/* Durations of the most recent full openings (ring buffer). Only accessed
 * from the stop work handler and calibration reset. */
static int64_t full_open_ms[FULL_STROKE_HISTORY];
static int full_open_count;
static int full_open_next;
static bool last_open_full;
/* Full-stroke time measured during calibration (min press to max press), in
 * ms. 0 until measured. */
static atomic_t cal_stroke_ms;
static int64_t cal_sweep_start_ms;
/* Closing stroke time, measured from the first one-way closing stroke after
 * the max button press. cal_close_pending is set by that press. */
static atomic_t cal_close_ms;
static atomic_t cal_close_pending;
/* Set when the current stroke changes direction (reversal or bounce undo). */
static bool stroke_mixed;

static int init_position_storage(void) {
  struct flash_pages_info page_info;
  int err;

  position_nvs.flash_device = PARTITION_DEVICE(storage_partition);
  if (!device_is_ready(position_nvs.flash_device)) {
    return -ENODEV;
  }

  position_nvs.offset = PARTITION_OFFSET(storage_partition);
  err = flash_get_page_info_by_offs(position_nvs.flash_device,
                                    position_nvs.offset, &page_info);
  if (err) {
    return err;
  }

  position_nvs.sector_size = page_info.size;
  if ((PARTITION_SIZE(storage_partition) % page_info.size) != 0U) {
    return -EINVAL;
  }
  position_nvs.sector_count =
      PARTITION_SIZE(storage_partition) / page_info.size;
  if (position_nvs.sector_count < 2U) {
    return -EINVAL;
  }

  return nvs_mount(&position_nvs);
}

static int restore_position_state(void) {
  struct position_state state;
  ssize_t read_size;

  read_size = nvs_read(&position_nvs, POSITION_STATE_NVS_ID, &state,
                       sizeof(state));
  if (read_size == -ENOENT) {
    return 0;
  }
  if (read_size < 0) {
    return (int)read_size;
  }
  if ((size_t)read_size != sizeof(state) ||
      state.magic != POSITION_STATE_MAGIC) {
    return -EBADMSG;
  }

  atomic_set(&position_count, state.position_count);
  atomic_set(&cal_min_position, state.cal_min_position);
  atomic_set(&cal_max_position, state.cal_max_position);
  atomic_set(&cal_dir_position, state.cal_dir_position);
  return 0;
}

static void position_save_work_handler(struct k_work *work) {
  struct position_state state = {
      .magic = POSITION_STATE_MAGIC,
      .position_count = atomic_get(&position_count),
      .cal_min_position = atomic_get(&cal_min_position),
      .cal_max_position = atomic_get(&cal_max_position),
      .cal_dir_position = atomic_get(&cal_dir_position),
  };
  ssize_t written;

  ARG_UNUSED(work);

  written = nvs_write(&position_nvs, POSITION_STATE_NVS_ID, &state,
                      sizeof(state));
  if (written < 0 ||
      (written != 0 && (size_t)written != sizeof(state))) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Position state save failed (err %d)\n", (int)written);
#endif
  }

  if (IS_ENABLED(CONFIG_GRMP_STROKE_TIMING)) {
    uint32_t cal_ms = (uint32_t)atomic_get(&cal_stroke_ms);

    (void)nvs_write(&position_nvs, CAL_STROKE_NVS_ID, &cal_ms, sizeof(cal_ms));

    uint32_t close_ms = (uint32_t)atomic_get(&cal_close_ms);
    (void)nvs_write(&position_nvs, CAL_CLOSE_NVS_ID, &close_ms,
                    sizeof(close_ms));
  }
}

static void schedule_position_save(void) {
  (void)k_work_reschedule(&position_save_work,
                          K_MSEC(POSITION_SAVE_DELAY_MS));
}

static void restore_stop_gap(void) {
  uint32_t learned_ms[2];

  if (nvs_read(&position_nvs, STOP_GAP_NVS_ID, learned_ms,
               sizeof(learned_ms)) == sizeof(learned_ms)) {
    atomic_set(&stop_gap_ms[0], (atomic_val_t)learned_ms[0]);
    atomic_set(&stop_gap_ms[1], (atomic_val_t)learned_ms[1]);
  }
}

static void restore_cal_stroke(void) {
  uint32_t cal_ms;

  if (nvs_read(&position_nvs, CAL_STROKE_NVS_ID, &cal_ms, sizeof(cal_ms)) ==
      sizeof(cal_ms)) {
    atomic_set(&cal_stroke_ms, (atomic_val_t)cal_ms);
  }

  if (nvs_read(&position_nvs, CAL_CLOSE_NVS_ID, &cal_ms, sizeof(cal_ms)) ==
      sizeof(cal_ms)) {
    atomic_set(&cal_close_ms, (atomic_val_t)cal_ms);
  }
}

static void stop_gap_save_work_handler(struct k_work *work) {
  uint32_t learned_ms[2] = {(uint32_t)atomic_get(&stop_gap_ms[0]),
                            (uint32_t)atomic_get(&stop_gap_ms[1])};
  ssize_t written;

  ARG_UNUSED(work);

  written = nvs_write(&position_nvs, STOP_GAP_NVS_ID, learned_ms,
                      sizeof(learned_ms));
  if (written < 0 ||
      (written != 0 && (size_t)written != sizeof(learned_ms))) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Stop gap save failed (err %d)\n", (int)written);
#endif
  }
}

static int sample_battery_mv(uint16_t *measured_mv) {
  int ret;
  int32_t sample_mv;
  struct adc_sequence sequence = {
      .channels = BIT(0),
      .buffer = &battery_sample_buffer,
      .buffer_size = sizeof(battery_sample_buffer),
      .resolution = 12,
      .oversampling = 4,
  };

  ret = adc_read(battery_adc, &sequence);
  if (ret < 0) {
    return ret;
  }

  sample_mv = battery_sample_buffer;
  ret = adc_raw_to_millivolts(600, ADC_GAIN_1_6, 12, &sample_mv);
  if (ret < 0) {
    return ret;
  }

#ifdef CONFIG_BT_DEBUG_LOG
  printk("Battery raw=%d pre_offset=%dmV\n", battery_sample_buffer, (int)sample_mv);
#endif

  sample_mv += BATTERY_CAL_OFFSET_MV;
  *measured_mv = (uint16_t)CLAMP(sample_mv, 0, UINT16_MAX);

  return 0;
}

static void maybe_refresh_battery(bool force) {
  int64_t now = k_uptime_get();
  uint16_t measured_mv;

  if (!force && ((now - last_battery_sample_ms) < BATTERY_SAMPLE_INTERVAL_MS)) {
    return;
  }

  if (sample_battery_mv(&measured_mv) == 0) {
    battery_mv = measured_mv;
    last_battery_sample_ms = now;
  }
}

static uint8_t compute_position_percent(int32_t position) {
  int32_t min_pos = atomic_get(&cal_min_position);
  int32_t max_pos = atomic_get(&cal_max_position);
  int32_t range = max_pos - min_pos;
  int64_t pct;

  if (range <= 0) {
    return 0U;
  }

  pct = ((int64_t)(position - min_pos) * 100) / range;

  return (uint8_t)CLAMP(pct, 0, 100);
}

static uint8_t read_button_state(void) {
  uint8_t state = 0U;

  state |= (gpio_pin_get_dt(&cal_min_button) > 0) ? BIT(0) : 0U;
  state |= (gpio_pin_get_dt(&cal_max_button) > 0) ? BIT(1) : 0U;

  return state;
}

static void update_adv_packet(void) {
  int32_t position;

  maybe_refresh_battery(false);
  position = atomic_get(&position_count);
  adv_packet.position_count = position;
  adv_packet.position_percent = compute_position_percent(position);
  adv_packet.direction = (int8_t)atomic_get(&last_direction);
  adv_packet.battery_mv = battery_mv;
  adv_packet.button_state = read_button_state();
}

static void advertise_packet_burst(bool force) {
  int err;

  if (!atomic_get(&bluetooth_ready)) {
    return;
  }

  update_adv_packet();
  if (!force && have_last_adv_packet &&
      memcmp(&adv_packet, &last_adv_packet, sizeof(adv_packet)) == 0) {
    return;
  }

  if (adv_active) {
    err = bt_le_adv_update_data(ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
  } else {
    /* BT_LE_ADV_OPT_USE_IDENTITY makes every burst restart advertise with
     * the fixed FICR-derived identity address instead of a fresh
     * non-resolvable private address, which is what bt_le_adv_start()
     * would otherwise generate on every single restart. */
    err = bt_le_adv_start(BT_LE_ADV_NCONN_IDENTITY, ad, ARRAY_SIZE(ad), sd,
                          ARRAY_SIZE(sd));
    if (err == 0) {
      adv_active = true;
    }
  }

  if (err) {
#ifdef CONFIG_GRMP_DEBUG_LOG
    printk("Advertising update failed (err %d)\n", err);
#endif
    return;
  }

  memcpy(&last_adv_packet, &adv_packet, sizeof(adv_packet));
  have_last_adv_packet = true;
  (void)k_work_reschedule(&adv_stop_work, K_MSEC(ADV_BURST_DURATION_MS));
  (void)k_work_reschedule(&adv_heartbeat_work,
                          K_MSEC(ADV_HEARTBEAT_INTERVAL_MS));
#ifdef CONFIG_GRMP_DEBUG_LOG
  printk("ADV_BURST t=%lldms reason=%s ret=%d pos=%d pct=%u dir=%d "
         "batt=%umV btn=0x%x\n",
         (long long)k_uptime_get(), force ? "heartbeat" : "change", err,
         adv_packet.position_count,
         adv_packet.position_percent, (int)adv_packet.direction,
         adv_packet.battery_mv, adv_packet.button_state);
#endif
}

static void adv_update_work_handler(struct k_work *work) {
  ARG_UNUSED(work);
  advertise_packet_burst(false);
}

static void adv_stop_work_handler(struct k_work *work) {
  int err;

  ARG_UNUSED(work);
  if (!adv_active || atomic_get(&ota_window_open) != 0) {
    return;
  }

  err = bt_le_adv_stop();
  if (err == 0) {
    adv_active = false;
  } else {
#ifdef CONFIG_GRMP_DEBUG_LOG
    printk("Advertising stop failed (err %d)\n", err);
#endif
  }
}

static void adv_heartbeat_work_handler(struct k_work *work) {
  ARG_UNUSED(work);
  advertise_packet_burst(true);
}

/* Extra bursts after a button press or stroke end, so a tracker that misses
 * one 400 ms burst still sees the new position. */
static void adv_repeat_work_handler(struct k_work *work) {
  ARG_UNUSED(work);
  advertise_packet_burst(true);
  if (atomic_dec(&adv_repeats_left) > 1) {
    (void)k_work_reschedule(&adv_repeat_work,
                            K_MSEC(ADV_REPEAT_INTERVAL_MS));
  }
}

static void adv_request_repeat(void) {
  atomic_set(&adv_repeats_left, ADV_REPEAT_COUNT);
  (void)k_work_reschedule(&adv_repeat_work, K_MSEC(ADV_REPEAT_INTERVAL_MS));
}

/* Replaces the burst advertising set with a connectable one for the update
 * window. Connectable advertising stops on connect, so adv_active is cleared
 * by the connection callback and the set is restarted after a disconnect. */
static int start_ota_advertising(void) {
  int err;

  update_adv_packet();
  if (adv_active) {
    (void)bt_le_adv_stop();
    adv_active = false;
  }

  err = bt_le_adv_start(
      BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN | BT_LE_ADV_OPT_USE_IDENTITY,
                      BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2,
                      NULL),
      ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
  if (err == 0) {
    adv_active = true;
  }
  return err;
}

static void ota_window_restart_handler(struct k_work *work) {
  ARG_UNUSED(work);
  if (atomic_get(&ota_window_open) != 0) {
    (void)start_ota_advertising();
  }
}

static void ota_window_end_handler(struct k_work *work) {
  ARG_UNUSED(work);
  atomic_set(&ota_window_open, 0);
  if (adv_active) {
    (void)bt_le_adv_stop();
    adv_active = false;
  }
  advertise_packet_burst(true);
}

static void ota_conn_connected(struct bt_conn *conn, uint8_t err) {
  ARG_UNUSED(conn);
  if (err == 0) {
    adv_active = false;
  }
}

static void ota_conn_disconnected(struct bt_conn *conn, uint8_t reason) {
  ARG_UNUSED(conn);
  ARG_UNUSED(reason);
  if (atomic_get(&ota_window_open) != 0) {
    k_work_submit(&ota_restart_work);
  }
}

static struct bt_conn_cb ota_conn_cb = {
    .connected = ota_conn_connected,
    .disconnected = ota_conn_disconnected,
};

static void ota_reset_work_handler(struct k_work *work) {
  ARG_UNUSED(work);
  if (gpio_pin_get_dt(&ota_button) <= 0) {
    return;
  }
  /* Flush the position state now, since the reboot drops pending saves. */
  position_save_work_handler(NULL);
  sys_reboot(SYS_REBOOT_COLD);
}

static void ota_button_irq_handler(const struct device *port,
                                   struct gpio_callback *cb, uint32_t pins) {
  ARG_UNUSED(port);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);
  if (gpio_pin_get_dt(&ota_button) > 0) {
    (void)k_work_reschedule(&ota_reset_work, K_MSEC(OTA_RESET_HOLD_MS));
  } else {
    (void)k_work_cancel_delayable(&ota_reset_work);
  }
}

static void ota_window_begin(void) {
  if (start_ota_advertising() != 0) {
    return;
  }
  atomic_set(&ota_window_open, 1);
  (void)k_work_reschedule(&ota_window_end_work, K_MSEC(OTA_WINDOW_MS));
}

static bool stroke_matches(int64_t stroke_ms, int64_t ref_ms) {
  int64_t diff;

  if (ref_ms <= 0) {
    return false;
  }
  diff = stroke_ms > ref_ms ? stroke_ms - ref_ms : ref_ms - stroke_ms;
  return diff <= CAL_STROKE_TOLERANCE_MS;
}

/* Records a full opening and, after a closing that ends at 0%, applies the
 * closed-stop reset. Called from the stop work handler with the finished
 * stroke's direction, duration and whether it stayed in one direction. */
static void finish_stroke(int8_t dir, int64_t stroke_ms, bool one_way) {
  int32_t pos = atomic_get(&position_count);
  int32_t min_pos = atomic_get(&cal_min_position);
  int32_t max_pos = atomic_get(&cal_max_position);
  bool timed_full = false;

  if (max_pos <= min_pos) {
    last_open_full = false;
    return;
  }

  if (dir > 0) {
    bool at_top = pos >= max_pos - CLOSED_MARGIN_COUNTS;

    timed_full = one_way && stroke_matches(stroke_ms, atomic_get(&cal_stroke_ms));
    last_open_full = false;
    if (at_top) {
      bool matches = false;

      if (pos != max_pos) {
        atomic_set(&position_count, max_pos);
        schedule_position_save();
      }

      if (full_open_count > 0) {
        int64_t sum = 0;
        int64_t avg;
        int64_t diff;

        for (int i = 0; i < full_open_count; i++) {
          sum += full_open_ms[i];
        }
        avg = sum / full_open_count;
        diff = stroke_ms > avg ? stroke_ms - avg : avg - stroke_ms;
        matches = avg > 0 && diff * 100 <= avg * FULL_STROKE_TOLERANCE_PCT;
      }
      last_open_full = matches || timed_full;
      full_open_ms[full_open_next] = stroke_ms;
      full_open_next = (full_open_next + 1) % FULL_STROKE_HISTORY;
      if (full_open_count < FULL_STROKE_HISTORY) {
        full_open_count++;
      }
    }
  } else {
    bool near_min = pos <= min_pos + CLOSED_MARGIN_COUNTS;

    if (one_way && near_min && atomic_get(&cal_close_pending) != 0) {
      /* First one-way closing after the max press is the calibration close. */
      atomic_set(&cal_close_ms, (atomic_val_t)stroke_ms);
      atomic_set(&cal_close_pending, 0);
      schedule_position_save();
    }
    timed_full = one_way && stroke_matches(stroke_ms, atomic_get(&cal_close_ms));
#ifdef CONFIG_GRMP_DEBUG_LOG
    printk("Close done pos=%d min=%d one_way=%d near_min=%d stroke=%lldms "
           "ref=%ldms open_full=%d\n",
           (int)pos, (int)min_pos, (int)one_way, (int)near_min,
           (long long)stroke_ms, (long)atomic_get(&cal_close_ms),
           (int)last_open_full);
#endif
    if ((last_open_full || timed_full) && near_min && pos != min_pos) {
      atomic_set(&position_count, min_pos);
      schedule_position_save();
#ifdef CONFIG_GRMP_DEBUG_LOG
      printk("Closed-stop reset pos=%d -> %d\n", (int)pos, (int)min_pos);
#endif
    }
    last_open_full = false;
  }
}

static void direction_stop_work_handler(struct k_work *work) {
  unsigned int key;
  bool stroke_done;
  bool one_way = false;
  int8_t done_dir = 0;
  int64_t done_ms = 0;

  ARG_UNUSED(work);
  /* A half-finished pair at a stop must not pair with the next motion. */
  key = irq_lock();
  pending_event = HALL_EVENT_NONE;
  stroke_done = stroke_active;
  if (stroke_done) {
    done_dir = stroke_dir_active;
    done_ms = last_count_ms - stroke_start_ms;
    one_way = !stroke_mixed;
    stroke_active = false;
  }
  irq_unlock(key);
  atomic_set(&last_direction, DIRECTION_STOPPED);
  if (stroke_done && IS_ENABLED(CONFIG_GRMP_STROKE_TIMING)) {
    finish_stroke(done_dir, done_ms, one_way);
  }
  if (IS_ENABLED(CONFIG_GRMP_STROKE_TIMING) &&
      atomic_get(&stop_gap_learning) != 0) {
    /* The learning sweep ends at the first stop; keep the learned value. */
    atomic_set(&stop_gap_learning, 0);
    k_work_submit(&stop_gap_save_work);
  }
  k_work_submit(&adv_update_work);
  adv_request_repeat();
}

/* Called from the Hall ISR on every counted pulse. The stop timeout follows the
 * last count interval, capped at the learned maximum. While learning, a gap
 * longer than the learned value is recorded when it is still inside the stop
 * threshold. */
static void record_count(int64_t now_ms, int8_t dir) {
  atomic_t *gap_slot = &stop_gap_ms[STOP_GAP_IDX(dir)];
  int32_t learned_ms = atomic_get(gap_slot);
  int64_t timeout_ms = STOP_GAP_MULTIPLIER * learned_ms;

  if (!IS_ENABLED(CONFIG_GRMP_STROKE_TIMING)) {
    last_count_ms = now_ms;
    (void)k_work_reschedule(&direction_stop_work,
                            K_MSEC(STOP_GAP_MULTIPLIER * STOP_GAP_INITIAL_MS));
    return;
  }

  if (have_last_count) {
    int64_t gap_ms = now_ms - last_count_ms;

    if (atomic_get(&stop_gap_learning) == dir && gap_ms > learned_ms &&
        gap_ms < STOP_GAP_MULTIPLIER * learned_ms) {
      atomic_set(gap_slot, (atomic_val_t)gap_ms);
      timeout_ms = STOP_GAP_MULTIPLIER * gap_ms;
    } else if (STOP_GAP_MULTIPLIER * gap_ms < timeout_ms) {
      timeout_ms = STOP_GAP_MULTIPLIER * gap_ms;
    }
    if (timeout_ms < STOP_GAP_MIN_TIMEOUT_MS) {
      timeout_ms = STOP_GAP_MIN_TIMEOUT_MS;
    }
  }

  have_last_count = true;
  last_count_ms = now_ms;
  (void)k_work_reschedule(&direction_stop_work, K_MSEC(timeout_ms));
}

/* A magnet pass fires both sensors. The first edge is held as pending until
 * the other sensor fires, however long that takes, and the pair is one count.
 * The sensor that fired first sets direction (B first -> clockwise, A first ->
 * counter-clockwise). An edge within HALL_PAIR_MIN_MS of the pending edge from
 * the other sensor is treated as noise and replaces the pending edge.
 */
/* Direction the next count must take at a calibrated limit: +1 at 0%, -1 at
 * 100%, 0 anywhere else (or before calibration). */
static int8_t limit_dir(int32_t position) {
  int32_t min_pos = atomic_get(&cal_min_position);
  int32_t max_pos = atomic_get(&cal_max_position);

  if (min_pos == max_pos) {
    return 0;
  }
  if (position == min_pos) {
    return 1;
  }
  if (position == max_pos) {
    return -1;
  }
  return 0;
}

static void hall_edge(enum hall_event event, int64_t now_ms) {
  int64_t delta_ms;

  if (pending_event != HALL_EVENT_NONE &&
      (now_ms - pending_event_ms) > HALL_PAIR_TIMEOUT_MS) {
    /* The partner never arrived; drop the half pair instead of holding it. */
    pending_event = HALL_EVENT_NONE;
  }

  if (pending_event == HALL_EVENT_NONE || pending_event == event) {
    pending_event = event;
    pending_event_ms = now_ms;
    return;
  }

  delta_ms = now_ms - pending_event_ms;
  if (delta_ms >= HALL_PAIR_MIN_MS) {
    int8_t expect = (int8_t)atomic_get(&cal_expect_dir);
    /* +1 when B fired first (raw CW), -1 when A fired first. */
    int8_t raw = (pending_event == HALL_EVENT_B) ? 1 : -1;

    if (expect != 0) {
      if (raw == cal_confirm_raw) {
        cal_confirm_count++;
      } else {
        cal_confirm_raw = raw;
        cal_confirm_count = 1;
      }
      if (cal_confirm_count >= CAL_CONFIRM_PAIRS) {
        atomic_set(&cal_dir_position, raw != expect);
        atomic_set(&cal_expect_dir, 0);
        schedule_position_save();
      }
    }

    /* Unconfirmed pairs count in the expected sweep direction. */
    int8_t dir = (atomic_get(&cal_expect_dir) != 0)
                     ? expect
                     : (int8_t)(raw * (atomic_get(&cal_dir_position) != 0 ? -1 : 1));
    int8_t allowed = limit_dir(atomic_get(&position_count));

    if (allowed != 0 && dir != allowed && !stroke_active && expect == 0) {
      /* First pulse of a new stroke at a limit disagrees with the stored
       * mapping, so the mapping is stale. Re-latch it from this pulse. */
      atomic_set(&cal_dir_position, raw != allowed);
      schedule_position_save();
      dir = allowed;
    }

    if (allowed != 0 && dir != allowed) {
      /* A limit cannot be passed, so a pulse away from it is a miscount and
       * is ignored. This keeps 0% from going negative. */
#ifdef CONFIG_GRMP_DEBUG_LOG
      printk("Miscount ignored t=%lldms dir=%d pos=%d\n", (long long)now_ms,
             (int)dir, (int)atomic_get(&position_count));
#endif
    } else {
      if (!stroke_active) {
        stroke_active = true;
        stroke_start_ms = now_ms;
        stroke_mixed = false;
      } else if (dir != stroke_dir_active &&
                 atomic_get(&position_count) >
                     atomic_get(&cal_min_position) + CLOSED_MARGIN_COUNTS) {
        /* A bounce at the closed stop does not make the stroke mixed, so the
         * closed-stop reset can still apply. */
        stroke_mixed = true;
      }
      stroke_dir_active = dir;
      if (dir > 0) {
        atomic_inc(&position_count);
        atomic_set(&last_direction, DIRECTION_CW);
      } else {
        atomic_dec(&position_count);
        atomic_set(&last_direction, DIRECTION_CCW);
      }
      record_count(now_ms, dir);
      schedule_position_save();
#ifdef CONFIG_GRMP_DEBUG_LOG
      printk("Pulse t=%lldms raw=%d dir=%d expect=%d cal_dir_pos=%d allowed=%d pos=%d\n",
             (long long)now_ms, (int)raw, (int)dir, (int)expect,
             (int)atomic_get(&cal_dir_position), (int)allowed,
             (int)atomic_get(&position_count));
#endif
    }
    pending_event = HALL_EVENT_NONE;
  } else {
    pending_event = event;
    pending_event_ms = now_ms;
  }
}

static void hall_a_irq_handler(const struct device *dev,
                               struct gpio_callback *cb, uint32_t pins) {
  ARG_UNUSED(dev);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);
#ifdef CONFIG_BT_DEBUG_LOG
  printk("HALL_A edge t=%lldms\n", (long long)k_uptime_get());
#endif
  hall_edge(HALL_EVENT_A, k_uptime_get());
  k_work_submit(&adv_update_work);
}

static void hall_b_irq_handler(const struct device *dev,
                               struct gpio_callback *cb, uint32_t pins) {
  ARG_UNUSED(dev);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);
#ifdef CONFIG_BT_DEBUG_LOG
  printk("HALL_B edge t=%lldms\n", (long long)k_uptime_get());
#endif
  hall_edge(HALL_EVENT_B, k_uptime_get());
  k_work_submit(&adv_update_work);
}

static int configure_input(const struct gpio_dt_spec *spec) {
  if (!device_is_ready(spec->port)) {
    return -ENODEV;
  }

  return gpio_pin_configure_dt(spec, GPIO_INPUT);
}

/* Starts a calibration sweep. The next pulse must count in `expect` direction
 * (+1 up after CAL_MIN, -1 down after CAL_MAX), which fixes cal_dir_position. */
static void begin_cal_sweep(int8_t expect) {
  atomic_set(&cal_expect_dir, expect);
  cal_confirm_raw = 0;
  cal_confirm_count = 0;
  if (IS_ENABLED(CONFIG_GRMP_STROKE_TIMING)) {
    atomic_set(&stop_gap_ms[STOP_GAP_IDX(expect)], STOP_GAP_INITIAL_MS);
    atomic_set(&stop_gap_learning, expect);
  }
  have_last_count = false;
  last_open_full = false;
  full_open_count = 0;
  full_open_next = 0;
  pending_event = HALL_EVENT_NONE;
}

/* Button A marks the current position as 0%; button B marks it as 100%. */
static void cal_button_irq_handler(const struct device *dev,
                                   struct gpio_callback *cb, uint32_t pins) {
  int32_t position = atomic_get(&position_count);
  bool state_changed = false;

  ARG_UNUSED(dev);
  ARG_UNUSED(cb);

  if ((pins & BIT(cal_min_button.pin)) != 0U) {
    /* Reset all calibration positions to 0 when the minimum button is pressed. This is an init state for calibration.
       The cal max position button should be triggered to set the open position count. */
    state_changed = atomic_get(&position_count) != 0 ||
                    atomic_get(&cal_min_position) != 0 ||
                    atomic_get(&cal_max_position) != 0;
    atomic_set(&position_count, 0);
    atomic_set(&cal_min_position, 0);
    atomic_set(&cal_max_position, 0);
    begin_cal_sweep(1);
    if (IS_ENABLED(CONFIG_GRMP_STROKE_TIMING)) {
      cal_sweep_start_ms = k_uptime_get();
      atomic_set(&cal_close_pending, 0);
    }
  }
  if ((pins & BIT(cal_max_button.pin)) != 0U) {
    if (IS_ENABLED(CONFIG_GRMP_STROKE_TIMING) && cal_sweep_start_ms != 0) {
      int64_t measured_ms = k_uptime_get() - cal_sweep_start_ms;

      if (measured_ms > 0) {
        atomic_set(&cal_stroke_ms, (atomic_val_t)measured_ms);
        state_changed = true;
      }
      cal_sweep_start_ms = 0;
    }
    state_changed |= atomic_get(&cal_max_position) != position;
    atomic_set(&cal_max_position, position);
    if (IS_ENABLED(CONFIG_GRMP_STROKE_TIMING)) {
      atomic_set(&cal_close_pending, 1);
    }
    begin_cal_sweep(-1);
  }

  if (state_changed) {
    schedule_position_save();
  }
  k_work_submit(&adv_update_work);
  adv_request_repeat();
}

/* Build a fixed BLE identity (random static) address from Nordic's
 * factory-programmed, chip-unique FICR DEVICEADDR registers, and register it
 * as the default identity before bt_enable(). Without this, bt_enable()
 * would generate a brand-new random static address from the CSPRNG on every
 * boot (this project has no settings/flash subsystem to persist one across
 * power cycles), so the advertised address would change every power-up.
 */
static int configure_static_ble_identity(void) {
  bt_addr_le_t addr = {.type = BT_ADDR_LE_RANDOM};
  uint32_t addr_lo = nrf_ficr_deviceaddr_get(NRF_FICR, 0);
  uint32_t addr_hi = nrf_ficr_deviceaddr_get(NRF_FICR, 1);

  addr.a.val[0] = (uint8_t)(addr_lo & 0xFF);
  addr.a.val[1] = (uint8_t)((addr_lo >> 8) & 0xFF);
  addr.a.val[2] = (uint8_t)((addr_lo >> 16) & 0xFF);
  addr.a.val[3] = (uint8_t)((addr_lo >> 24) & 0xFF);
  addr.a.val[4] = (uint8_t)(addr_hi & 0xFF);
  addr.a.val[5] = (uint8_t)((addr_hi >> 8) & 0xFF);
  /* Random static address: the two most significant bits must be 1. */
  addr.a.val[5] |= 0xC0;

  int id = bt_id_create(&addr, NULL);
  if (id < 0) {
    return id;
  }

  bt_addr_to_str(&addr.a, ble_mac_str, sizeof(ble_mac_str));
  printk("BLE MAC address: %s\n", ble_mac_str);

  return id;
}

static void bt_ready(int err) {
  if (err) {
#ifdef CONFIG_GRMP_DEBUG_LOG
    printk("Bluetooth init failed (err %d)\n", err);
#endif
    return;
  }

#ifdef CONFIG_GRMP_DEBUG_LOG
  printk("Bluetooth initialized\n");
#endif
  atomic_set(&bluetooth_ready, 1);
  if (ota_requested) {
    ota_window_begin();
  }
  k_work_submit(&adv_update_work);
#ifdef CONFIG_GRMP_DEBUG_LOG
  printk("Position sensor ready, advertising in bursts as %s\n", DEVICE_NAME);
#endif
}

int main(void) {
  int err;

#ifdef CONFIG_BT_DEBUG_LOG
  printk("Starting Magnetic Position Sensor\n");
#endif

  err = init_position_storage();
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Position storage initialization failed (err %d)\n", err);
#endif
    return err;
  }

  err = restore_position_state();
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Position state restore failed (err %d)\n", err);
#endif
    return err;
  }

  k_work_init(&adv_update_work, adv_update_work_handler);
  k_work_init_delayable(&adv_stop_work, adv_stop_work_handler);
  k_work_init_delayable(&adv_heartbeat_work, adv_heartbeat_work_handler);
  k_work_init_delayable(&adv_repeat_work, adv_repeat_work_handler);
  k_work_init_delayable(&ota_window_end_work, ota_window_end_handler);
  k_work_init(&ota_restart_work, ota_window_restart_handler);
  k_work_init_delayable(&position_save_work, position_save_work_handler);
  k_work_init_delayable(&ota_reset_work, ota_reset_work_handler);
  k_work_init_delayable(&direction_stop_work, direction_stop_work_handler);
  k_work_init(&stop_gap_save_work, stop_gap_save_work_handler);
  if (IS_ENABLED(CONFIG_GRMP_STROKE_TIMING)) {
    restore_stop_gap();
    restore_cal_stroke();
  }

  if (!device_is_ready(battery_adc)) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Battery ADC not ready\n");
#endif
    return -1;
  }

  err = adc_channel_setup(battery_adc, &battery_adc_cfg);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure battery ADC (err %d)\n", err);
#endif
    return -1;
  }

  err = configure_input(&hall_a);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure HALL_A (err %d)\n", err);
#endif
    return -1;
  }

  err = configure_input(&hall_b);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure HALL_B (err %d)\n", err);
#endif
    return -1;
  }

  err = gpio_pin_interrupt_configure_dt(&hall_a, GPIO_INT_EDGE_TO_ACTIVE);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure HALL_A interrupt (err %d)\n", err);
#endif
    return -1;
  }

  err = gpio_pin_interrupt_configure_dt(&hall_b, GPIO_INT_EDGE_TO_ACTIVE);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure HALL_B interrupt (err %d)\n", err);
#endif
    return -1;
  }

  gpio_init_callback(&hall_a_irq_cb, hall_a_irq_handler, BIT(hall_a.pin));

  err = gpio_add_callback(hall_a.port, &hall_a_irq_cb);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to add HALL_A callback (err %d)\n", err);
#endif
    return -1;
  }

  gpio_init_callback(&hall_b_irq_cb, hall_b_irq_handler, BIT(hall_b.pin));

  err = gpio_add_callback(hall_b.port, &hall_b_irq_cb);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to add HALL_B callback (err %d)\n", err);
#endif
    return -1;
  }

  err = configure_input(&cal_min_button);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure CAL_MIN button (err %d)\n", err);
#endif
    return -1;
  }

  err = configure_input(&cal_max_button);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure CAL_MAX button (err %d)\n", err);
#endif
    return -1;
  }

  err = configure_input(&ota_button);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure OTA button (err %d)\n", err);
#endif
    return -1;
  }
  ota_requested = gpio_pin_get_dt(&ota_button) > 0;
  bt_conn_cb_register(&ota_conn_cb);

  if (!ota_requested) {
    gpio_init_callback(&ota_button_irq_cb, ota_button_irq_handler,
                       BIT(ota_button.pin));
    err = gpio_add_callback(ota_button.port, &ota_button_irq_cb);
    if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
      printk("Failed to add OTA button callback (err %d)\n", err);
#endif
      return -1;
    }
    err = gpio_pin_interrupt_configure_dt(&ota_button, GPIO_INT_EDGE_BOTH);
    if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
      printk("Failed to configure OTA button interrupt (err %d)\n", err);
#endif
      return -1;
    }
  }

  err =
      gpio_pin_interrupt_configure_dt(&cal_min_button, GPIO_INT_EDGE_TO_ACTIVE);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure CAL_MIN interrupt (err %d)\n", err);
#endif
    return -1;
  }

  err =
      gpio_pin_interrupt_configure_dt(&cal_max_button, GPIO_INT_EDGE_TO_ACTIVE);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to configure CAL_MAX interrupt (err %d)\n", err);
#endif
    return -1;
  }

  gpio_init_callback(&cal_button_irq_cb, cal_button_irq_handler,
                     BIT(cal_min_button.pin) | BIT(cal_max_button.pin));

  err = gpio_add_callback(cal_min_button.port, &cal_button_irq_cb);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to add calibration button callback (err %d)\n", err);
#endif
    return -1;
  }

  maybe_refresh_battery(true);

  err = configure_static_ble_identity();
  if (err < 0) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Failed to set static BLE identity (err %d)\n", err);
    return -1;
#endif
  }

  /* Initialize the Bluetooth Subsystem */
  err = bt_enable(bt_ready);
  if (err) {
#ifdef CONFIG_BT_DEBUG_LOG
    printk("Bluetooth init failed (err %d)\n", err);
#endif
  }
}
