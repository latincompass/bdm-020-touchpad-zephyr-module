#pragma once

#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>

struct mxt_touch {
    uint16_t x;
    uint16_t y;
    bool touching;
    bool pending;
};

struct mxt_data {
    const struct device *dev;
    struct gpio_callback gpio_cb;
    struct k_work work;
    struct k_work_delayable poll_work;
    struct mxt_touch touch[2];
    bool prev_any_touching;

    uint16_t t5_message_processor_address;
    uint8_t t5_msg_size;
    uint16_t t44_message_count_address;
    uint16_t t7_powerconfig_address;
    uint16_t t8_acquisitionconfig_address;
    uint16_t t100_multiple_touch_touchscreen_address;
    uint16_t t100_first_report_id;
    uint8_t t100_report_ids;

    /* On-chip gesture processors (T24 one-touch gesture / T93 touch sequence). */
    uint16_t t24_address;
    uint16_t t93_address;
    uint8_t t24_size;
    uint8_t t24_report_id;
    uint8_t t24_report_ids;
    uint8_t t93_size;
    uint8_t t93_report_id;
    uint8_t t93_report_ids;

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
    /* Read-only T24/T93/T15 object-table probe. */
    uint16_t t15_address;
    uint8_t t15_report_ids;
    uint8_t num_objects;
    bool t24_probe_ready;
    bool prev_t100_detect;
    /* Banner state machine: repeat until the BLE split link is up. */
    uint8_t probe_phase; /* 0=wait, 1=banner, 2=gap, 3=live */
    uint8_t probe_round;
    uint8_t probe_idx;
    int64_t probe_next_ms;
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
    /* XY-source probe: T100 message X deltas -> REL_X, direct-block X deltas
     * -> REL_Y, so one finger stroke reveals which source carries real motion. */
    int16_t probe_t100_dx;
    int16_t probe_direct_dx;
    uint16_t probe_t100_x[2];
    uint16_t probe_direct_x[2];
    bool probe_t100_seen[2];
    bool probe_direct_seen[2];
#endif

    /* Direct-block relative cursor output (2/3 sensor counts, remainder kept). */
    uint16_t direct_last_x[2];
    uint16_t direct_last_y[2];
    bool direct_has_last[2];
    int16_t rel_rem_x;
    int16_t rel_rem_y;

    /* Double-tap detection from hardware contact down/up (raw[0]).
     * Single taps never click; two valid taps within 250 ms emit one click. */
    bool contact_down[2];
    uint16_t contact_x0[2];
    uint16_t contact_y0[2];
    int64_t contact_start_ms[2];
    int64_t last_tap_ms;
    int64_t last_click_ms;
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_CLICK_SELFTEST)
    bool selftest_done;
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_EDGE_DIAG)
    int8_t diag_last_cat;
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MEM_SCAN)
    /* Full address range to snapshot, derived from the object table. */
    uint16_t mem_scan_start;
    uint16_t mem_scan_end;
#endif
};

struct mxt_config {
    const struct i2c_dt_spec bus;
    const struct gpio_dt_spec chg;
    const struct gpio_dt_spec reset;
    const uint8_t idle_acq_time;
    const uint8_t active_acq_time;
    const uint8_t active_to_idle_timeout;
    const uint8_t charge_time;
    const uint8_t gain;
    const uint8_t touch_threshold;
    const uint8_t touch_hysteresis;
    const bool swap_xy;
    const bool invert_x;
    const bool invert_y;
    const bool repeat_each_cycle;
};

#define MXT_REG_INFORMATION_BLOCK (0)

// These are peacock specific, they are used for handling CPI calculations.
#define MXT_SENSOR_WIDTH_MM 52  // 156
#define MXT_SENSOR_HEIGHT_MM 23 // 91

struct mxt_object_table_element {
    uint8_t type;
    uint16_t position;
    uint8_t size_minus_one;
    uint8_t instances_minus_one;
    uint8_t report_ids_per_instance;
} __packed;

struct mxt_information_block {
    uint8_t family_id;
    uint8_t variant_id;
    uint8_t version;
    uint8_t build;
    uint8_t matrix_x_size;
    uint8_t matrix_y_size;
    uint8_t num_objects;
} __packed;

struct mxt_message {
    uint8_t report_id;
    uint8_t data[5];
} __packed;

struct mxt_message_count {
    uint8_t count;
} __packd;

struct mxt_gen_encryptionstatus_t2 {
    uint16_t status;
    uint8_t payloadcrc[3];
    uint8_t enccustcrc[3];
    uint8_t error;
} __packed;

struct mxt_gen_commandprocessor_t6 {
    uint8_t reset;
    uint8_t backupnv;
    uint8_t calibrate;
    uint8_t reportall;
    uint8_t debugctrl;
    uint8_t diagnostic;
    uint8_t debugctrl2;
} __packed;

struct mxt_gen_powerconfig_t7 {
    uint8_t idleacqint;
    uint8_t actacqint;
    uint8_t actv2idleto;
    uint8_t cfg;
    uint8_t cfg2;
    uint8_t idleacqintfine;
    uint8_t actvaqintfine;
} __packed;

#define MXT_T7_CFG_INITACTV BIT(7)
#define MXT_T7_CFG_OVFRPTSUP BIT(6)
#define MXT_T7_CFG_ACTV2IDLETOMSB_SHIFT 2
#define MXT_T7_CFG_ACTV2IDLETOMSB_MASK 0x3C
#define MXT_T7_CFG_ACTVPIPEEN BIT(1)
#define MXT_T7_CFG_IDLEPIPEEN BIT(0)

struct mxt_gen_acquisitionconfig_t8 {
    uint8_t chrgtime;
    uint8_t reserved;
    uint8_t tchdrift;
    uint8_t driftst;
    uint8_t tchautocal;
    uint8_t sync;
    uint8_t acthcalst;
    uint8_t acthcalsthr;
    uint8_t atchfrccalthr;
    uint8_t atchfrccalratio;
    uint8_t measallow;
    uint8_t reserved2[3];
    uint8_t cfg;
} __packed;

struct mxt_spt_cteconfig_t46 {
    uint8_t reserved[2];
    uint8_t idlesyncsperx;
    uint8_t activesyncsperx;
    uint8_t adcspersync;
    uint8_t piusesperadc;
    uint8_t xslew;
    uint16_t syncdelay;
    uint8_t xvoltage;
    uint8_t reserved2;
    uint8_t inrushcfg;
    uint8_t reserved3[6];
    uint8_t cfg;
} __packed;

struct mxt_touch_multiscreen_t100 {
    uint8_t ctrl;
    uint8_t cfg1;
    uint8_t scraux;
    uint8_t tchaux;
    uint8_t tcheventcfg;
    uint8_t akscfg;
    uint8_t numtch;
    uint8_t xycfg;
    uint8_t xorigin;
    uint8_t xsize;
    uint8_t xpitch;
    uint8_t xlocip;
    uint8_t xhiclip;
    uint16_t xrange;
    uint8_t xedgecfg;
    uint8_t xedgedist;
    uint8_t dxxedgecfg;
    uint8_t dxxedgedist;
    uint8_t yorigin;
    uint8_t ysize;
    uint8_t ypitch;
    uint8_t ylocip;
    uint8_t yhiclip;
    uint16_t yrange;
    uint8_t yedgecfg;
    uint8_t yedgedist;
    uint8_t gain;
    uint8_t dxgain;
    uint8_t tchthr;
    uint8_t tchhyst;
    uint8_t intthr;
    uint8_t noisesf;
    uint8_t cutoffthr;
    uint8_t mrgthr;
    uint8_t mrgthradjstr;
    uint8_t mrghyst;
    uint8_t dxthrsf;
    uint8_t tchdidown;
    uint8_t tchdiup;
    uint8_t nexttchdi;
    uint8_t calcfg;
    uint8_t jumplimit;
    uint8_t movfilter;
    uint8_t movsmooth;
    uint8_t movpred;
    uint16_t movhysti;
    uint16_t movhystn;
    uint8_t amplhyst;
    uint8_t scrareahyst;
    uint8_t intthryst;
    uint8_t xedgecfghi;
    uint8_t xedgedisthi;
    uint8_t dxxedgecfghi;
    uint8_t dxxedgedisthi;
    uint8_t yedgecfghi;
    uint8_t yedgedisthi;
    uint8_t cfg2;
    uint8_t movhystcfg;
    uint8_t amplcoeff;
    uint8_t amploffset;
    uint8_t jumplimitmov;
    uint16_t jlmmovthr;
    uint8_t jlmmovintthr;
} __packed;

#define MXT_T100_CTRL_SCANEN BIT(7)
#define MXT_T100_CTRL_DISSCRMSG0 BIT(2)
#define MXT_T100_CTRL_RPTEN BIT(1)
#define MXT_T100_CTRL_ENABLE BIT(0)

#define MXT_T100_CFG_INVERTX BIT(7)
#define MXT_T100_CFG_INVERTY BIT(6)
#define MXT_T100_CFG_SWITCHXY BIT(5)
#define MXT_T100_CFG_DISLOCK BIT(4)
#define MXT_T100_CFG_ATCHTHRSEL BIT(3)
#define MXT_T100_CFG_RPTEACHCYCLE BIT(0)

// Touch events reported in the t100 messages
enum t100_touch_event { NO_EVENT, MOVE, UNSUP, SUP, DOWN, UP, UNSUPSUP, UNSUPUP, DOWNSUP, DOWNUP };
