#define DT_DRV_COMPAT microchip_maxtouch_bdm_020

#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/init.h>
#include <zephyr/input/input.h>
#include <zephyr/sys/byteorder.h>

#include <zephyr/logging/log.h>

#include "input_maxtouch.h"

LOG_MODULE_REGISTER(maxtouch, CONFIG_INPUT_LOG_LEVEL);

#define MXT_RESET_HOLD_MS 10
#define MXT_READY_TIMEOUT_MS 200

static int mxt_seq_read(const struct device *dev, const uint16_t addr, void *buf,
                        const uint8_t len) {
    const struct mxt_config *config = dev->config;
    const uint16_t addr_lsb = sys_cpu_to_le16(addr);
    return i2c_write_read_dt(&config->bus, &addr_lsb, sizeof(addr_lsb), buf, len);
}

static int mxt_seq_write(const struct device *dev, const uint16_t addr, void *buf,
                         const uint8_t len) {
    const struct mxt_config *config = dev->config;
    struct i2c_msg msg[2];

    const uint16_t addr_lsb = sys_cpu_to_le16(addr);
    msg[0].buf = (uint8_t *)&addr_lsb;
    msg[0].len = 2U;
    msg[0].flags = I2C_MSG_WRITE;

    msg[1].buf = (uint8_t *)buf;
    msg[1].len = len;
    msg[1].flags = I2C_MSG_WRITE | I2C_MSG_STOP;

    return i2c_transfer_dt(&config->bus, msg, 2);
}

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MEM_SCAN)
#define MXT_SCAN_SIZE 0x0800

static uint8_t mxt_scan_base[MXT_SCAN_SIZE];
static uint8_t mxt_scan_now[MXT_SCAN_SIZE];

static void mxt_mem_snapshot(const struct device *dev, uint8_t *buf) {
    struct mxt_data *data = dev->data;
    for (uint16_t a = data->mem_scan_start; a < data->mem_scan_end; a += 16) {
        mxt_seq_read(dev, a, &buf[a - data->mem_scan_start], 16);
    }
}

static void mxt_mem_scan_run(const struct device *dev) {
    struct mxt_data *data = dev->data;
    mxt_mem_snapshot(dev, mxt_scan_now);
    LOG_DBG("MEMSCAN: changed bytes (addr: old->new)");
    uint16_t changes = 0;
    for (uint16_t a = data->mem_scan_start; a < data->mem_scan_end; a++) {
        uint16_t i = a - data->mem_scan_start;
        if (mxt_scan_base[i] != mxt_scan_now[i]) {
            LOG_DBG("  %04X: %02X -> %02X", a, mxt_scan_base[i], mxt_scan_now[i]);
            if (++changes >= 64) {
                LOG_WRN("  ... truncated");
                break;
            }
        }
    }
    LOG_DBG("MEMSCAN done: %u changes", changes);
}
#endif /* CONFIG_INPUT_MICROCHIP_MAXTOUCH_MEM_SCAN */

/* T100 status byte: bit 7 = DETECT, bits 6:4 = tool type, bits 3:0 = event.
 * Matches the Microchip maXTouch object protocol and Linux atmel_mxt_ts. */
#define MXT_T100_DETECT BIT(7)
#define MXT_T100_TYPE_MASK 0x70
#define MXT_T100_TYPE_FINGER 1
#define MXT_T100_TYPE_HOVERING_FINGER 4
#define MXT_RPTID_NOMSG 0xFF

/* maXTouch holds CHG (open-drain, active low) asserted while there are
 * unread messages in the T5 message processor. Reading T44 gives the pending
 * message count, and reading each message from T5 with the object-specific
 * stride acknowledges/de-asserts CHG and yields the T100 touch coordinates.
 *
 * Multi-touch protocol:
 *   MT_SLOT(slot), ABS_X, ABS_Y, ABS_Z(1=contact / 0=lift)
 * for every slot whose contact or coordinates changed, then one sync.
 * ABS_Z gives consumers per-finger lift state; BTN_TOUCH remains the
 * aggregate transition strobe.
 */
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
/* Read-only T24/T93 probe encoding (no SWD/RTT required). The banner repeats
 * three times so the BLE split link has time to come up; every round starts
 * with four UP steps as a sync header.
 *   UP    (REL_Y -30) x4 = start of a banner round
 *   DOWN  (REL_Y +30)    = byte separator
 *   RIGHT (REL_X +30)    = bit 1
 *   LEFT  (REL_X -30)    = bit 0
 * Bits are emitted MSB (b3) first, so each byte is 5 cursor steps:
 *   "下,右,左,右,左" = 0b1010 = 0x0A.
 */
#define MXT_PROBE_STEP 30
#define MXT_PROBE_GAP_MS 300
#define MXT_PROBE_START_DELAY_MS 5000
#define MXT_PROBE_ROUND_GAP_MS 2000
#define MXT_PROBE_ROUNDS 3
#define MXT_PROBE_FIELDS 1
#define MXT_PROBE_FIELD_STEPS 2
#define MXT_PROBE_HEADER_STEPS 4
#define MXT_PROBE_END_STEPS 3
#define MXT_PROBE_TOTAL_STEPS \
    (MXT_PROBE_HEADER_STEPS + MXT_PROBE_FIELDS * MXT_PROBE_FIELD_STEPS + MXT_PROBE_END_STEPS)

static void mxt_probe_step_now(const struct device *dev, int16_t dx, int16_t dy) {
    if (dx != 0) {
        input_report_rel(dev, INPUT_REL_X, dx, dy == 0, K_NO_WAIT);
    }
    if (dy != 0) {
        input_report_rel(dev, INPUT_REL_Y, dy, true, K_NO_WAIT);
    }
}

static void mxt_probe_byte(const struct device *dev, uint8_t value) {
    mxt_probe_step_now(dev, 0, MXT_PROBE_STEP);
    for (int bit = 3; bit >= 0; bit--) {
        mxt_probe_step_now(dev, ((value >> bit) & 1) ? MXT_PROBE_STEP : -MXT_PROBE_STEP, 0);
    }
}

static uint8_t mxt_probe_cfg_byte(const struct device *dev, uint16_t addr, uint8_t offset) {
    uint8_t val = 0xFF;
    if (addr != 0 && mxt_seq_read(dev, addr + offset, &val, 1) != 0) {
        val = 0xFF;
    }
    return val;
}

static bool mxt_probe_bool(const struct device *dev, uint8_t idx) {
    const struct mxt_data *data = dev->data;
    uint8_t t24_ctrl = mxt_probe_cfg_byte(dev, data->t24_address, 0);
    uint8_t t93_ctrl = mxt_probe_cfg_byte(dev, data->t93_address, 0);
    switch (idx) {
    case 0:
        return data->t24_size > 0; /* T24 object present */
    case 1:
        return data->t24_report_ids > 0; /* T24 reports to T5 */
    case 2:
        return (t24_ctrl & 0x01) != 0; /* T24 CTRL bit0 = ENABLE */
    case 3:
        return (t24_ctrl & 0x02) != 0; /* T24 CTRL bit1 = RPTEN */
    case 4:
        return (t24_ctrl & 0x80) != 0; /* T24 CTRL bit7 = SWAPXY / cfg flag */
    case 5:
        return data->t93_size > 0; /* T93 object present */
    case 6:
        return (t93_ctrl & 0x01) != 0; /* T93 CTRL bit0 = ENABLE */
    case 7:
        return data->t5_msg_size >= 7; /* T5 stride 7 (with CRC) vs 6 */
    default:
        return false;
    }
}

static void mxt_t24_probe_tick(const struct device *dev) {
    struct mxt_data *data = dev->data;
    int64_t now = k_uptime_get();

    if (data->probe_phase == 0) {
        if (now >= data->probe_next_ms) {
            data->probe_phase = 1;
            data->probe_round = 0;
            data->probe_idx = 0;
            data->probe_next_ms = now;
        }
        return;
    }
    if (data->probe_phase == 2) {
        if (now >= data->probe_next_ms) {
            data->probe_phase = 1;
            data->probe_round++;
            data->probe_idx = 0;
            data->probe_next_ms = now;
        }
        return;
    }
    if (data->probe_phase != 1 || now < data->probe_next_ms) {
        return;
    }
    data->probe_next_ms = now + MXT_PROBE_GAP_MS;

    uint8_t idx = data->probe_idx++;
    if (idx < MXT_PROBE_HEADER_STEPS) {
        mxt_probe_step_now(dev, 0, -MXT_PROBE_STEP);
    } else if (idx < MXT_PROBE_HEADER_STEPS + MXT_PROBE_FIELDS * MXT_PROBE_FIELD_STEPS) {
        uint8_t pos = idx - MXT_PROBE_HEADER_STEPS;
        uint8_t field = pos / MXT_PROBE_FIELD_STEPS;
        uint8_t sub = pos % MXT_PROBE_FIELD_STEPS;
        if (sub == 0) {
            mxt_probe_step_now(dev, 0, MXT_PROBE_STEP);
        } else {
            mxt_probe_step_now(dev, mxt_probe_bool(dev, field) ? MXT_PROBE_STEP
                                                              : -MXT_PROBE_STEP,
                               0);
        }
    } else if (idx < MXT_PROBE_TOTAL_STEPS) {
        mxt_probe_step_now(dev, 0, MXT_PROBE_STEP);
    }

    if (data->probe_idx >= MXT_PROBE_TOTAL_STEPS) {
        if (data->probe_round + 1 < MXT_PROBE_ROUNDS) {
            data->probe_phase = 2;
            data->probe_next_ms = now + MXT_PROBE_ROUND_GAP_MS;
        } else {
            data->probe_phase = 3;
        }
    }
}
#endif

#if !defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
static void mxt_emit_click(const struct device *dev);
#endif

static bool mxt_report_data(const struct device *dev) {
    struct mxt_data *data = dev->data;
    struct mxt_touch *slots = data->touch;
    bool activity = false;
#if !defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
    bool emit_click = false;
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
    if (!data->t24_probe_ready) {
        /* Init-time drain: consume pending messages without emitting steps. */
        return false;
    }
    bool live = (data->probe_phase == 3);
    if (data->t44_message_count_address && data->t5_message_processor_address) {
        uint8_t count = 0;
        if (mxt_seq_read(dev, data->t44_message_count_address, &count, 1) == 0 &&
            count > 0 && count < MXT_RPTID_NOMSG) {
            uint8_t msg[16];
            uint8_t stride = data->t5_msg_size ? data->t5_msg_size : 6U;
            if (stride > sizeof(msg)) {
                stride = sizeof(msg);
            }
            for (int i = 0; i < count; i++) {
                if (mxt_seq_read(dev, data->t5_message_processor_address, msg, stride) != 0 ||
                    msg[0] == MXT_RPTID_NOMSG) {
                    break;
                }
                if (!live) {
                    /* Drain only while the banner is streaming so CHG clears. */
                    continue;
                }
                uint8_t rid = msg[0];
                bool is_t24 = data->t24_report_ids > 0 &&
                              rid >= data->t24_report_id &&
                              rid < (int)data->t24_report_id + data->t24_report_ids;
                bool is_t93 = data->t93_report_ids > 0 &&
                              rid >= data->t93_report_id &&
                              rid < (int)data->t93_report_id + data->t93_report_ids;
                bool is_t100 = data->t100_report_ids > 0 &&
                               rid >= data->t100_first_report_id &&
                               rid < (int)data->t100_first_report_id + data->t100_report_ids;
                if (is_t24) {
                    uint8_t ev = msg[1];
                    if (ev == 0x03) {
                        /* T24 TAP -> RIGHT */
                        mxt_probe_step_now(dev, MXT_PROBE_STEP, 0);
                    } else if (ev == 0x04) {
                        /* T24 DOUBLE_TAP -> LEFT */
                        mxt_probe_step_now(dev, -MXT_PROBE_STEP, 0);
                    } else {
                        /* Any other T24 event -> DOWN + 4-bit event code */
                        mxt_probe_byte(dev, ev);
                    }
                } else if (is_t93) {
                    mxt_probe_byte(dev, msg[1]);
                } else if (is_t100) {
                    bool det = (msg[1] & MXT_T100_DETECT) != 0;
                    if (det && !data->prev_t100_detect) {
                        /* T100 DETECT rising edge -> UP */
                        mxt_probe_step_now(dev, 0, -MXT_PROBE_STEP);
                    }
                    data->prev_t100_detect = det;
                }
            }
            return true;
        }
        return false;
    }
    return false;
#endif

    if (data->t44_message_count_address && data->t5_message_processor_address) {
        uint8_t msg_count = 0;
        int ret = mxt_seq_read(dev, data->t44_message_count_address, &msg_count, 1);
        if (ret < 0) {
            LOG_ERR("Failed to read message count: %d", ret);
        } else {
            if (msg_count > 0 && msg_count < MXT_RPTID_NOMSG) {
                activity = true;
            }
            uint8_t msg[16];
            uint8_t stride = data->t5_msg_size ? data->t5_msg_size : 6U;
            if (stride > sizeof(msg)) {
                stride = sizeof(msg);
            }

            for (int i = 0; i < msg_count; i++) {
                ret = mxt_seq_read(dev, data->t5_message_processor_address, msg, stride);
                if (ret < 0) {
                    LOG_ERR("Failed to drain message %d/%d: %d", i + 1, msg_count, ret);
                    break;
                }

                uint8_t rid = msg[0];
                if (rid == MXT_RPTID_NOMSG || stride < 6) {
                    continue;
                }

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_CLICK)
                /* Hardware gesture events come straight from the chip.
                 * T24 0x04 = DOUBLE_TAP; T93 status != 0 = double tap.
                 * T24 0x03 = TAP is deliberately ignored so single taps
                 * never produce a click. */
                bool is_t24 = data->t24_report_ids > 0 && rid >= data->t24_report_id &&
                              rid < (int)data->t24_report_id + data->t24_report_ids;
                bool is_t93 = data->t93_report_ids > 0 && rid == data->t93_report_id;
                if (is_t24 || is_t93) {
                    bool dbl = is_t24 ? (msg[1] == 0x04) : (msg[1] != 0);
                    if (dbl && k_uptime_get() - data->last_click_ms >= 220) {
                        emit_click = true;
                    }
                    continue;
                }
#endif

                int finger_idx = (int)rid - (int)data->t100_first_report_id - 2;
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MSG_DIAG)
                {
                    bool det = (msg[1] & 0x80) != 0;
                    if (finger_idx >= 0 && finger_idx < 2) {
                        /* T100 touch report -> vertical step */
                        input_report_rel(dev, INPUT_REL_Y, det ? 30 : -30, true, K_NO_WAIT);
                    } else {
                        /* Any other report (T15 key array / button) -> horizontal step */
                        input_report_rel(dev, INPUT_REL_X, det ? -30 : 30, true, K_NO_WAIT);
                    }
                    continue;
                }
#endif
                if (finger_idx < 0 || finger_idx >= 2) {
                    LOG_DBG("msg %d/%d: rid=%d data=%02X %02X %02X %02X %02X", i + 1, msg_count,
                            rid, msg[1], msg[2], msg[3], msg[4], msg[5]);
                    continue;
                }

                uint8_t status = msg[1];
                uint8_t type = (status & MXT_T100_TYPE_MASK) >> 4;
                /* T5/T100 messages are drained to de-assert CHG, but on this
                 * BDM-020 module the live coordinate snapshots at 0x017E /
                 * 0x0184 are the verified touch source. Never let T100 parsing
                 * overwrite those coordinates. */
                LOG_DBG("T100 rid=%d st=0x%02X type=%d d=%02X %02X %02X %02X %02X", rid, status,
                        type, msg[2], msg[3], msg[4], msg[5], msg[6 < stride ? 6 : stride - 1]);
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
                if ((status & MXT_T100_DETECT) &&
                    (type == MXT_T100_TYPE_FINGER || type == MXT_T100_TYPE_HOVERING_FINGER)) {
                    uint16_t x = msg[2] | (msg[3] << 8);
                    if (data->probe_t100_seen[finger_idx]) {
                        data->probe_t100_dx += (int16_t)x - (int16_t)data->probe_t100_x[finger_idx];
                    }
                    data->probe_t100_x[finger_idx] = x;
                    data->probe_t100_seen[finger_idx] = true;
                }
#endif
            }
        }
    }

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MSG_DIAG)
    return activity;
#endif

    /* Author-verified BDM-020 live touch snapshots. Byte layout is
     * [status, y_lo, y_hi, x_lo, x_hi, ..] — Y precedes X on this module. */
    const uint16_t block_addr[2] = {0x017E, 0x0184};
    for (int slot = 0; slot < 2; slot++) {
        uint8_t raw[6] = {0};
        if (mxt_seq_read(dev, block_addr[slot], raw, sizeof(raw)) != 0) {
            continue;
        }
        uint16_t y = raw[1] | (raw[2] << 8);
        uint16_t x = raw[3] | (raw[4] << 8);
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_EDGE_DIAG)
        (void)x;
        (void)y;
        if (slot == 0) {
            uint8_t st = raw[0];
            int8_t cat = (st & 0x80) ? ((st & 0x7F) ? 3 : 1) : ((st & 0x7F) ? 2 : 0);
            if (data->diag_last_cat >= 0 && cat != data->diag_last_cat) {
                int16_t dx = 0;
                int16_t dy = 0;
                switch (cat) {
                case 0: dx = 30; break;  /* 0x00          -> right */
                case 1: dx = -30; break; /* 0x80          -> left  */
                case 2: dy = 30; break;  /* 0x01..0x7F    -> up    */
                case 3: dy = -30; break; /* 0x81..0xFF    -> down  */
                }
                if (dx != 0) {
                    input_report_rel(dev, INPUT_REL_X, dx, dy == 0, K_NO_WAIT);
                }
                if (dy != 0) {
                    input_report_rel(dev, INPUT_REL_Y, dy, true, K_NO_WAIT);
                }
            }
            data->diag_last_cat = cat;
        }
        continue;
#endif
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
        if (data->probe_direct_seen[slot]) {
            data->probe_direct_dx += (int16_t)y - (int16_t)data->probe_direct_x[slot];
        }
        data->probe_direct_x[slot] = y;
        data->probe_direct_seen[slot] = true;
#endif
#if !defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
        /* Proven xyprobe path: emit REL_X/REL_Y directly from the live
         * coordinate snapshots at 2/3 of raw sensor counts with remainder
         * accumulation. No contact-flag gate, no gesture layer. Module is
         * mounted 90 degrees rotated and inverted: physical X is raw[1..2]
         * negated, physical Y is raw[3..4] negated. */
        int32_t raw_dx = 0;
        int32_t raw_dy = 0;
        if (data->direct_has_last[slot]) {
            raw_dx = CLAMP(-((int32_t)y - (int32_t)data->direct_last_y[slot]), -80, 80);
            raw_dy = CLAMP(-((int32_t)x - (int32_t)data->direct_last_x[slot]), -80, 80);
            int32_t tx = raw_dx * 2 + data->rel_rem_x;
            int32_t ty = raw_dy * 2 + data->rel_rem_y;
            int16_t out_x = (int16_t)(tx / 3);
            int16_t out_y = (int16_t)(ty / 3);
            data->rel_rem_x = (int16_t)(tx - (int32_t)out_x * 3);
            data->rel_rem_y = (int16_t)(ty - (int32_t)out_y * 3);
            if (out_x != 0) {
                input_report_rel(dev, INPUT_REL_X, out_x, out_y == 0, K_NO_WAIT);
            }
            if (out_y != 0) {
                input_report_rel(dev, INPUT_REL_Y, out_y, true, K_NO_WAIT);
            }
        }
        data->direct_last_x[slot] = x;
        data->direct_last_y[slot] = y;
        data->direct_has_last[slot] = true;

#endif
            bool lift = (raw[0] & 0x80) != 0;
            bool coord_changed = (x != slots[slot].x || y != slots[slot].y);
            /* The low-7-bit frame counter can stay 0 while a finger is down,
             * so requiring it to be non-zero suppresses real contacts. A
             * coordinate change is the reliable contact indicator; bit 7
             * signals lift-off. */
            bool touching = !lift && (coord_changed || slots[slot].touching ||
                                      (raw[0] & 0x7F) != 0);
            bool prev_touching = slots[slot].touching;
            bool changed = coord_changed || (touching != prev_touching);
            if (changed) {
                slots[slot].x = x;
                slots[slot].y = y;
                slots[slot].touching = touching;
                slots[slot].pending = true;
                activity = true;
            }

#if !defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_ANY_CONTACT_CLICK)
            /* Contact-down edge with no duration or drift filter: any touch
             * the chip reports produces exactly one short click, and the
             * latched touching state keeps it from firing again until lift. */
            int64_t tap_now = k_uptime_get();
            if (touching && !prev_touching &&
                tap_now - data->last_click_ms >= 220) {
                emit_click = true;
            }
#else
            /* Software double-tap fallback from raw[0] contact/lift edges.
             * Coexists with the optional T24/T93 hardware path; both check
             * last_click_ms so a single double-tap can never fire twice. */
            /* Double-tap from the hardware contact/lift bytes confirmed by
             * the EDGE_DIAG run: 0x01..0x7F (bit7=0, frame counter > 0) is a
             * finger contact, 0x81..0xFF (bit7=1) is lift-off. A short,
             * low-net-drift pair is a tap; two taps 60..350 ms apart emit ONE
             * click. A single tap, stroke or hold never clicks. */
            bool hw_contact = (raw[0] & 0x80) == 0 && (raw[0] & 0x7F) != 0;
            int64_t tap_now = k_uptime_get();
            if (data->contact_down[slot] && tap_now - data->contact_start_ms[slot] > 800) {
                data->contact_down[slot] = false;
                data->last_tap_ms = 0;
            }
            if (hw_contact && !data->contact_down[slot]) {
                data->contact_down[slot] = true;
                data->contact_x0[slot] = x;
                data->contact_y0[slot] = y;
                data->contact_start_ms[slot] = tap_now;
            } else if (lift && data->contact_down[slot]) {
                data->contact_down[slot] = false;
                int32_t dx = x > data->contact_x0[slot] ? x - data->contact_x0[slot]
                                                         : data->contact_x0[slot] - x;
                int32_t dy = y > data->contact_y0[slot] ? y - data->contact_y0[slot]
                                                         : data->contact_y0[slot] - y;
                bool is_tap = (dx + dy <= 32) && (tap_now - data->contact_start_ms[slot] <= 350);
                if (is_tap) {
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_SINGLE_TAP_CLICK)
                    /* One confirmed short light tap = one click. The chip
                     * already rejected hover/noise via T100 detection, and
                     * the 220 ms cooldown prevents contact bounce double
                     * clicks. */
                    if (tap_now - data->last_click_ms >= 220) {
                        emit_click = true;
                    }
#else
                    int64_t gap = data->last_tap_ms > 0 ? tap_now - data->last_tap_ms : -1;
                    if (gap >= 60 && gap <= 350 && tap_now - data->last_click_ms >= 220) {
                        emit_click = true;
                        data->last_tap_ms = 0;
                    } else {
                        data->last_tap_ms = tap_now;
                    }
#endif
                }
            }
#endif
#endif
        LOG_DBG("direct%d: s=0x%02X x/y=%d,%d touch=%d pending=%d", slot, raw[0], x, y, touching,
                slots[slot].pending);
    }

#if !defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
    if (emit_click) {
        mxt_emit_click(dev);
        data->last_click_ms = k_uptime_get();
    }
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
    /* Diagnostic probe keeps the touch-key path alive. */
    bool probe_any_touching = false;
    for (int slot = 0; slot < 2; slot++) {
        probe_any_touching |= slots[slot].touching;
    }
    if (probe_any_touching != data->prev_any_touching) {
        input_report_key(dev, INPUT_BTN_TOUCH, probe_any_touching, true, K_NO_WAIT);
    }
    data->prev_any_touching = probe_any_touching;
#else
    /* Direct REL mode: never emit sustained ABS or BTN_TOUCH events. The
     * split listener forwards every event on this device, so a held key would
     * become a held mouse button and turn cursor motion into drag-select.
     * Taps are emitted as a paired press/release pulse in mxt_work_cb. */
#endif
    return activity;
}

#if !defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
static void mxt_emit_click(const struct device *dev) {
    /* ZMK's input_listener only builds/sends an HID mouse report when
     * evt->sync is true. Both press and release MUST be synced separately,
     * otherwise button_set and button_clear cancel in the same report. */
    /* Never use K_FOREVER here: input_report_key runs on the system
     * workqueue, so a stalled split-BLE consumer would deadlock mxt_work_cb
     * and freeze cursor motion permanently. sync=true is what makes ZMK's
     * input_listener emit the HID report; timeout only controls queue wait. */
    input_report_key(dev, INPUT_BTN_TOUCH, true, true, K_NO_WAIT);
    k_sleep(K_MSEC(21));
    input_report_key(dev, INPUT_BTN_TOUCH, false, true, K_NO_WAIT);
}
#endif

static void mxt_work_cb(struct k_work *work) {
    struct mxt_data *data = CONTAINER_OF(work, struct mxt_data, work);
    const struct mxt_config *config = data->dev->config;

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_EDGE_DIAG) || \
    defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MSG_DIAG) || \
    defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
    (void)config;
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MEM_SCAN)
    mxt_mem_scan_run(data->dev);
#endif
    bool activity = mxt_report_data(data->dev);
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_CLICK_SELFTEST)
    if (!data->selftest_done && k_uptime_get() >= 5000) {
        data->selftest_done = true;
        input_report_rel(data->dev, INPUT_REL_X, 60, true, K_NO_WAIT);
        mxt_emit_click(data->dev);
    }
#endif
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_FINGER_PROBE)
    /* T100 message X delta -> cursor X; direct-block X delta -> cursor Y.
     * A horizontal finger stroke therefore reveals which source has real
     * coordinates. Clamp each burst so the cursor stays readable. */
    int16_t dx = CLAMP(data->probe_t100_dx, -40, 40);
    int16_t dy = CLAMP(data->probe_direct_dx, -40, 40);
    data->probe_t100_dx = 0;
    data->probe_direct_dx = 0;
    if (dx != 0 || dy != 0) {
        if (dx != 0) {
            input_report_rel(data->dev, INPUT_REL_X, dx, dy == 0, K_NO_WAIT);
        }
        if (dy != 0) {
            input_report_rel(data->dev, INPUT_REL_Y, dy, true, K_NO_WAIT);
        }
    } else if (activity) {
        input_report_rel(data->dev, INPUT_REL_X, 8, true, K_NO_WAIT);
    }
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
    if (data->t24_probe_ready) {
        k_work_reschedule(&data->poll_work, K_MSEC(30));
    }
#elif defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_EDGE_DIAG) || \
      defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MSG_DIAG)
    k_work_reschedule(&data->poll_work, K_MSEC(20));
#else
    /* Keep polling at 50 Hz while a contact is down or a first tap is still
     * eligible for a double-tap: lift-off may not re-assert CHG, so without
     * this the contact edge would stay latched and the second tap is lost. */
    bool need_tap_poll = false;
    for (int slot = 0; slot < 2; slot++) {
        if (data->contact_down[slot]) {
            need_tap_poll = true;
        }
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_ANY_CONTACT_CLICK)
        if (data->touch[slot].touching) {
            need_tap_poll = true;
        }
#endif
    }
    int64_t poll_now = k_uptime_get();
    if (data->last_tap_ms > 0 && poll_now - data->last_tap_ms <= 380) {
        need_tap_poll = true;
    }
    if (gpio_pin_get_raw(config->chg.port, config->chg.pin) == 0 || need_tap_poll) {
        k_work_reschedule(&data->poll_work, K_MSEC(10));
    }
#endif
}

static void mxt_poll_cb(struct k_work *work) {
    struct k_work_delayable *d = CONTAINER_OF(work, struct k_work_delayable, work);
    struct mxt_data *data = CONTAINER_OF(d, struct mxt_data, poll_work);
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
    if (data->t24_probe_ready) {
        mxt_t24_probe_tick(data->dev);
    }
#endif
    mxt_work_cb(&data->work);
}

static void mxt_gpio_cb(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
    struct mxt_data *data = CONTAINER_OF(cb, struct mxt_data, gpio_cb);
    k_work_submit(&data->work);
}

static int mxt_load_object_table(const struct device *dev, struct mxt_information_block *info) {
    struct mxt_data *data = dev->data;
    int ret = 0;

    ret = mxt_seq_read(dev, MXT_REG_INFORMATION_BLOCK, info, sizeof(struct mxt_information_block));

    if (ret < 0) {
        LOG_ERR("Failed to load the info block: %d", ret);
        return ret;
    }

    // LOG_HEXDUMP_DBG(info, sizeof(struct mxt_information_block), "info block");
    LOG_DBG("Found a maXTouch: family %d, variant %d, version %d. Matrix size: "
            "%d/%d and num of objects %d",
            info->family_id, info->variant_id, info->version, info->matrix_x_size,
            info->matrix_y_size, info->num_objects);

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MEM_SCAN)
    data->mem_scan_start = 0;
    data->mem_scan_end = 0;
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
    data->num_objects = info->num_objects;
#endif
    uint8_t report_id = 1;
    uint16_t object_addr =
        sizeof(struct mxt_information_block); // Object table starts after the info block
    for (int i = 0; i < info->num_objects; i++) {
        struct mxt_object_table_element obj_table;

        ret = mxt_seq_read(dev, object_addr, &obj_table, sizeof(obj_table));
        if (ret < 0) {
            LOG_ERR("Failed to load object table %d: %d", i, ret);
            return ret;
        }

        uint16_t addr = sys_le16_to_cpu(obj_table.position);

        uint8_t size = obj_table.size_minus_one + 1;
        uint8_t instances = obj_table.instances_minus_one + 1;
        uint8_t report_ids = obj_table.report_ids_per_instance * instances;
        uint16_t end = addr + size * instances;
        // /* Full object metadata. The [017E]/[0184] markers show which object
        //  * instance owns the two touch-report blocks. */
        // LOG_DBG("OBJ %2d type=%3d entry@0x%04X pos=0x%04X size=%3d inst=%3d "
        //         "span=0x%04X..0x%04X rid_first=%d rid_cnt=%d",
        //         i, obj_table.type, object_addr, addr, size, instances, addr, end, report_id,
        //         report_ids);
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MEM_SCAN)
        data->mem_scan_end = MAX(data->mem_scan_end, end);
#endif

        switch (obj_table.type) {
        case 5:
            data->t5_message_processor_address = addr;
            /* T5 message stride is the object size minus the trailing CRC byte
             * (except old 0x80 family < V2.0, which keeps it). Reading a fixed
             * 6 bytes desynchronises the FIFO if the real stride is 7. */
            data->t5_msg_size = obj_table.size_minus_one + 1;
            if (!(info->family_id == 0x80 && info->version < 0x20)) {
                data->t5_msg_size -= 1;
            }
            if (data->t5_msg_size < 6) {
                data->t5_msg_size = 6;
            }
            LOG_DBG("T5 addr=0x%04X obj_size=%d msg_stride=%d", addr,
                    obj_table.size_minus_one + 1, data->t5_msg_size);
            break;
        case 44:
            data->t44_message_count_address = addr;
            break;
        case 7:
            data->t7_powerconfig_address = addr;
            break;
        case 8:
            data->t8_acquisitionconfig_address = addr;
            break;
        case 100:
            data->t100_multiple_touch_touchscreen_address = addr;
            data->t100_first_report_id = report_id;
            data->t100_report_ids = report_ids;
            break;
        case 24:
            data->t24_address = addr;
            data->t24_size = size;
            data->t24_report_id = report_id;
            data->t24_report_ids = report_ids;
            break;
        case 93:
            data->t93_address = addr;
            data->t93_size = size;
            data->t93_report_id = report_id;
            data->t93_report_ids = report_ids;
            break;
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
        case 15:
            data->t15_address = addr;
            data->t15_report_ids = report_ids;
            break;
#endif
        }

        object_addr += sizeof(obj_table);
        report_id += obj_table.report_ids_per_instance * (obj_table.instances_minus_one + 1);
    }

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MEM_SCAN)
    if (data->mem_scan_end > MXT_SCAN_SIZE) {
        LOG_ERR("MEMSCAN: span end 0x%04X exceeds MXT_SCAN_SIZE 0x%04X, capping",
                data->mem_scan_end, MXT_SCAN_SIZE);
    }
    data->mem_scan_end = MIN(ROUND_UP(data->mem_scan_end, 16), MXT_SCAN_SIZE);
    LOG_DBG("MEMSCAN range: 0x%04X..0x%04X", data->mem_scan_start, data->mem_scan_end);
#endif

    return 0;
};

static int mxt_load_config(const struct device *dev,
                           const struct mxt_information_block *information) {
    struct mxt_data *data = dev->data;
    const struct mxt_config *config = dev->config;
    int ret;

    if (data->t7_powerconfig_address) {
        struct mxt_gen_powerconfig_t7 t7_conf = {0};
        ret = mxt_seq_read(dev, data->t7_powerconfig_address, &t7_conf, sizeof(t7_conf));
        if (ret < 0) {
            LOG_ERR("Failed to read T7 config: %d", ret);
            return ret;
        }
        LOG_DBG("T7 factory: idle=%d active=%d timeout=%d cfg=0x%02X", t7_conf.idleacqint,
                t7_conf.actacqint, t7_conf.actv2idleto, t7_conf.cfg);

        t7_conf.idleacqint = config->idle_acq_time;
        t7_conf.actacqint = config->active_acq_time;
        t7_conf.actv2idleto = config->active_to_idle_timeout;
        t7_conf.cfg = MXT_T7_CFG_ACTVPIPEEN |
                      MXT_T7_CFG_IDLEPIPEEN; // Enable pipelining in both active and idle mode

        ret = mxt_seq_write(dev, data->t7_powerconfig_address, &t7_conf, sizeof(t7_conf));
        if (ret < 0) {
            LOG_ERR("Failed to set T7 config: %d", ret);
            return ret;
        }
    }

    if (data->t8_acquisitionconfig_address) {
        struct mxt_gen_acquisitionconfig_t8 t8_conf = {0};
        ret = mxt_seq_read(dev, data->t8_acquisitionconfig_address, &t8_conf, sizeof(t8_conf));
        if (ret < 0) {
            LOG_ERR("Failed to read T8 config: %d", ret);
            return ret;
        }
        LOG_DBG("T8 factory: chrgtime=%d tchdrift=%d driftst=%d tchautocal=%d sync=%d "
                "acthcalst=%d acthcalsthr=%d measallow=0x%02X cfg=0x%02X",
                t8_conf.chrgtime, t8_conf.tchdrift, t8_conf.driftst, t8_conf.tchautocal,
                t8_conf.sync, t8_conf.acthcalst, t8_conf.acthcalsthr, t8_conf.measallow,
                t8_conf.cfg);

        t8_conf.chrgtime = config->charge_time;

        // Antitouch detection - reject palms etc..
        t8_conf.acthcalsthr = 50;
        t8_conf.atchfrccalthr = 50;
        t8_conf.atchfrccalratio = 25;

        ret = mxt_seq_write(dev, data->t8_acquisitionconfig_address, &t8_conf, sizeof(t8_conf));
        if (ret < 0) {
            LOG_ERR("Failed to set T8 config: %d", ret);
            return ret;
        }

        struct mxt_gen_acquisitionconfig_t8 t8_veri = {0};
        ret = mxt_seq_read(dev, data->t8_acquisitionconfig_address, &t8_veri, sizeof(t8_veri));
        LOG_DBG("T8 wrote  : chrgtime=%d acthcalsthr=%d atchfrccalthr=%d "
                "atchfrccalratio=%d measallow=0x%02X",
                t8_veri.chrgtime, t8_veri.acthcalsthr, t8_veri.atchfrccalthr,
                t8_veri.atchfrccalratio, t8_veri.measallow);
    }

    if (data->t100_multiple_touch_touchscreen_address) {
        struct mxt_touch_multiscreen_t100 t100_conf = {0};

        ret = mxt_seq_read(dev, data->t100_multiple_touch_touchscreen_address, &t100_conf,
                           sizeof(t100_conf));
        if (ret < 0) {
            LOG_ERR("Failed to load the initial T100 config: %d", ret);
            return ret;
        }

        /* My variant ships with tuned thresholds/gain and a CTRL of 0x8F
         * (SCANEN|RPTEN|ENABLE already set). Overwriting those fields with
         * generic values stops touch detection, so write back the factory
         * config unchanged. */
        LOG_DBG("T100 factory: ctrl=0x%02X numtch=%d gain=%d tchthr=%d tchhyst=%d "
                "xrange=%d yrange=%d xsize=%d ysize=%d",
                t100_conf.ctrl, t100_conf.numtch, t100_conf.gain, t100_conf.tchthr,
                t100_conf.tchhyst, t100_conf.xrange, t100_conf.yrange, t100_conf.xsize,
                t100_conf.ysize);

        t100_conf.gain = config->gain;
        t100_conf.tchthr = config->touch_threshold;
        t100_conf.tchhyst = config->touch_hysteresis;

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_LIGHT_TAP)
        /* A quick light tap only raises the signal for a few frames. The
         * PS5 factory integrator demands many consecutive frames above
         * threshold, so the tap is rejected inside the chip before any T5
         * message or direct-block status changes. One-frame confirmation
         * and zero movement hysteresis let light taps become real contacts. */
        t100_conf.tchdidown = 1;
        t100_conf.tchdiup = 1;
        t100_conf.movhysti = 0;
        t100_conf.movhystn = 0;
#endif

        uint8_t cfg1 = 0;
        cfg1 |= config->swap_xy ? MXT_T100_CFG_SWITCHXY : 0;
        cfg1 |= config->invert_x ? MXT_T100_CFG_INVERTX : 0;
        cfg1 |= config->invert_y ? MXT_T100_CFG_INVERTY : 0;
        t100_conf.cfg1 = cfg1; // handle rotation, and axis inversion in hardware here

        ret = mxt_seq_write(dev, data->t100_multiple_touch_touchscreen_address, &t100_conf,
                            sizeof(t100_conf));
        if (ret < 0) {
            LOG_ERR("Failed to set T100 config: %d", ret);
            return ret;
        }

        struct mxt_touch_multiscreen_t100 t100_veri = {0};
        ret = mxt_seq_read(dev, data->t100_multiple_touch_touchscreen_address, &t100_veri,
                           sizeof(t100_veri));
        LOG_DBG("T100 wrote  : ctrl=0x%02X numtch=%d gain=%d tchthr=%d tchhyst=%d", t100_veri.ctrl,
                t100_veri.numtch, t100_veri.gain, t100_veri.tchthr, t100_veri.tchhyst);
    }

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_CLICK)
    /* Turn on the chip's own gesture engines without replacing the factory
     * tuning: only set CTRL ENABLE|RPTEN (bit0|bit1) so T24/T93 start
     * emitting TAP / DOUBLE_TAP messages on T5. */
    if (data->t24_address && data->t24_size >= 6) {
        uint8_t t24_cfg[32];
        uint8_t len = data->t24_size <= sizeof(t24_cfg) ? data->t24_size : sizeof(t24_cfg);
        ret = mxt_seq_read(dev, data->t24_address, t24_cfg, len);
        if (ret == 0) {
            LOG_DBG("T24 factory: ctrl=0x%02X tap_timeout=%d", t24_cfg[0], t24_cfg[5]);
            t24_cfg[0] |= 0x03;
            ret = mxt_seq_write(dev, data->t24_address, t24_cfg, len);
            if (ret < 0) {
                LOG_ERR("Failed to enable T24: %d", ret);
            }
        }
    }
    if (data->t93_address) {
        uint8_t t93_ctrl = 0;
        ret = mxt_seq_read(dev, data->t93_address, &t93_ctrl, 1);
        if (ret == 0) {
            LOG_DBG("T93 factory: ctrl=0x%02X", t93_ctrl);
            t93_ctrl |= 0x03;
            ret = mxt_seq_write(dev, data->t93_address, &t93_ctrl, 1);
            if (ret < 0) {
                LOG_ERR("Failed to enable T93: %d", ret);
            }
        }
    }
#endif

    return 0;
}

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_I2C_SCAN)
/* Fallback diagnostic: some touchpad variants answer at a different address
 * than the datasheet value. Enable the Kconfig option to log every address
 * that ACKs during init, then set the matching `reg` in the devicetree. */
static void mxt_i2c_scan(const struct device *dev) {
    const struct mxt_config *config = dev->config;
    uint8_t probe_byte = 0x00;
    struct i2c_msg msg = {
        .buf = &probe_byte,
        .len = 1,
        .flags = I2C_MSG_WRITE | I2C_MSG_STOP,
    };

    LOG_DBG("I2C scan: probing 0x08..0x7F on 0x%02X", config->bus.addr);
    for (uint16_t addr = 0x08; addr <= 0x7F; addr++) {
        if (i2c_transfer(config->bus.bus, &msg, 1, addr) == 0) {
            LOG_DBG("I2C ACK at 0x%02X", addr);
        }
    }
    LOG_DBG("I2C scan done");
}
#endif /* CONFIG_INPUT_MICROCHIP_MAXTOUCH_I2C_SCAN */

static int mxt_init(const struct device *dev) {
    struct mxt_data *data = dev->data;
    const struct mxt_config *config = dev->config;

    int ret;

    data->dev = dev;
#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_EDGE_DIAG)
    data->diag_last_cat = -1;
#endif

    if (!i2c_is_ready_dt(&config->bus)) {
        LOG_ERR("i2c bus isn't ready!");
        return -EIO;
    }

    if (!device_is_ready(config->chg.port)) {
        LOG_ERR("CHG GPIO not ready");
        return -EIO;
    }

    /* CHG is an active-low open-drain output. The host must keep it an input
     * at all times and must never drive it, especially around reset when the
     * device briefly uses the line as an input itself. The pull-up to VDDIO
     * comes from the module (and optionally from the GPIO). */
    ret = gpio_pin_configure_dt(&config->chg, GPIO_INPUT);
    if (ret < 0) {
        LOG_ERR("Failed to configure CHG as input: %d", ret);
        return ret;
    }

    if (config->reset.port != NULL) {
        if (!device_is_ready(config->reset.port)) {
            LOG_ERR("RESET GPIO not ready");
            return -EIO;
        }

        /* GPIO_OUTPUT_INACTIVE on an ACTIVE_LOW spec drives the pin high. */
        ret = gpio_pin_configure_dt(&config->reset, GPIO_OUTPUT_INACTIVE);
        if (ret < 0) {
            LOG_ERR("Failed to configure RESET: %d", ret);
            return ret;
        }

        LOG_INF("mXT144U: hardware reset");
        ret = gpio_pin_set_dt(&config->reset, 1); /* logical active => physical low */
        if (ret < 0) {
            return ret;
        }
        k_msleep(MXT_RESET_HOLD_MS);

        ret = gpio_pin_set_dt(&config->reset, 0); /* release; pull-up takes it high */
        if (ret < 0) {
            return ret;
        }

        /* Wait for the device to assert CHG low. Use the *physical* level so
         * this check does not depend on GPIO_ACTIVE_LOW in the devicetree. */
        int timeout = MXT_READY_TIMEOUT_MS;
        while (gpio_pin_get_raw(config->chg.port, config->chg.pin) != 0 && timeout > 0) {
            k_msleep(1);
            timeout--;
        }
        if (timeout <= 0) {
            LOG_ERR("CHG never asserted after reset: check VDD/VDDIO and RESET wiring");
            return -ETIMEDOUT;
        }
        LOG_DBG("CHG asserted %d ms after reset release", MXT_READY_TIMEOUT_MS - timeout);
    } else {
        LOG_DBG("No RESET GPIO: relying on power-on reset (wait for CHG); CHG raw: %d",
                gpio_pin_get_raw(config->chg.port, config->chg.pin));
    }

    /* Small grace period after CHG asserts before the first I2C transfer. */
    k_msleep(5);

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_I2C_SCAN)
    mxt_i2c_scan(dev);
#endif

    struct mxt_information_block info = {0};
    ret = mxt_load_object_table(dev, &info);
    if (ret < 0) {
        LOG_ERR("Failed to load the ojbect table: %d", ret);
        return -EIO;
    }

    gpio_init_callback(&data->gpio_cb, mxt_gpio_cb, BIT(config->chg.pin));
    ret = gpio_add_callback(config->chg.port, &data->gpio_cb);
    if (ret < 0) {
        LOG_ERR("Failed to set DR callback: %d", ret);
        return -EIO;
    }

    k_work_init(&data->work, mxt_work_cb);
    k_work_init_delayable(&data->poll_work, mxt_poll_cb);

    ret = gpio_pin_interrupt_configure_dt(&config->chg, GPIO_INT_EDGE_TO_ACTIVE);
    if (ret < 0) {
        LOG_ERR("Failed to configure interrupt for CHG pin %d", ret);
        return -EIO;
    }

    ret = mxt_load_config(dev, &info);
    if (ret < 0) {
        LOG_ERR("Failed to load default config: %d", ret);
        return -EIO;
    }

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_MEM_SCAN)
    mxt_mem_snapshot(dev, mxt_scan_base);
    LOG_DBG("MEMSCAN baseline captured");
#endif

    // Load any existing messages to clear them, ensure our edge interrupt will fire
    mxt_report_data(dev);

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_T24_PROBE)
    /* Give the split BLE link time to come up, then repeat the object-table
     * banner three times so a late connection still captures a full round. */
    data->t24_probe_ready = true;
    data->probe_phase = 0;
    data->probe_next_ms = k_uptime_get() + MXT_PROBE_START_DELAY_MS;
    k_work_reschedule(&data->poll_work, K_MSEC(30));
#endif

#if defined(CONFIG_INPUT_MICROCHIP_MAXTOUCH_CLICK_SELFTEST)
    /* Schedule one work run after 5 s so the automatic click fires even
     * when nobody touches the pad and CHG never asserts. */
    k_work_reschedule(&data->poll_work, K_SECONDS(5));
#endif

    return 0;
}

#define MXT_INST(n)                                                                                \
    static struct mxt_data mxt_data_##n;                                                           \
    static const struct mxt_config mxt_config_##n = {                                              \
        .bus = I2C_DT_SPEC_INST_GET(n),                                                            \
        .chg = GPIO_DT_SPEC_GET_OR(DT_DRV_INST(n), chg_gpios, {}),                                 \
        .reset = GPIO_DT_SPEC_GET_OR(DT_DRV_INST(n), reset_gpios, {}),                             \
        .idle_acq_time = DT_INST_PROP_OR(n, idle_acq_time_ms, 32),                                 \
        .active_acq_time = DT_INST_PROP_OR(n, active_acq_time_ms, 10),                             \
        .active_to_idle_timeout = DT_INST_PROP_OR(n, active_to_idle_timeout_ms, 50),               \
        .charge_time = DT_INST_PROP_OR(n, charge_time, 14),                                        \
        .gain = DT_INST_PROP_OR(n, gain, 20),                                                      \
        .touch_threshold = DT_INST_PROP_OR(n, touch_threshold, 30),                                \
        .touch_hysteresis = DT_INST_PROP_OR(n, touch_hysteresis, 4),                               \
        .swap_xy = DT_INST_PROP(n, swap_xy),                                                       \
        .invert_x = DT_INST_PROP(n, invert_x),                                                     \
        .invert_y = DT_INST_PROP(n, invert_y),                                                     \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, mxt_init, NULL, &mxt_data_##n, &mxt_config_##n, POST_KERNEL,          \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(MXT_INST)
