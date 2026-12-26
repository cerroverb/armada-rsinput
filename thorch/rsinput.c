// SPDX-License-Identifier: GPL-2.0-only
/*
 * RSInput Gamepad Driver
 *
 * Copyright (C) 2024 Teguh Sobirin <teguh@sobir.in>
 *
 */

#include <linux/completion.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/minmax.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/platform_device.h>
#include <uapi/linux/sched/types.h>

static int update_params=0;

/* MCU release reference; independent of the calibrated evdev maximum. */
#define RSINPUT_TRIGGER_RELEASE 0x610

static int trigger_left_max=RSINPUT_TRIGGER_RELEASE;
static int trigger_left_deadzone=0x0;
static int trigger_left_antideadzone=0x0;

static int trigger_right_max=RSINPUT_TRIGGER_RELEASE;
static int trigger_right_deadzone=0x0;
static int trigger_right_antideadzone=0x0;

static int axis_leftx_min=-0x580;
static int axis_leftx_center=0x0;
static int axis_leftx_max=0x580;
static int axis_leftx_deadzone=0x0;
static int axis_leftx_antideadzone=0x0;

static int axis_lefty_min=-0x580;
static int axis_lefty_center=0x0;
static int axis_lefty_max=0x580;
static int axis_lefty_deadzone=0x0;
static int axis_lefty_antideadzone=0x0;

static int axis_rightx_min=-0x580;
static int axis_rightx_center=0x0;
static int axis_rightx_max=0x580;
static int axis_rightx_deadzone=0x0;
static int axis_rightx_antideadzone=0x0;

static int axis_righty_min=-0x580;
static int axis_righty_center=0x0;
static int axis_righty_max=0x580;
static int axis_righty_deadzone=0x0;
static int axis_righty_antideadzone=0x0;

module_param(update_params,int,0660);

module_param(trigger_left_max,int,0660);
module_param(trigger_left_deadzone,int,0660);
module_param(trigger_left_antideadzone,int,0660);

module_param(trigger_right_max,int,0660);
module_param(trigger_right_deadzone,int,0660);
module_param(trigger_right_antideadzone,int,0660);

module_param(axis_leftx_min,int,0660);
module_param(axis_leftx_center,int,0660);
module_param(axis_leftx_max,int,0660);
module_param(axis_leftx_deadzone,int,0660);
module_param(axis_leftx_antideadzone,int,0660);

module_param(axis_lefty_min,int,0660);
module_param(axis_lefty_center,int,0660);
module_param(axis_lefty_max,int,0660);
module_param(axis_lefty_deadzone,int,0660);
module_param(axis_lefty_antideadzone,int,0660);

module_param(axis_rightx_min,int,0660);
module_param(axis_rightx_center,int,0660);
module_param(axis_rightx_max,int,0660);
module_param(axis_rightx_deadzone,int,0660);
module_param(axis_rightx_antideadzone,int,0660);

module_param(axis_righty_min,int,0660);
module_param(axis_righty_center,int,0660);
module_param(axis_righty_max,int,0660);
module_param(axis_righty_deadzone,int,0660);
module_param(axis_righty_antideadzone,int,0660);

#define INT_SIGN(X) ((X > 0) - (X < 0))

#define FRAME_HEAD_1              0xA5
#define FRAME_HEAD_2              0xD3
#define FRAME_HEAD_3              0x5A
#define FRAME_HEAD_4              0x3D

#define CMD_COMMOD                0x01
#define CMD_STATUS                0x02

#define DATA_COMMOD_VERSION       0x02
#define DATA_COMMOD_SET_PAR       0x05

#define FRAME_POS_SEQ             4
#define FRAME_POS_CMD             5
#define FRAME_POS_LEN_L           6
#define FRAME_POS_LEN_H           7
#define FRAME_POS_DATA_1          8
#define FRAME_POS_DATA_2          9
#define FRAME_POS_DATA_3          10
#define FRAME_POS_DATA_4          11
#define FRAME_POS_DATA_5          12
#define FRAME_POS_DATA_6          13
#define FRAME_POS_DATA_7          14
#define FRAME_POS_DATA_8          15
#define FRAME_POS_DATA_9          16
#define FRAME_POS_DATA_10         17
#define FRAME_POS_DATA_11         18
#define FRAME_POS_DATA_12         19
#define FRAME_POS_DATA_13         20
#define FRAME_POS_DATA_14         21

#define MCU_PKT_SIZE_MIN          9

#define MCU_VERSION_MAX_LEN       64
#define MCU_VERSION_ACK_TIMEOUT_MS 200
#define MCU_INIT_MAX_ATTEMPTS      3

#define RSINPUT_CHORD_STEP_MS 80
#define RSINPUT_CHORD_QUEUE   8

struct rsinput_chord_step {
    unsigned long due;
    unsigned int code;
    int value;
};

struct rsinput_driver {
    struct serdev_device *serdev;
    struct input_dev *input;
    /* Filled from userspace: only libssc can read the IMU behind the sensor DSP. */
    struct input_dev *sensors;
    struct platform_device *platform_dev;
    struct regulator *vdd;
    bool vdd_off;
    struct gpio_desc *boot_gpio;
    struct gpio_desc *enable_gpio;
    struct gpio_desc *reset_gpio;
    bool invert_x;
    bool invert_y;
    bool invert_rx;
    bool invert_ry;
    uint8_t rx_buf[1024];
    size_t rx_len;
    uint8_t sequence_number;
    struct completion version_ack;
    bool version_ack_pending;
    /* Serializes key reports between a status frame and a chord step. */
    spinlock_t report_lock;
    unsigned long buttons;
    /* The options as latched while no affected button was held. */
    bool face_swapped;
    bool back_chorded;
    bool chord_guide, chord_a;
    /* Chord steps not sent yet, in due order. */
    struct delayed_work chord_work;
    struct rsinput_chord_step chord[RSINPUT_CHORD_QUEUE];
    unsigned int chord_len;
    unsigned long chord_last_due;
    /* The release of a dropped press is dropped too. */
    bool chord_dropped;
};

static bool rumble_enable = true;
module_param(rumble_enable, bool, 0660);

/* Without InputPlumber, which remaps these, SDL sees X and Y swapped. */
static bool xbox_face_codes;
module_param(xbox_face_codes, bool, 0644);
MODULE_PARM_DESC(xbox_face_codes, "Send BTN_Y for the top and BTN_X for the left face button");

/* SDL maps BTN_BACK to no button. Step order and length as InputPlumber's xpad target. */
static bool qam_chord;
module_param(qam_chord, bool, 0644);
MODULE_PARM_DESC(qam_chord, "Send Steam's Quick Access chord (Guide, then A) for BTN_BACK");

static const unsigned int keymap[] = {
    BTN_DPAD_UP, BTN_DPAD_DOWN, BTN_DPAD_LEFT, BTN_DPAD_RIGHT,
    BTN_NORTH,   BTN_WEST,	    BTN_EAST,	   BTN_SOUTH,
    BTN_TL,	     BTN_TR,	    BTN_SELECT,	   BTN_START,
    BTN_THUMBL,  BTN_THUMBR,    BTN_MODE,	   BTN_BACK
};

#define RSINPUT_FACE_BITS (BIT(4) | BIT(5))
#define RSINPUT_BACK_BIT  BIT(15)

static unsigned int rsinput_keycode(const struct rsinput_driver *drv, unsigned int index)
{
    unsigned int code = keymap[index];

    if (drv->face_swapped && code == BTN_NORTH)
        return BTN_Y;
    if (drv->face_swapped && code == BTN_WEST)
        return BTN_X;
    return code;
}

/* Called with report_lock held. A key is down while a button or a chord step holds it. */
static bool rsinput_code_held(const struct rsinput_driver *drv, unsigned int code)
{
    for (unsigned int i = 0; i < ARRAY_SIZE(keymap); i++)
        if ((drv->buttons & BIT(i)) && rsinput_keycode(drv, i) == code &&
            !(BIT(i) == RSINPUT_BACK_BIT && drv->back_chorded))
            return true;
    return (drv->chord_guide && code == BTN_MODE) || (drv->chord_a && code == BTN_SOUTH);
}

/* Called with report_lock held. */
static void rsinput_report_code(struct rsinput_driver *drv, unsigned int code)
{
    input_report_key(drv->input, code, rsinput_code_held(drv, code));
}

/* Called with report_lock held. */
static void rsinput_chord_send(struct rsinput_driver *drv, const struct rsinput_chord_step *step)
{
    if (step->code == BTN_MODE)
        drv->chord_guide = step->value;
    else
        drv->chord_a = step->value;
    rsinput_report_code(drv, step->code);
    input_sync(drv->input);
}

/* Called with report_lock held. After a late run the remaining steps keep their spacing. */
static void rsinput_chord_send_due(struct rsinput_driver *drv)
{
    unsigned long step = msecs_to_jiffies(RSINPUT_CHORD_STEP_MS);

    if (!drv->chord_len || time_before(jiffies, drv->chord[0].due))
        return;
    rsinput_chord_send(drv, &drv->chord[0]);
    drv->chord_len--;
    memmove(drv->chord, drv->chord + 1, drv->chord_len * sizeof(drv->chord[0]));
    if (!drv->chord_len && time_after(jiffies, drv->chord_last_due))
        drv->chord_last_due = jiffies;
    if (drv->chord_len && time_before(drv->chord[0].due, jiffies + step)) {
        unsigned long late = jiffies + step - drv->chord[0].due;

        for (unsigned int i = 0; i < drv->chord_len; i++)
            drv->chord[i].due += late;
        drv->chord_last_due += late;
    }
}

/* Called with report_lock held. Chords never overlap; a press without room for its whole chord is dropped. */
static void rsinput_chord_queue(struct rsinput_driver *drv, bool pressed)
{
    unsigned long step = msecs_to_jiffies(RSINPUT_CHORD_STEP_MS);
    unsigned long due = pressed ? jiffies : jiffies + 2 * step;

    if (pressed && drv->chord_len + 4 > RSINPUT_CHORD_QUEUE) {
        drv->chord_dropped = true;
        return;
    }
    if (!pressed && drv->chord_dropped) {
        drv->chord_dropped = false;
        return;
    }
    if (time_before(due, drv->chord_last_due + step))
        due = drv->chord_last_due + step;
    drv->chord[drv->chord_len++] = (struct rsinput_chord_step){ due, pressed ? BTN_MODE : BTN_SOUTH, pressed };
    drv->chord[drv->chord_len++] = (struct rsinput_chord_step){ due + step, pressed ? BTN_SOUTH : BTN_MODE, pressed };
    drv->chord_last_due = due + step;
    mod_delayed_work(system_percpu_wq, &drv->chord_work, 0);
}

static void rsinput_chord_work(struct work_struct *work)
{
    struct rsinput_driver *drv = container_of(to_delayed_work(work),
                                              struct rsinput_driver, chord_work);
    unsigned long flags, next = 0;
    bool more;

    spin_lock_irqsave(&drv->report_lock, flags);
    rsinput_chord_send_due(drv);
    more = drv->chord_len;
    if (more)
        next = drv->chord[0].due;
    spin_unlock_irqrestore(&drv->report_lock, flags);

    if (more)
        mod_delayed_work(system_percpu_wq, &drv->chord_work,
                         time_after(next, jiffies) ? next - jiffies : 0);
}

static uint8_t compute_checksum(const uint8_t *data, size_t len) {
    uint8_t checksum = 0;

    for (size_t i = FRAME_POS_SEQ; i < len - 1; i++) {
        checksum ^= data[i];
    }

    return checksum;
}

static int rsinput_send_command(struct rsinput_driver *drv, uint8_t cmd, const uint8_t *data, size_t len) {
    uint8_t frame[256];
    uint8_t checksum = 0;
    size_t frame_len = 0;

    frame[frame_len++] = FRAME_HEAD_1;
    frame[frame_len++] = FRAME_HEAD_2;
    frame[frame_len++] = FRAME_HEAD_3;
    frame[frame_len++] = FRAME_HEAD_4;

    frame[frame_len++] = drv->sequence_number;
    drv->sequence_number++;

    frame[frame_len++] = cmd;

    frame[frame_len++] = len & 0xFF;
    frame[frame_len++] = (len >> 8) & 0xFF;

    if (data && len) {
        memcpy(&frame[frame_len], data, len);
        frame_len += len;
    }

    checksum = compute_checksum(frame, frame_len + 1);
    frame[frame_len++] = checksum;

    return serdev_device_write_buf(drv->serdev, frame, frame_len);
}

static void rsinput_power_on_mcu(struct rsinput_driver *drv) {
    if (drv->boot_gpio)
        gpiod_set_value_cansleep(drv->boot_gpio, 0);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 0);

    msleep(100);

    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 1);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 1);

    msleep(100);
}

static int rsinput_init_commands(struct rsinput_driver *drv) {
    drv->rx_len = 0;
    const unsigned long timeout = msecs_to_jiffies(MCU_VERSION_ACK_TIMEOUT_MS);
    uint8_t version_request[] = {DATA_COMMOD_VERSION};
    int attempt;
    int error;

    for (attempt = 1; attempt <= MCU_INIT_MAX_ATTEMPTS; attempt++) {
        rsinput_power_on_mcu(drv);

        reinit_completion(&drv->version_ack);
        drv->version_ack_pending = true;
        smp_wmb();

        error = rsinput_send_command(drv, CMD_COMMOD, version_request,
                                     sizeof(version_request));
        if (error < 0) {
            drv->version_ack_pending = false;
            dev_err(&drv->serdev->dev,
                    "Failed to request MCU version: %d\n", error);
            return error;
        }

        if (wait_for_completion_timeout(&drv->version_ack, timeout)) {
            drv->version_ack_pending = false;
            break;
        }

        drv->version_ack_pending = false;
        dev_warn(&drv->serdev->dev,
                 "MCU version handshake timed out (attempt %d/%d)\n",
                 attempt, MCU_INIT_MAX_ATTEMPTS);
    }

    if (attempt > MCU_INIT_MAX_ATTEMPTS) {
        dev_err(&drv->serdev->dev,
                "MCU did not acknowledge version request; not sending params\n");
        return -ETIMEDOUT;
    }

    /* 6-count change threshold, no wait after each report (the MCU sleeps this many ms after every report) */
    uint8_t mcu_params[] = {
        DATA_COMMOD_SET_PAR,
        0x01,
        0x00, 0x00, 0x00, 0x06,
        0x00, 0x00, 0x00, 0x00
    };
    error = rsinput_send_command(drv, CMD_COMMOD, mcu_params, sizeof(mcu_params));
    if (error < 0) {
        dev_err(&drv->serdev->dev, "Failed to set MCU parameters: %d\n", error);
        return error;
    }

    return 0;
}

static void handle_cmd_commod(struct rsinput_driver *drv, const uint8_t *data, size_t payload_length) {
    switch (data[FRAME_POS_DATA_1]) {
        case DATA_COMMOD_VERSION:
            if (payload_length >= 1) {
                char mcu_version[MCU_VERSION_MAX_LEN] = {0};
                size_t version_length = payload_length;
                if (version_length > MCU_VERSION_MAX_LEN - 1) {
                    version_length = MCU_VERSION_MAX_LEN - 1;
                }
                memcpy(mcu_version, &data[FRAME_POS_DATA_1], version_length);
                mcu_version[version_length] = '\0';
                dev_info(&drv->serdev->dev, "MCU Version: %s\n", mcu_version);
            } else {
                dev_err(&drv->serdev->dev, "Invalid MCU version response length\n");
            }
            smp_rmb();
            if (READ_ONCE(drv->version_ack_pending)) {
                complete(&drv->version_ack);
            } else {
                dev_dbg(&drv->serdev->dev,
                        "Ignoring unsolicited MCU version reply (seq 0x%02x)\n",
                        data[FRAME_POS_SEQ]);
            }
            break;
        case DATA_COMMOD_SET_PAR:
            dev_info(&drv->serdev->dev, "MCU parameters set successfully\n");
            break;
        default:
            dev_warn(&drv->serdev->dev, "Unhandled CMD_COMMOD sub-command: 0x%02x\n", data[FRAME_POS_DATA_1]);
            break;
    }
}

static void handle_cmd_status(struct rsinput_driver *drv, const uint8_t *data, size_t payload_length) {
    if (payload_length >= 6) {
    unsigned long keys = data[FRAME_POS_DATA_1] | (data[FRAME_POS_DATA_2] << 8);
    unsigned long current_states = keys, changes, flags;
    int i;

    if (update_params) {
        input_set_abs_params(drv->input, ABS_X,
            INT_SIGN(axis_leftx_min) * ( abs(axis_leftx_min) - axis_leftx_antideadzone ),
            INT_SIGN(axis_leftx_max) * ( abs(axis_leftx_max) - axis_leftx_antideadzone ),
            0, 0);
        input_set_abs_params(drv->input, ABS_Y,
            INT_SIGN(axis_lefty_min) * ( abs(axis_lefty_min) - axis_lefty_antideadzone ),
            INT_SIGN(axis_lefty_max) * ( abs(axis_lefty_max) - axis_lefty_antideadzone ),
             0, 0);
        input_set_abs_params(drv->input, ABS_RX,
            INT_SIGN(axis_rightx_min) * ( abs(axis_rightx_min) - axis_rightx_antideadzone ),
            INT_SIGN(axis_rightx_max) * ( abs(axis_rightx_max) - axis_rightx_antideadzone ),
            0, 0);
        input_set_abs_params(drv->input, ABS_RY,
            INT_SIGN(axis_righty_min) * ( abs(axis_righty_min) - axis_righty_antideadzone ),
            INT_SIGN(axis_righty_max) * ( abs(axis_righty_max) - axis_righty_antideadzone ),
             0, 0);
        input_set_abs_params(drv->input, ABS_Z, 0, trigger_left_max - trigger_left_antideadzone, 0, 30);
        input_set_abs_params(drv->input, ABS_RZ, 0, trigger_right_max - trigger_right_antideadzone, 0, 30);
        update_params = 0;
    }

    spin_lock_irqsave(&drv->report_lock, flags);
    bitmap_xor(&changes, &current_states, &drv->buttons, ARRAY_SIZE(keymap));
    /* A held button keeps the code it was pressed with. */
    if (!(drv->buttons & RSINPUT_FACE_BITS))
        drv->face_swapped = READ_ONCE(xbox_face_codes);
    if (changes & current_states & RSINPUT_BACK_BIT)
        drv->back_chorded = READ_ONCE(qam_chord);
    drv->buttons = current_states;

    for_each_set_bit(i, &changes, ARRAY_SIZE(keymap)) {
        if (BIT(i) == RSINPUT_BACK_BIT && drv->back_chorded)
            rsinput_chord_queue(drv, current_states & BIT(i));
        else
            rsinput_report_code(drv, rsinput_keycode(drv, i));
    }

    int16_t raw_trig_l = (data[FRAME_POS_DATA_3] | (data[FRAME_POS_DATA_4] << 8));
    int16_t z = RSINPUT_TRIGGER_RELEASE - raw_trig_l;
    z = ( z < trigger_left_deadzone ) ? 0 : z - trigger_left_antideadzone;

    int16_t raw_trig_r = (data[FRAME_POS_DATA_5] | (data[FRAME_POS_DATA_6] << 8));
    int16_t rz = RSINPUT_TRIGGER_RELEASE - raw_trig_r;
    rz = ( rz < trigger_right_deadzone ) ? 0 : rz - trigger_right_antideadzone;

    int16_t raw_x = -(int16_t)(data[FRAME_POS_DATA_7] | (data[FRAME_POS_DATA_8] << 8));
    int16_t x = raw_x + axis_leftx_center;
    x = ( abs(x) < axis_leftx_deadzone ) ? 0 : INT_SIGN(x) * ( abs(x) - axis_leftx_antideadzone );

    int16_t raw_y = -(int16_t)(data[FRAME_POS_DATA_9] | (data[FRAME_POS_DATA_10] << 8));
    int16_t y = raw_y + axis_lefty_center;
    y = ( abs(y) < axis_lefty_deadzone ) ? 0 : INT_SIGN(y) * ( abs(y) - axis_lefty_antideadzone );

    int16_t raw_rx = -(int16_t)(data[FRAME_POS_DATA_11] | (data[FRAME_POS_DATA_12] << 8));
    int16_t rx = raw_rx + axis_rightx_center;
    rx = ( abs(rx) < axis_rightx_deadzone ) ? 0 : INT_SIGN(rx) * ( abs(rx) - axis_rightx_antideadzone );

    int16_t raw_ry = -(int16_t)(data[FRAME_POS_DATA_13] | (data[FRAME_POS_DATA_14] << 8));
    int16_t ry = raw_ry + axis_righty_center;
    ry = ( abs(ry) < axis_righty_deadzone ) ? 0 : INT_SIGN(ry) * ( abs(ry) - axis_righty_antideadzone );

    input_report_abs(drv->input, ABS_Z, z);
    input_report_abs(drv->input, ABS_RZ, rz);
    input_report_abs(drv->input, ABS_X, drv->invert_x ? x * (-1) : x);
    input_report_abs(drv->input, ABS_Y, drv->invert_y ? y * (-1) : y);
    input_report_abs(drv->input, ABS_RX, drv->invert_rx ? rx * (-1) : rx);
    input_report_abs(drv->input, ABS_RY, drv->invert_ry ? ry * (-1) : ry);

    input_sync(drv->input);
    spin_unlock_irqrestore(&drv->report_lock, flags);

    } else {
        dev_warn(&drv->serdev->dev, "Invalid CMD_STATUS response length\n");
    }
}

static void rsinput_process_data(struct rsinput_driver *drv, const uint8_t *data, size_t len) {
    while (len >= MCU_PKT_SIZE_MIN) {
        uint16_t payload_length = data[FRAME_POS_LEN_L] | (data[FRAME_POS_LEN_H] << 8);
        size_t frame_length = MCU_PKT_SIZE_MIN + payload_length;

        if (len < frame_length) {
            return;
        }

        uint8_t received_checksum = data[frame_length - 1];
        uint8_t computed_checksum = compute_checksum(data, frame_length);
        if (computed_checksum != received_checksum) {
            data += frame_length;
            len -= frame_length;
            continue;
        }

        switch (data[FRAME_POS_CMD]) {
            case CMD_COMMOD:
                handle_cmd_commod(drv, data, payload_length);
                break;
            case CMD_STATUS:
                handle_cmd_status(drv, data, payload_length);
                break;
            default:
                dev_warn(&drv->serdev->dev, "Unhandled command: 0x%02X\n", data[FRAME_POS_CMD]);
                break;
        }

        data += frame_length;
        len -= frame_length;
    }

    if (len > 0) {
        dev_warn(&drv->serdev->dev, "Trailing bytes after processing: %zu\n", len);
    }
}

/*
 * serdev makes no framing guarantee: a callback may contain part of a
 * frame or multiple frames.
 */
static size_t rsinput_rx(struct serdev_device *serdev, const u8 *data, size_t count) {
    struct rsinput_driver *drv = serdev_device_get_drvdata(serdev);
    size_t consumed = 0, avail;

    if (!drv || !data || count == 0) {
        dev_warn_ratelimited(&serdev->dev, "Invalid RX data\n");
        return count;
    }

    if (count > sizeof(drv->rx_buf)) {
        dev_warn_ratelimited(&serdev->dev, "RX buffer overflow\n");
        drv->rx_len = 0;
        return count;
    }

    if (drv->rx_len + count > sizeof(drv->rx_buf))
        drv->rx_len = 0;

    memcpy(drv->rx_buf + drv->rx_len, data, count);
    drv->rx_len += count;
    avail = drv->rx_len;

    while (avail >= MCU_PKT_SIZE_MIN) {
        const uint8_t *frame = drv->rx_buf + consumed;
        uint16_t payload_length;
        size_t frame_length;
        uint8_t received_checksum, computed_checksum;

        if (frame[0] != FRAME_HEAD_1 || frame[1] != FRAME_HEAD_2 ||
            frame[2] != FRAME_HEAD_3 || frame[3] != FRAME_HEAD_4) {
            consumed++;
            avail--;
            continue;
        }

        payload_length = frame[FRAME_POS_LEN_L] | (frame[FRAME_POS_LEN_H] << 8);
        frame_length = MCU_PKT_SIZE_MIN + payload_length;

        if (frame_length > sizeof(drv->rx_buf)) {
            dev_warn_ratelimited(&serdev->dev,
                                 "Invalid frame length (%zu)\n", frame_length);
            consumed++;
            avail--;
            continue;
        }

        if (avail < frame_length)
            break;

        received_checksum = frame[frame_length - 1];
        computed_checksum = compute_checksum(frame, frame_length);
        if (computed_checksum != received_checksum) {
            dev_warn_ratelimited(&serdev->dev, "Checksum mismatch\n");
            consumed++;
            avail--;
            continue;
        }

        rsinput_process_data(drv, frame, frame_length);
        consumed += frame_length;
        avail -= frame_length;
    }

    if (consumed > 0) {
        if (avail > 0)
            memmove(drv->rx_buf, drv->rx_buf + consumed, avail);
        drv->rx_len = avail;
    }

    return count;
}

static const struct serdev_device_ops rsinput_rx_ops = {
    .receive_buf = rsinput_rx,
};

extern int qcom_spmi_haptics_global_upload(struct ff_effect *effect);
extern int qcom_spmi_haptics_global_playback(int effect_id, int val);

static int rsinput_rumble_upload(struct input_dev *dev, struct ff_effect *effect, struct ff_effect *old) {
	if (!rumble_enable)
		return 0;

	return qcom_spmi_haptics_global_upload(effect);
}
static int rsinput_rumble_play(struct input_dev *dev, int effect_id, int val) {
	if (!rumble_enable)
		return 0;

	return qcom_spmi_haptics_global_playback(effect_id, val);
}

//Show and store for rumble_enable
static ssize_t rumble_enable_show(struct device *dev, struct device_attribute *attr,
				  char *buf)
{
	return sprintf(buf, "%d\n", rumble_enable);
}

static ssize_t rumble_enable_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int ret;
	bool val;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	rumble_enable = val;
	return count;
}

static DEVICE_ATTR_RW(rumble_enable);

#define RSINPUT_ACCEL_RES_PER_G   4096
#define RSINPUT_ACCEL_RANGE       32768
#define RSINPUT_GYRO_RES_PER_DPS  16
#define RSINPUT_GYRO_RANGE        32768

static int rsinput_sensors_register(struct rsinput_driver *drv)
{
    struct device *dev = &drv->serdev->dev;
    struct input_dev *sensors;
    int error;

    sensors = devm_input_allocate_device(dev);
    if (!sensors)
        return -ENOMEM;

    sensors->name = "RSInput Motion Sensors";
    sensors->phys = "rsinput-gamepad/input1";
    sensors->uniq = dev_name(dev);
    sensors->id = drv->input->id;

    __set_bit(INPUT_PROP_ACCELEROMETER, sensors->propbit);
    input_set_capability(sensors, EV_MSC, MSC_TIMESTAMP);

    for (unsigned int axis = ABS_X; axis <= ABS_Z; axis++) {
        input_set_abs_params(sensors, axis, -RSINPUT_ACCEL_RANGE, RSINPUT_ACCEL_RANGE, 0, 0);
        input_abs_set_res(sensors, axis, RSINPUT_ACCEL_RES_PER_G);
    }
    for (unsigned int axis = ABS_RX; axis <= ABS_RZ; axis++) {
        input_set_abs_params(sensors, axis, -RSINPUT_GYRO_RANGE, RSINPUT_GYRO_RANGE, 0, 0);
        input_abs_set_res(sensors, axis, RSINPUT_GYRO_RES_PER_DPS);
    }

    error = input_register_device(sensors);
    if (error) {
        input_free_device(sensors);
        return error;
    }

    /* SDL pairs the two nodes by uniq, as for hid-steam. */
    drv->input->uniq = sensors->uniq;
    drv->sensors = sensors;
    return 0;
}

static ssize_t motion_sensors_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct rsinput_driver *drv = dev_get_drvdata(dev);

    return sysfs_emit(buf, "%d\n", !!drv->sensors);
}

/* Two writers can hold the attribute open at once. */
static DEFINE_MUTEX(rsinput_sensors_lock);

static ssize_t motion_sensors_store(struct device *dev, struct device_attribute *attr,
                                    const char *buf, size_t count)
{
    struct rsinput_driver *drv = dev_get_drvdata(dev);
    bool enable;
    int error;

    error = kstrtobool(buf, &enable);
    if (error)
        return error;

    guard(mutex)(&rsinput_sensors_lock);

    if (enable && !drv->sensors) {
        error = rsinput_sensors_register(drv);
        if (error)
            return error;
    } else if (!enable && drv->sensors) {
        input_unregister_device(drv->sensors);
        drv->sensors = NULL;
        drv->input->uniq = NULL;
    }

    return count;
}

static DEVICE_ATTR_RW(motion_sensors);

static struct attribute *rsinput_attrs[] = {
    &dev_attr_motion_sensors.attr,
    NULL
};
ATTRIBUTE_GROUPS(rsinput);

static int rsinput_probe(struct serdev_device *serdev) {
    struct rsinput_driver *drv;
    u32 gamepad_bus = 0;
    u32 gamepad_vid = 0;
    u32 gamepad_pid = 0;
    u32 gamepad_rev = 0;
    int error;

    drv = devm_kzalloc(&serdev->dev, sizeof(*drv), GFP_KERNEL);
    if (!drv)
    return -ENOMEM;

    init_completion(&drv->version_ack);
    spin_lock_init(&drv->report_lock);
    INIT_DELAYED_WORK(&drv->chord_work, rsinput_chord_work);
    drv->chord_last_due = jiffies;

    drv->invert_x = device_property_present(&serdev->dev, "invert-x");
    drv->invert_y = device_property_present(&serdev->dev, "invert-y");
    drv->invert_rx = device_property_present(&serdev->dev, "invert-rx");
    drv->invert_ry = device_property_present(&serdev->dev, "invert-ry");

    {
        u32 range;
        if (!device_property_read_u32(&serdev->dev, "axis-range", &range)) {
            axis_leftx_min  = -range;
            axis_leftx_max  =  range;
            axis_lefty_min  = -range;
            axis_lefty_max  =  range;
            axis_rightx_min = -range;
            axis_rightx_max =  range;
            axis_righty_min = -range;
            axis_righty_max =  range;

            dev_info(&serdev->dev, "DT axis-range override applied: ±%u\n", range);
        }
    }

    {
        u32 deadzone;

        if (!device_property_read_u32(&serdev->dev, "trigger-left-deadzone", &deadzone)) {
            trigger_left_deadzone = deadzone;
            dev_info(&serdev->dev, "DT trigger-left-deadzone override applied: %u\n", deadzone);
        }

        if (!device_property_read_u32(&serdev->dev, "trigger-right-deadzone", &deadzone)) {
            trigger_right_deadzone = deadzone;
            dev_info(&serdev->dev, "DT trigger-right-deadzone override applied: %u\n", deadzone);
        }
    }

    drv->vdd = devm_regulator_get(&serdev->dev, "vdd");
    if (IS_ERR(drv->vdd)) {
        error = PTR_ERR(drv->vdd);
        return error;
    }

    error = regulator_enable(drv->vdd);
        if (error < 0) {
        return error;
    }

    drv->boot_gpio =
        devm_gpiod_get_optional(&serdev->dev, "boot", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->boot_gpio)) {
        error = PTR_ERR(drv->boot_gpio);
        dev_warn(&serdev->dev, "Unable to get boot gpio: %d\n", error);
    }

    drv->enable_gpio =
        devm_gpiod_get_optional(&serdev->dev, "enable", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->enable_gpio)) {
        error = PTR_ERR(drv->enable_gpio);
        dev_warn(&serdev->dev, "Unable to get enable gpio: %d\n", error);
    }

    drv->reset_gpio =
        devm_gpiod_get_optional(&serdev->dev, "reset", GPIOD_OUT_HIGH);
    if (IS_ERR(drv->reset_gpio)) {
        error = PTR_ERR(drv->reset_gpio);
        dev_warn(&serdev->dev, "Unable to get reset gpio: %d\n", error);
    }

    error = serdev_device_open(serdev);
    if (error) {
        dev_err_probe(&serdev->dev, error, "Unable to open UART device\n");
        goto err_vdd;
    }

    drv->serdev = serdev;
    drv->sequence_number = 0;

    serdev_device_set_drvdata(serdev, drv);

    error = serdev_device_set_baudrate(serdev, 115200);
    if (error < 0) {
        dev_err_probe(&serdev->dev, error, "Failed to set up host baud rate\n");
        goto err_close;
    }

    serdev_device_set_flow_control(serdev, false);

    drv->input = devm_input_allocate_device(&serdev->dev);
    if (!drv->input) {
        error = -ENOMEM;
        goto err_close;
    }

    drv->input->phys = "rsinput-gamepad/input0";

    error = device_property_read_string(&serdev->dev, "gamepad-name", &drv->input->name);
    if (error) {
        drv->input->name = "RSInput Gamepad";
    }

    device_property_read_u32(&serdev->dev, "gamepad-bus", &gamepad_bus);
    device_property_read_u32(&serdev->dev, "gamepad-vid", &gamepad_vid);
    device_property_read_u32(&serdev->dev, "gamepad-pid", &gamepad_pid);
    device_property_read_u32(&serdev->dev, "gamepad-rev", &gamepad_rev);

    drv->input->id.bustype = (u16)gamepad_bus;
    drv->input->id.vendor  = (u16)gamepad_vid;
    drv->input->id.product = (u16)gamepad_pid;
    drv->input->id.version = (u16)gamepad_rev;

    __set_bit(EV_KEY, drv->input->evbit);
    for (int i = 0; i < ARRAY_SIZE(keymap); i++)
        input_set_capability(drv->input, EV_KEY, keymap[i]);

    __set_bit(EV_ABS, drv->input->evbit);
    input_set_abs_params(drv->input, ABS_X,
        INT_SIGN(axis_leftx_min) * ( abs(axis_leftx_min) - axis_leftx_antideadzone ),
        INT_SIGN(axis_leftx_max) * ( abs(axis_leftx_max) - axis_leftx_antideadzone ),
        0, 0);
    input_set_abs_params(drv->input, ABS_Y,
        INT_SIGN(axis_lefty_min) * ( abs(axis_lefty_min) - axis_lefty_antideadzone ),
        INT_SIGN(axis_lefty_max) * ( abs(axis_lefty_max) - axis_lefty_antideadzone ),
        0, 0);
    input_set_abs_params(drv->input, ABS_RX,
        INT_SIGN(axis_rightx_min) * ( abs(axis_rightx_min) - axis_rightx_antideadzone ),
        INT_SIGN(axis_rightx_max) * ( abs(axis_rightx_max) - axis_rightx_antideadzone ),
        0, 0);
    input_set_abs_params(drv->input, ABS_RY,
        INT_SIGN(axis_righty_min) * ( abs(axis_righty_min) - axis_righty_antideadzone ),
        INT_SIGN(axis_righty_max) * ( abs(axis_righty_max) - axis_righty_antideadzone ),
        0, 0);

    input_set_abs_params(drv->input, ABS_Z, 0, trigger_left_max - trigger_left_antideadzone, 0, 30);
    input_set_abs_params(drv->input, ABS_RZ, 0, trigger_right_max - trigger_right_antideadzone, 0, 30);

    input_set_capability(drv->input, EV_FF, FF_PERIODIC);

    error = input_ff_create(drv->input, 1);
    if (error) {
        pr_err("Unable to create force feedback dev!\n");
        goto err_close;
    }

    drv->input->ff->upload = rsinput_rumble_upload;
    drv->input->ff->playback = rsinput_rumble_play;

    error = input_register_device(drv->input);
    if (error)
        goto err_close;

    serdev_device_set_client_ops(serdev, &rsinput_rx_ops);

    error = rsinput_init_commands(drv);
    if (error < 0)
        goto err_close;

    return 0;

err_close:
    serdev_device_close(serdev);
    /* A BTN_BACK change during init can have queued the chord. */
    cancel_delayed_work_sync(&drv->chord_work);
err_vdd:
    if (!IS_ERR_OR_NULL(drv->enable_gpio))
        gpiod_set_value_cansleep(drv->enable_gpio, 0);
    if (!IS_ERR_OR_NULL(drv->reset_gpio))
        gpiod_set_value_cansleep(drv->reset_gpio, 0);
    regulator_disable(drv->vdd);
    return error;
}

static void rsinput_remove(struct serdev_device *serdev) {
    struct rsinput_driver *drv = serdev_device_get_drvdata(serdev);

    serdev_device_close(serdev);
    cancel_delayed_work_sync(&drv->chord_work);
    input_unregister_device(drv->input);
    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 0);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 0);

    if (!drv->vdd_off)
        regulator_disable(drv->vdd);
}

static int rsinput_suspend(struct device *dev)
{
    struct rsinput_driver *drv = dev_get_drvdata(dev);
    unsigned long flags;
    int error;

    /*
     * Quiesce the gamepad MCU across system suspend so continuous UART traffic
     * cannot storm the GENI IRQ during port teardown.
     */
    if (drv->enable_gpio)
        gpiod_set_value_cansleep(drv->enable_gpio, 0);

    if (drv->reset_gpio)
        gpiod_set_value_cansleep(drv->reset_gpio, 0);

    if (!drv->vdd_off) {
        error = regulator_disable(drv->vdd);
        if (error) {
            dev_err(dev, "Failed to disable MCU supply: %d\n", error);
            rsinput_init_commands(drv);
            return error;
        }
        drv->vdd_off = true;
    }

    cancel_delayed_work_sync(&drv->chord_work);
    spin_lock_irqsave(&drv->report_lock, flags);
    drv->chord_len = 0;
    drv->chord_guide = drv->chord_a = drv->chord_dropped = false;
    drv->buttons = 0;
    spin_unlock_irqrestore(&drv->report_lock, flags);

    return 0;
}

static int rsinput_resume(struct device *dev)
{
    struct rsinput_driver *drv = dev_get_drvdata(dev);
    int error;

    if (drv->vdd_off) {
        error = regulator_enable(drv->vdd);
        if (error) {
            dev_err(dev, "Failed to enable MCU supply: %d\n", error);
            return error;
        }
        drv->vdd_off = false;
    }

    return rsinput_init_commands(drv);
}

static DEFINE_SIMPLE_DEV_PM_OPS(rsinput_pm_ops, rsinput_suspend, rsinput_resume);

static const struct of_device_id rsinput_of_match[] = {
    { .compatible = "gamepad,rsinput" },
    { /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rsinput_of_match);

static struct serdev_device_driver rsinput_driver = {
    .probe = rsinput_probe,
    .remove = rsinput_remove,
    .driver = {
        .name = "rsinput",
        .of_match_table = rsinput_of_match,
        .pm = pm_sleep_ptr(&rsinput_pm_ops),
        .dev_groups = rsinput_groups,
    },
};

module_serdev_device_driver(rsinput_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("RSInput Gamepad Driver");
