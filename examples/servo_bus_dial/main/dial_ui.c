/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "dial_ui.h"
#include "gesture.h"
#include "lvgl.h"
#include <stdio.h>
#include <string.h>

enum {
    WHITE = 0xF3F6FF,
    CYAN = 0x48CFFF,
    MUTED = 0x99AFC5,
    DARK = 0x101C2A,
    ORANGE = 0xFFAA44,
    RED = 0xFF484E,
    TICKS = 60,
    THUMB_R = (OUTER_R - INNER_R) / 2,
};

typedef struct {
    lv_obj_t *line;
    lv_point_precise_t ends[2];
} tick_t;

static struct {
    servo_control_t *control;
    void (*wake)(void);
    pointer_t pointer;
    lv_obj_t *goal, *actual, *status, *power, *hold, *home, *stop;
    lv_obj_t *thumb, *adjust, *step_label;
    tick_t ticks[TICKS], measured;
    const char *last;
    int last_goal, last_position;
} ui;

static lv_obj_t *circle(lv_obj_t *parent, int x, int y, int radius, uint32_t color)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(o, 2 * radius, 2 * radius);
    lv_obj_set_pos(o, x - radius, y - radius);
    lv_obj_set_style_radius(o, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(o, lv_color_hex(color), 0);
    return o;
}

static lv_obj_t *label(lv_obj_t *parent, int dy, const lv_font_t *font, uint32_t color, const char *text)
{
    lv_obj_t *o = lv_label_create(parent);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_text_color(o, lv_color_hex(color), 0);
    lv_obj_set_style_text_font(o, font, 0);
    lv_label_set_text(o, text);
    lv_obj_align(o, LV_ALIGN_CENTER, 0, dy);
    return o;
}

static void set_text(lv_obj_t *label, const char *text)
{
    if (strcmp(text, lv_label_get_text(label))) {
        lv_label_set_text(label, text);
    }
}

static void set_tick(tick_t *tick, float degrees, int r, int length)
{
    float a = degrees * 0.01745329252f;
    for (int i = 0; i < 2; ++i) {
        tick->ends[i].x = CX + lroundf(sinf(a) * (r - i * length));
        tick->ends[i].y = CY - lroundf(cosf(a) * (r - i * length));
    }
    lv_line_set_points(tick->line, tick->ends, 2);
}

static void make_tick(tick_t *tick, uint32_t color, int width)
{
    lv_obj_t *line = tick->line = lv_line_create(lv_screen_active());
    lv_obj_remove_flag(line, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(line, 480, 480);
    lv_obj_set_style_line_color(line, lv_color_hex(color), 0);
    lv_obj_set_style_line_width(line, width, 0);
    lv_obj_set_style_line_rounded(line, true, 0);
}

static void pointer_event(lv_event_t *event)
{
    lv_event_code_t code = lv_event_get_code(event);
    if (code == LV_EVENT_PRESS_LOST) {
        ui.pointer.gesture = NONE;
        return;
    }
    if (code != LV_EVENT_PRESSED && code != LV_EVENT_PRESSING && code != LV_EVENT_RELEASED) {
        return;
    }
    lv_point_t point;
    lv_indev_get_point(lv_event_get_indev(event), &point);
    if (code == LV_EVENT_PRESSED) {
        pointer_down(&ui.pointer, ui.control, point.x, point.y, lv_tick_get());
    } else {
        if (code == LV_EVENT_PRESSING || ui.pointer.gesture != DRAG) {
            pointer_move(&ui.pointer, ui.control, point.x, point.y);
        }
        if (code == LV_EVENT_RELEASED && pointer_up(&ui.pointer, ui.control, lv_tick_get())) {
            ui.last = NULL;
            ui.wake();
        }
    }
}

static void refresh(lv_timer_t *timer)
{
    (void)timer;
    servo_control_t *c = ui.control;
    int phase = atomic_load(&c->phase);
    if (phase == SERVO_DONE) {
        ui.pointer.gesture = NONE;
        ui.last = c->result;
        if (!strcmp(ui.last, "NO VERIFY") || !strcmp(ui.last, "RESTORE")) {
            ui.last = "CHECK SERVO POWER";
        }
        atomic_store(&c->phase, SERVO_IDLE);
        phase = SERVO_IDLE;
    }
    const bool active = phase == SERVO_ACTIVE;
    const bool idle = phase == SERVO_IDLE;
    const bool hold = ui.pointer.gesture == HOLD;
    const bool tracking = ui.pointer.gesture == DRAG && ui.pointer.dial.moving;
    const bool stopping = !idle && atomic_load(&c->stop);
    const int goal = atomic_load(&c->target);
    const bool moving = active && goal != atomic_load(&c->reached);
    const int position = active ? atomic_load(&c->position) : INT_MIN;
    lv_obj_set_flag(ui.power, LV_OBJ_FLAG_HIDDEN, !idle);
    lv_obj_set_flag(ui.hold, LV_OBJ_FLAG_HIDDEN, !idle);
    lv_obj_set_flag(ui.goal, LV_OBJ_FLAG_HIDDEN, !active);
    lv_obj_set_flag(ui.actual, LV_OBJ_FLAG_HIDDEN, !active);
    lv_obj_set_flag(ui.adjust, LV_OBJ_FLAG_HIDDEN, !active || stopping);
    lv_obj_set_flag(ui.measured.line, LV_OBJ_FLAG_HIDDEN, position == INT_MIN);
    const lv_opa_t home_opacity = active && !moving && !stopping ? LV_OPA_COVER : LV_OPA_40;
    const lv_opa_t stop_opacity = idle ? LV_OPA_40 : LV_OPA_COVER;
    if (lv_obj_get_style_opa(ui.home, 0) != home_opacity) {
        lv_obj_set_style_opa(ui.home, home_opacity, 0);
    }
    if (lv_obj_get_style_opa(ui.stop, 0) != stop_opacity) {
        lv_obj_set_style_opa(ui.stop, stop_opacity, 0);
    }
    if (idle) {
        uint32_t ms = hold ? lv_tick_elaps(ui.pointer.start_ms) : 0;
        lv_arc_set_value(ui.hold, ms >= ARM_MS ? 100 : (int)(100 * ms / ARM_MS));
        set_text(ui.goal, "");
        ui.last_goal = ui.last_position = INT_MIN;
        set_text(ui.status, hold      ? (ms >= ARM_MS ? "RELEASE TO ENABLE" : "KEEP HOLDING")
                            : ui.last ? ui.last
                                      : "HOLD CENTER TO ENABLE");
        return;
    }
    if (!active) {
        set_text(ui.status, stopping ? "STOPPING" : "CHECKING SERVO");
        return;
    }

    char text[40];
    const int step = dial_steps[ui.pointer.step_index];
    if (step % 10) {
        snprintf(text, sizeof(text), "STEP %d.%d°", step / 10, step % 10);
    } else {
        snprintf(text, sizeof(text), "STEP %d°", step / 10);
    }
    set_text(ui.step_label, text);
    if (ui.last_goal != goal) {
        snprintf(text, sizeof(text), "%s%d.%d°", goal < 0 ? "-" : "", abs(goal) / 10, abs(goal) % 10);
        set_text(ui.goal, text);
        float a = (goal % 3600) * 0.001745329252f;
        lv_obj_set_pos(ui.thumb, CX - THUMB_R + lroundf(TRACK_R * sinf(a)),
                       CY - THUMB_R - lroundf(TRACK_R * cosf(a)));
        ui.last_goal = goal;
    }
    if (ui.last_position != position) {
        if (position == INT_MIN) {
            set_text(ui.actual, "--°");
        } else {
            int t = angle_tenths(position - c->zero);
            snprintf(text, sizeof(text), "%s%d.%d°", t < 0 ? "-" : "", abs(t) / 10, abs(t) % 10);
            set_text(ui.actual, text);
            set_tick(&ui.measured, t / 10.0f, FEEDBACK_R + 6, 12);
        }
        ui.last_position = position;
    }
    snprintf(text, sizeof(text), "%s   %ds", atomic_load(&c->energized) ? "HOLDING" : "READY",
             atomic_load(&c->remaining));
    const char *drag_status = goal == c->low || goal == c->high ? "AT LIMIT" : "TRACKING";
    set_text(ui.status, stopping ? "STOPPING" : tracking ? drag_status : moving ? "MOVING" : text);
}

static void create_adjustments(lv_obj_t *screen)
{
    ui.adjust = lv_obj_create(screen);
    lv_obj_remove_style_all(ui.adjust);
    lv_obj_remove_flag(ui.adjust, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(ui.adjust, 2 * (STEP_X + STEP_R), 2 * STEP_R);
    lv_obj_set_pos(ui.adjust, CX - STEP_X - STEP_R, STEP_Y - STEP_R);
    lv_obj_t *less = circle(ui.adjust, STEP_R, STEP_R, STEP_R, DARK);
    lv_obj_t *more = circle(ui.adjust, STEP_R + 2 * STEP_X, STEP_R, STEP_R, DARK);
    lv_obj_t *cycle = circle(ui.adjust, STEP_X + STEP_R, STEP_R, STEP_R, 0x302016);
    lv_obj_set_width(cycle, 96);
    lv_obj_center(cycle);
    label(less, 0, &lv_font_montserrat_28, ORANGE, "-");
    label(more, 0, &lv_font_montserrat_28, ORANGE, "+");
    ui.step_label = label(cycle, 0, &lv_font_montserrat_14, ORANGE, "");
}

void dial_ui_create(servo_control_t *control, void (*wake_worker)(void))
{
    ui.control = control;
    ui.wake = wake_worker;
    lv_obj_t *screen = lv_screen_active();
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(screen, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x03070D), 0);
    lv_obj_set_style_pad_all(screen, 0, 0);
    circle(screen, CX, CY, OUTER_R, DARK);
    circle(screen, CX, CY, INNER_R, 0x070F19);
    for (int i = 0; i < TICKS; ++i) {
        const bool major = (i % 5 == 0);
        make_tick(&ui.ticks[i], major ? MUTED : 0x465D76, major ? 4 : 2);
        set_tick(&ui.ticks[i], i * 6, OUTER_R - 7, major ? 15 : 8);
    }
    ui.thumb = circle(screen, CX, CY - TRACK_R, THUMB_R, 0xFF8225);
    circle(ui.thumb, THUMB_R, THUMB_R, THUMB_R - 6, WHITE);
    for (int i = -1; i <= 1; ++i) {
        lv_obj_t *grip = circle(ui.thumb, THUMB_R + 6 * i, THUMB_R, 2, 0xD9B69C);
        lv_obj_set_height(grip, i == 0 ? 16 : 12);
        lv_obj_set_y(grip, THUMB_R - (i == 0 ? 8 : 6));
    }
    create_adjustments(screen);
    make_tick(&ui.measured, CYAN, 7);

    label(screen, -122, &lv_font_montserrat_20, MUTED, "SERVO01");
    ui.goal = label(screen, -57, &lv_font_montserrat_48, WHITE, "");
    ui.actual = label(screen, 2, &lv_font_montserrat_36, CYAN, "--°");
    ui.status = label(screen, 109, &lv_font_montserrat_16, MUTED, "");
    ui.power = circle(screen, CX, CY, POWER_R, DARK);
    label(ui.power, -15, &lv_font_montserrat_48, ORANGE, LV_SYMBOL_POWER);
    label(ui.power, 37, &lv_font_montserrat_16, WHITE, "HOLD 1s");
    ui.hold = lv_arc_create(screen);
    lv_obj_remove_flag(ui.hold, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_style(ui.hold, NULL, LV_PART_KNOB);
    lv_obj_set_size(ui.hold, 2 * POWER_R, 2 * POWER_R);
    lv_obj_center(ui.hold);
    lv_arc_set_rotation(ui.hold, 270);
    lv_arc_set_bg_angles(ui.hold, 0, 360);
    lv_obj_set_style_arc_color(ui.hold, lv_color_hex(0x293D51), LV_PART_MAIN);
    lv_obj_set_style_arc_color(ui.hold, lv_color_hex(ORANGE), LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(ui.hold, 5, LV_PART_MAIN);
    lv_obj_set_style_arc_width(ui.hold, 5, LV_PART_INDICATOR);
    ui.home = circle(screen, HOME_X, CONTROL_Y, CONTROL_R, 0x253A50);
    label(ui.home, 0, &lv_font_montserrat_28, WHITE, "0°");
    ui.stop = circle(screen, STOP_X, CONTROL_Y, CONTROL_R, RED);
    label(ui.stop, 0, &lv_font_montserrat_28, WHITE, LV_SYMBOL_STOP);
    lv_obj_add_event_cb(screen, pointer_event, LV_EVENT_ALL, NULL);
    refresh(NULL);
    lv_timer_create(refresh, 40, NULL);
}
