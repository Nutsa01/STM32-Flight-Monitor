#include <stdio.h>
#include <math.h>
#include "esp_heap_caps.h"
#include "flight_display.h"
#include "lvgl_port.h"

/* Flight monitor screen, 800 x 480 */

// Colors
#define COLOR_BACKGROUND    lv_color_hex(0x121212)
#define COLOR_CARD          lv_color_hex(0x1C1C1C)
#define COLOR_TEXT          lv_color_hex(0xF2F2F2)
#define COLOR_LABEL         lv_color_hex(0x888780)
#define COLOR_SKY           lv_color_hex(0x185FA5)
#define COLOR_GROUND        lv_color_hex(0x854F0B)
#define COLOR_AIRCRAFT      lv_color_hex(0xEF9F27)
#define COLOR_GREEN         lv_color_hex(0x97C459)
#define COLOR_AMBER         lv_color_hex(0xEF9F27)
#define COLOR_RED           lv_color_hex(0xE24B4A)

// Horizon
#define ADI_X               20
#define ADI_Y               56
#define ADI_W               420
#define ADI_H               330
#define ADI_PX_PER_DEG      4.0f        // 10 deg = 40 px

// Heading tape
#define HDG_PX_PER_DEG      7           // 10 deg = 70 px
#define HDG_TICKS           7           // Number of ticks shown

// Vertical speed bar, full at 3 m/s
#define VS_BAR_H            72
#define VS_BAR_MAX          3.0f

#define DEG_TO_RAD          0.0174533f

// Same order as alarm_t on the STM32
static const char *alarm_names[] = {"", "TEMPERATURE", "PITCH", "BANK", "DESCENT", "SENSOR LOST"};

// Top bar
static lv_obj_t *mpu_pill;
static lv_obj_t *mpu_dot;
static lv_obj_t *mpu_label;
static lv_obj_t *bme_pill;
static lv_obj_t *bme_dot;
static lv_obj_t *bme_label;
static lv_obj_t *alarm_banner;
static lv_obj_t *alarm_label;
static lv_obj_t *counter_label;

// Horizon
static lv_obj_t *adi_canvas;
static lv_color_t *adi_buffer;
static lv_obj_t *roll_label;
static lv_obj_t *pitch_label;

// Heading tape
static lv_obj_t *hdg_ticks[HDG_TICKS];
static lv_obj_t *hdg_tick_labels[HDG_TICKS];
static lv_obj_t *hdg_value;

// Right column
static lv_obj_t *alt_value;
static lv_obj_t *alt_unit;
static lv_obj_t *vs_value;
static lv_obj_t *vs_unit;
static lv_obj_t *vs_fill;
static lv_obj_t *temp_value;
static lv_obj_t *temp_unit;
static lv_obj_t *press_value;
static lv_obj_t *press_unit;
static lv_obj_t *uptime_value;

// Helper functions
static lv_obj_t *make_box(lv_obj_t *parent, lv_coord_t x, lv_coord_t y,
                          lv_coord_t w, lv_coord_t h, lv_color_t color, lv_coord_t radius);
static lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, lv_color_t color,
                            const char *text, lv_coord_t x, lv_coord_t y);
static void make_status_pill(lv_obj_t *parent, lv_coord_t x, const char *text,
                             lv_obj_t **pill, lv_obj_t **dot, lv_obj_t **label);
static void set_status_pill(lv_obj_t *pill, lv_obj_t *dot, lv_obj_t *label,
                            const char *name, bool ok);
static void show_banner(const char *text, bool red);
static void draw_horizon(float roll, float pitch);
static void move_heading_tape(uint16_t heading);


// Create all the objects of the screen
void flight_display_init(void)
{
    lv_obj_t *screen;
    lv_obj_t *top_bar;
    lv_obj_t *card;
    lv_obj_t *track;
    lv_obj_t *hdg_panel;
    lv_obj_t *hdg_box;

    if (!lvgl_port_lock(-1)) {
        return;
    }

    screen = lv_scr_act();
    lv_obj_set_style_bg_color(screen, COLOR_BACKGROUND, 0);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    // Top bar
    top_bar = make_box(screen, 0, 0, 800, 44, COLOR_CARD, 0);
    make_label(top_bar, &lv_font_montserrat_20, COLOR_TEXT, "FLIGHT MONITOR", 20, 11);
    make_status_pill(top_bar, 200, "MPU --", &mpu_pill, &mpu_dot, &mpu_label);
    make_status_pill(top_bar, 312, "BME --", &bme_pill, &bme_dot, &bme_label);

    alarm_banner = make_box(top_bar, 440, 8, 210, 28, lv_color_hex(0x412402), 6);
    lv_obj_set_style_border_width(alarm_banner, 1, 0);
    alarm_label = make_label(alarm_banner, &lv_font_montserrat_16, COLOR_AMBER, "", 0, 0);
    lv_obj_center(alarm_label);
    lv_obj_add_flag(alarm_banner, LV_OBJ_FLAG_HIDDEN);

    counter_label = make_label(top_bar, &lv_font_montserrat_14, COLOR_LABEL, "Waiting for STM32", 0, 0);
    lv_obj_align(counter_label, LV_ALIGN_RIGHT_MID, -16, 0);

    // Put the horizon image in PSRAM
    adi_buffer = heap_caps_malloc(LV_CANVAS_BUF_SIZE_TRUE_COLOR(ADI_W, ADI_H), MALLOC_CAP_SPIRAM);

    adi_canvas = lv_canvas_create(screen);
    lv_canvas_set_buffer(adi_canvas, adi_buffer, ADI_W, ADI_H, LV_IMG_CF_TRUE_COLOR);
    lv_obj_set_pos(adi_canvas, ADI_X, ADI_Y);
    draw_horizon(0.0f, 0.0f);

    // Draw the aircraft symbol in the middle
    make_box(screen, ADI_X + (ADI_W / 2) - 80, ADI_Y + (ADI_H / 2) - 3, 50, 6, COLOR_AIRCRAFT, 3);
    make_box(screen, ADI_X + (ADI_W / 2) + 30, ADI_Y + (ADI_H / 2) - 3, 50, 6, COLOR_AIRCRAFT, 3);
    make_box(screen, ADI_X + (ADI_W / 2) - 5, ADI_Y + (ADI_H / 2) - 5, 10, 10, COLOR_AIRCRAFT, 5);

    roll_label = make_label(screen, &lv_font_montserrat_16, COLOR_TEXT, "Roll --", ADI_X + 14, ADI_Y + 12);
    pitch_label = make_label(screen, &lv_font_montserrat_16, COLOR_TEXT, "Pitch --", ADI_X + 14, ADI_Y + ADI_H - 30);

    // Create the heading tape
    hdg_panel = make_box(screen, 20, 398, 420, 66, COLOR_CARD, 10);

    for (int i = 0; i < HDG_TICKS; i++) {
        hdg_ticks[i] = make_box(hdg_panel, 0, 0, 2, 12, lv_color_hex(0x5F5E5A), 0);
        hdg_tick_labels[i] = make_label(hdg_panel, &lv_font_montserrat_14, COLOR_LABEL, "", 0, 0);
    }

    hdg_box = make_box(hdg_panel, 0, 0, 72, 50, COLOR_BACKGROUND, 6);
    lv_obj_set_style_border_color(hdg_box, COLOR_TEXT, 0);
    lv_obj_set_style_border_width(hdg_box, 1, 0);
    lv_obj_center(hdg_box);
    hdg_value = make_label(hdg_box, &lv_font_montserrat_24, COLOR_TEXT, "---", 0, 0);
    lv_obj_center(hdg_value);
    make_label(hdg_panel, &lv_font_montserrat_12, COLOR_LABEL, "HDG", 10, 6);
    move_heading_tape(0);

    // Altitude
    card = make_box(screen, 460, 56, 320, 120, COLOR_CARD, 10);
    make_label(card, &lv_font_montserrat_14, COLOR_LABEL, "Altitude", 20, 14);
    alt_value = make_label(card, &lv_font_montserrat_48, COLOR_TEXT, "--", 20, 46);
    alt_unit = make_label(card, &lv_font_montserrat_20, COLOR_LABEL, "m", 0, 0);
    lv_obj_align_to(alt_unit, alt_value, LV_ALIGN_OUT_RIGHT_BOTTOM, 10, -8);

    // Vertical speed
    card = make_box(screen, 460, 188, 320, 96, COLOR_CARD, 10);
    make_label(card, &lv_font_montserrat_14, COLOR_LABEL, "Vertical speed", 20, 12);
    vs_value = make_label(card, &lv_font_montserrat_32, COLOR_TEXT, "--", 20, 40);
    vs_unit = make_label(card, &lv_font_montserrat_16, COLOR_LABEL, "m/s", 0, 0);
    lv_obj_align_to(vs_unit, vs_value, LV_ALIGN_OUT_RIGHT_BOTTOM, 8, -6);

    track = make_box(card, 280, 12, 12, VS_BAR_H, lv_color_hex(0x2C2C2A), 6);
    vs_fill = make_box(track, 0, VS_BAR_H / 2, 12, 0, COLOR_GREEN, 6);
    make_box(card, 274, 12 + (VS_BAR_H / 2), 24, 1, lv_color_hex(0x5F5E5A), 0);

    // Temperature
    card = make_box(screen, 460, 296, 154, 90, COLOR_CARD, 10);
    make_label(card, &lv_font_montserrat_14, COLOR_LABEL, "Temperature", 18, 12);
    temp_value = make_label(card, &lv_font_montserrat_32, COLOR_TEXT, "--", 18, 42);
    temp_unit = make_label(card, &lv_font_montserrat_14, COLOR_LABEL, "°C", 0, 0);
    lv_obj_align_to(temp_unit, temp_value, LV_ALIGN_OUT_RIGHT_BOTTOM, 6, -6);

    // Pressure
    card = make_box(screen, 626, 296, 154, 90, COLOR_CARD, 10);
    make_label(card, &lv_font_montserrat_14, COLOR_LABEL, "Pressure", 18, 12);
    press_value = make_label(card, &lv_font_montserrat_24, COLOR_TEXT, "--", 18, 48);
    press_unit = make_label(card, &lv_font_montserrat_14, COLOR_LABEL, "hPa", 0, 0);
    lv_obj_align_to(press_unit, press_value, LV_ALIGN_OUT_RIGHT_BOTTOM, 6, -4);

    // Uptime
    card = make_box(screen, 460, 398, 320, 66, COLOR_CARD, 10);
    make_label(card, &lv_font_montserrat_14, COLOR_LABEL, "Uptime", 20, 10);
    uptime_value = make_label(card, &lv_font_montserrat_20, COLOR_TEXT, "--:--:--", 20, 32);

    lvgl_port_unlock();
}

void flight_display_update(const flight_message_t *message)
{
    unsigned long seconds = (unsigned long)(message->time_ms / 1000U);
    float bar;
    lv_coord_t bar_h;
    lv_color_t vs_color;

    if (!lvgl_port_lock(-1)) {
        return;
    }

    // Sensor status
    set_status_pill(mpu_pill, mpu_dot, mpu_label, "MPU", (message->status & 0x01U) != 0U);
    set_status_pill(bme_pill, bme_dot, bme_label, "BME", (message->status & 0x02U) != 0U);

    // Hide the banner when there is no alarm
    if (message->alarm == 0U) {
        lv_obj_add_flag(alarm_banner, LV_OBJ_FLAG_HIDDEN);
    } else {
        show_banner(alarm_names[message->alarm], (message->alarm == 4U) || (message->alarm == 5U));
    }

    // Horizon and heading
    draw_horizon(message->roll, message->pitch);
    lv_label_set_text_fmt(roll_label, "Roll %.1f°", message->roll);
    lv_label_set_text_fmt(pitch_label, "Pitch %.1f°", message->pitch);
    move_heading_tape(message->heading);
    lv_label_set_text_fmt(hdg_value, "%03u", message->heading);

    // Altitude
    lv_label_set_text_fmt(alt_value, "%.2f", message->altitude);
    lv_obj_align_to(alt_unit, alt_value, LV_ALIGN_OUT_RIGHT_BOTTOM, 10, -8);

    // Pick the color from the vertical speed
    if (message->vertical_speed > 0.1f) {
        vs_color = COLOR_GREEN;
    } else if (message->vertical_speed < -0.1f) {
        vs_color = COLOR_AMBER;
    } else {
        vs_color = COLOR_TEXT;
    }

    lv_label_set_text_fmt(vs_value, "%+.2f", message->vertical_speed);
    lv_obj_set_style_text_color(vs_value, vs_color, 0);
    lv_obj_align_to(vs_unit, vs_value, LV_ALIGN_OUT_RIGHT_BOTTOM, 8, -6);

    bar = fabsf(message->vertical_speed) / VS_BAR_MAX;
    if (bar > 1.0f) {
        bar = 1.0f;
    }
    bar_h = (lv_coord_t)(bar * (VS_BAR_H / 2));

    lv_obj_set_height(vs_fill, bar_h);
    lv_obj_set_y(vs_fill, (message->vertical_speed > 0.0f) ? ((VS_BAR_H / 2) - bar_h) : (VS_BAR_H / 2));
    lv_obj_set_style_bg_color(vs_fill, vs_color, 0);

    // Environment
    lv_label_set_text_fmt(temp_value, "%.1f", message->temperature);
    lv_obj_align_to(temp_unit, temp_value, LV_ALIGN_OUT_RIGHT_BOTTOM, 6, -6);
    lv_label_set_text_fmt(press_value, "%.1f", message->pressure);
    lv_obj_align_to(press_unit, press_value, LV_ALIGN_OUT_RIGHT_BOTTOM, 6, -4);

    lv_label_set_text_fmt(uptime_value, "%02lu:%02lu:%02lu",
                          seconds / 3600U, (seconds / 60U) % 60U, seconds % 60U);

    lvgl_port_unlock();
}

// Show NO DATA in the banner
void flight_display_no_data(void)
{
    if (lvgl_port_lock(-1)) {
        show_banner("NO DATA", true);
        lvgl_port_unlock();
    }
}

void flight_display_set_counters(uint32_t good, uint32_t bad)
{
    if (lvgl_port_lock(-1)) {
        lv_label_set_text_fmt(counter_label, "Messages %lu   Bad %lu",
                              (unsigned long)good, (unsigned long)bad);
        lv_obj_align(counter_label, LV_ALIGN_RIGHT_MID, -16, 0);
        lvgl_port_unlock();
    }
}


// Helper functions

// Create a simple box
static lv_obj_t *make_box(lv_obj_t *parent, lv_coord_t x, lv_coord_t y,
                          lv_coord_t w, lv_coord_t h, lv_color_t color, lv_coord_t radius)
{
    lv_obj_t *box = lv_obj_create(parent);

    lv_obj_set_pos(box, x, y);
    lv_obj_set_size(box, w, h);
    lv_obj_set_style_bg_color(box, color, 0);
    lv_obj_set_style_bg_opa(box, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(box, radius, 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_set_style_pad_all(box, 0, 0);
    lv_obj_clear_flag(box, LV_OBJ_FLAG_SCROLLABLE);

    return box;
}

static lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, lv_color_t color,
                            const char *text, lv_coord_t x, lv_coord_t y)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, color, 0);
    lv_obj_set_pos(label, x, y);

    return label;
}

// Create a sensor status pill
static void make_status_pill(lv_obj_t *parent, lv_coord_t x, const char *text,
                             lv_obj_t **pill, lv_obj_t **dot, lv_obj_t **label)
{
    *pill = make_box(parent, x, 10, 104, 24, lv_color_hex(0x2C2C2A), 12);
    *dot = make_box(*pill, 10, 8, 8, 8, COLOR_LABEL, 4);
    *label = make_label(*pill, &lv_font_montserrat_12, COLOR_LABEL, text, 24, 5);
}

// Show the banner in red or amber
static void show_banner(const char *text, bool red)
{
    lv_label_set_text(alarm_label, text);
    lv_obj_set_style_text_color(alarm_label, red ? COLOR_RED : COLOR_AMBER, 0);
    lv_obj_set_style_border_color(alarm_banner, red ? COLOR_RED : COLOR_AMBER, 0);
    lv_obj_set_style_bg_color(alarm_banner, red ? lv_color_hex(0x501313) : lv_color_hex(0x412402), 0);
    lv_obj_clear_flag(alarm_banner, LV_OBJ_FLAG_HIDDEN);
}

// Update a sensor status pill
static void set_status_pill(lv_obj_t *pill, lv_obj_t *dot, lv_obj_t *label,
                            const char *name, bool ok)
{
    lv_label_set_text_fmt(label, "%s %s", name, ok ? "OK" : "LOST");
    lv_obj_set_style_bg_color(pill, ok ? lv_color_hex(0x173404) : lv_color_hex(0x501313), 0);
    lv_obj_set_style_bg_color(dot, ok ? COLOR_GREEN : COLOR_RED, 0);
    lv_obj_set_style_text_color(label, ok ? lv_color_hex(0xC0DD97) : lv_color_hex(0xF7C1C1), 0);
}

// Draw the horizon and the pitch ladder
static void draw_horizon(float roll, float pitch)
{
    static const int ladder[] = {-20, -10, -5, 5, 10, 20};

    float angle = -roll * DEG_TO_RAD;
    float dx = cosf(angle);         // along the horizon
    float dy = sinf(angle);
    float nx = -sinf(angle);        // towards the ground
    float ny = cosf(angle);
    float hx = (ADI_W / 2) + (nx * pitch * ADI_PX_PER_DEG);
    float hy = (ADI_H / 2) + (ny * pitch * ADI_PX_PER_DEG);

    lv_color_t sky_color = COLOR_SKY;
    lv_color_t ground_color = COLOR_GROUND;
    lv_color_t line_color = COLOR_TEXT;
    lv_draw_line_dsc_t line_dsc;
    lv_draw_label_dsc_t text_dsc;

    lv_point_t line[2];

    // Draw sky and ground pixel by pixel (LVGL polygon too slow)
    // side = distance to the horizon line in px
    for (int y = 0; y < ADI_H; y++) {
        lv_color_t *row = &adi_buffer[y * ADI_W];
        float side = ((0.0f - hx) * nx) + (((float)y - hy) * ny);

        for (int x = 0; x < ADI_W; x++) {
            if (side > 1.0f) {
                row[x] = ground_color;
            } else if (side < -1.0f) {
                row[x] = sky_color;
            } else {
                row[x] = line_color;    // Horizon line
            }
            side += nx;
        }
    }
    lv_obj_invalidate(adi_canvas);     // Tell LVGL to redraw the canvas

    lv_draw_line_dsc_init(&line_dsc);
    line_dsc.color = COLOR_TEXT;

    // Draw the pitch ladder
    lv_draw_label_dsc_init(&text_dsc);
    text_dsc.color = COLOR_TEXT;
    text_dsc.font = &lv_font_montserrat_12;

    for (unsigned int i = 0; i < (sizeof(ladder) / sizeof(ladder[0])); i++) {
        float half = ((ladder[i] % 10) == 0) ? 30.0f : 15.0f;
        float cx = hx - (nx * ladder[i] * ADI_PX_PER_DEG);
        float cy = hy - (ny * ladder[i] * ADI_PX_PER_DEG);
        char text[8];

        line[0].x = (lv_coord_t)(cx - (dx * half));
        line[0].y = (lv_coord_t)(cy - (dy * half));
        line[1].x = (lv_coord_t)(cx + (dx * half));
        line[1].y = (lv_coord_t)(cy + (dy * half));
        line_dsc.width = 1;
        lv_canvas_draw_line(adi_canvas, line, 2, &line_dsc);

        if (half > 20.0f) {
            snprintf(text, sizeof(text), "%d", ladder[i]);
            lv_canvas_draw_text(adi_canvas, line[1].x + 6, line[1].y - 7, 40, &text_dsc, text);
        }
    }
}

// Move the heading tape
static void move_heading_tape(uint16_t heading)
{
    int base = (heading / 10) * 10;

    for (int i = 0; i < HDG_TICKS; i++) {
        int tick = base + ((i - (HDG_TICKS / 2)) * 10);
        int offset = (tick - (int)heading) * HDG_PX_PER_DEG;
        int shown = tick;

        // Keep it between 0 and 359
        if (shown < 0) {
            shown += 360;
        } else if (shown >= 360) {
            shown -= 360;
        }

        lv_obj_align(hdg_ticks[i], LV_ALIGN_TOP_MID, offset, 6);
        lv_label_set_text_fmt(hdg_tick_labels[i], "%03d", shown);
        lv_obj_align(hdg_tick_labels[i], LV_ALIGN_BOTTOM_MID, offset, -8);
    }
}
