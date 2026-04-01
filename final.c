#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "audio.h"
#include "samples.h"

#define PIXEL_BUF_CTRL_BASE   0xFF203020
#define KEY_BASE              0xFF200050
#define KEY_INTMASK           0xFF200058
#define KEY_EDGE              0xFF20005C
#define HEX3_HEX0_BASE        0xFF200020

#define SCREEN_WIDTH          320
#define SCREEN_HEIGHT         240

#define RADAR_CX              190
#define RADAR_CY              120
#define RADAR_RADIUS_PIX      85

#define NUM_AIRCRAFT          24
#define MAX_RADIUS_KM         200

#define SCALE                 10
#define MAX_RADIUS_UNITS      (MAX_RADIUS_KM * SCALE)

#define BLACK                 0x0000
#define GREEN                 0x07E0
#define DARK_GREEN            0x03E0
#define SWEEP_FILL            0x04E0
#define RED                   0xF800
#define YELLOW                0xFFE0
#define CYAN                  0x07FF

#define SWEEP_STEPS           64
#define SWEEP_WIDTH_STEPS     10
#define SWEEP_FRAMES_PER_STEP 1

#define TEXT_SCALE            1

#define KM_PER_UNIT           0.1
#define SIM_SECONDS_PER_FRAME 0.3

#define TIMER_IRQ_MASK        0x00010000
#define KEY_IRQ_MASK          0x00040000

volatile int pixel_buffer_start;

short int Buffer1[240][512];
short int Buffer2[240][512];

typedef struct {
    char id[8];
    char origin[4];
    int capacity;
    double x;
    double y;
    double dir_x;
    double dir_y;
    double speed_kmh;
} Aircraft;

const Aircraft initial_aircraft[NUM_AIRCRAFT] = {
   {"FL01", "BXG", 181, 139.0, -100.0, -1.0, -1.0, 850.0},
    {"OZ8976", "CJU", 128, 137.0, -188.0, -2.0, 2.0, 830.0},    
    {"J6759", "CRK", 122, -129.0, -121.0, -2.0, -1.0, 820.0},
    {"DL7880", "KTI", 309, -26.0, -128.0, 2.0, 1.0, 900.0},
    {"FL05", "TCW", 260, 117.0, -24.0, 1.0, 1.0, 870.0},
    {"DV2703", "ALA", 129, -130.0, 150.0, 1.0, -2.0, 840.0},
    {"SQ4569", "WLG", 125, -101.0, -391.0, 1.0, 1.0, 880.0},
    {"FL08", "TSV", 196, 59.0, -363.0, 2.0, -2.0, 860.0},
    {"FL624", "SYD", 155, -190.0, 359.0, 1.0, -1.0, 830.0},
    {"FL2355", "CNS", 165, 187.0, -257.0, 1.0, -2.0, 845.0},
    {"FL11", "BWU", 252, 364.0, -117.0, -1.0, 1.0, 870.0},
    {"UA7296", "KTI", 205, -276.0, 196.0, 1.0, -2.0, 890.0},
    {"O7912", "TPE", 218, 320.0, -630.0, -1.0, -1.0, 910.0},
    {"BZ201", "DEL", 149, 915.0, 330.0, -1.0, 1.0, 860.0},
    {"ID5336", "MEL", 247, -511.0, 703.0, -2.0, 1.0, 880.0},
    {"AI9895", "GOX", 211, -432.0, -845.0, -1.0, 1.0, 900.0},
    {"VA7010", "SYD", 267, -170.0, 831.0, 2.0, -1.0, 870.0},
    {"SQ4253", "SYD", 273, -695.0, -475.0, 1.0, 2.0, 850.0},
    {"OZ6494", "SYD", 314, -1052.0, -1384.0, 2.0, -2.0, 910.0},
    {"NH7970", "SYD", 246, -1324.0, 620.0, -1.0, 2.0, 880.0},
    {"EY4420", "SYD", 316, -1690.0, -374.0, 2.0, 2.0, 900.0},
    {"CA5142", "SYD", 153, 1002.0, -1481.0, 1.0, 1.0, 860.0},
    {"AI6274", "SYD", 174, -1303.0, -92.0, -2.0, 1.0, 840.0},
    {"FV6686", "IKT", 304, 1170.0, -1219.0, -2.0, 1.0, 870.0},
};

Aircraft aircraft[NUM_AIRCRAFT];

const int radius_modes[4] = {25, 50, 100, 200};
int mode_index = 0;
bool running = true;

bool target_locked = false;
int locked_index = -1;

volatile int request_toggle_run = 0;
volatile int request_zoom_in = 0;
volatile int request_zoom_out = 0;
volatile int request_lock_toggle = 0;

const double CENTER_LAT = -36.8509;
const double CENTER_LON = 174.7645;
const double COS_CENTER_LAT = 0.763;

const int sweep_dx[SWEEP_STEPS] = {
     85,  85,  83,  81,  79,  75,  71,  66,
     60,  54,  47,  40,  33,  25,  17,   8,
      0,  -8, -17, -25, -33, -40, -47, -54,
    -60, -66, -71, -75, -79, -81, -83, -85,
    -85, -85, -83, -81, -79, -75, -71, -66,
    -60, -54, -47, -40, -33, -25, -17,  -8,
      0,   8,  17,  25,  33,  40,  47,  54,
     60,  66,  71,  75,  79,  81,  83,  85
};

const int sweep_dy[SWEEP_STEPS] = {
      0,   8,  17,  25,  33,  40,  47,  54,
     60,  66,  71,  75,  79,  81,  83,  85,
     85,  85,  83,  81,  79,  75,  71,  66,
     60,  54,  47,  40,  33,  25,  17,   8,
      0,  -8, -17, -25, -33, -40, -47, -54,
    -60, -66, -71, -75, -79, -81, -83, -85,
    -85, -85, -83, -81, -79, -75, -71, -66,
    -60, -54, -47, -40, -33, -25, -17,  -8
};

int sweep_index = 0;
int sweep_frame_counter = 0;

int abs_int(int x);
void reset_system_state(void);
void init_graphics(void);
void init_aircraft(void);
void init_pushbutton_interrupts(void);
void init_interrupts(void);
void process_requests(void);
void display_radius_on_hex(int radius);
void update_aircraft(void);
int find_closest_aircraft_in_sweep(void);
bool aircraft_in_current_sweep(int ax, int ay);
void aircraft_to_latlon(int index, double *lat, double *lon);
void update_sweep(void);
void draw_sweep_sector(void);
void draw_target_info(void);
void draw_char(int x, int y, char c, short int colour, int scale);
void draw_text(int x, int y, const char *str, short int colour, int scale);
const uint8_t *glyph_for_char(char c);
void wait_for_vsync(void);
void plot_pixel(int x, int y, short int colour);
void clear_screen(void);
void draw_line(int x0, int y0, int x1, int y1, short int colour);
void draw_circle(int cx, int cy, int r, short int colour);
void draw_filled_box(int cx, int cy, int half_size, short int colour);
void draw_radar_scene(void);

int abs_int(int x) {
    return (x < 0) ? -x : x;
}

static const uint8_t seg_code[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66,
    0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

void display_radius_on_hex(int radius) {
    volatile int *hex_ptr = (int *)HEX3_HEX0_BASE;
    int ones = radius % 10;
    int tens = (radius / 10) % 10;
    int hundreds = (radius / 100) % 10;
    int value = 0;

    value |= seg_code[ones];
    value |= seg_code[tens] << 8;

    if (radius >= 100) {
        value |= seg_code[hundreds] << 16;
    }

    *hex_ptr = value;
}

void reset_system_state(void) {
    running = true;
    mode_index = 0;
    target_locked = false;
    locked_index = -1;
    sweep_index = 0;
    sweep_frame_counter = 0;

    request_toggle_run = 0;
    request_zoom_in = 0;
    request_zoom_out = 0;
    request_lock_toggle = 0;
}

void init_graphics(void) {
    volatile int *pixel_ctrl_ptr = (int *)PIXEL_BUF_CTRL_BASE;

    *(pixel_ctrl_ptr + 1) = (int)&Buffer1;
    wait_for_vsync();

    pixel_buffer_start = *pixel_ctrl_ptr;
    clear_screen();

    *(pixel_ctrl_ptr + 1) = (int)&Buffer2;
    pixel_buffer_start = *(pixel_ctrl_ptr + 1);
    clear_screen();
}

void init_aircraft(void) {
    int i;
    for (i = 0; i < NUM_AIRCRAFT; i++) {
        aircraft[i] = initial_aircraft[i];
    }
}

void init_pushbutton_interrupts(void) {
    volatile int *key_mask = (int *)KEY_INTMASK;
    volatile int *key_edge = (int *)KEY_EDGE;

    *key_edge = 0xF;
    *key_mask = 0xF;
}

void init_interrupts(void) {
    int mie_value;

    asm volatile ("csrw mstatus, zero");
    asm volatile ("la t0, interrupt_handler");
    asm volatile ("csrw mtvec, t0");

    mie_value = TIMER_IRQ_MASK | KEY_IRQ_MASK;
    asm volatile ("csrw mie, %0" : : "r"(mie_value));

    asm volatile ("li t0, 0x8");
    asm volatile ("csrs mstatus, t0");
}

void process_requests(void) {
    if (request_toggle_run) {
        request_toggle_run = 0;
        running = !running;
    }

    if (request_zoom_in) {
        request_zoom_in = 0;
        if (mode_index < 3) {
            mode_index++;
        }
    }

    if (request_zoom_out) {
        request_zoom_out = 0;
        if (mode_index > 0) {
            mode_index--;
        }
    }

    if (request_lock_toggle) {
        int idx;
        request_lock_toggle = 0;

        if (target_locked) {
            target_locked = false;
            locked_index = -1;
            audio_stop();
        } else {
            idx = find_closest_aircraft_in_sweep();
            if (idx >= 0) {
                target_locked = true;
                locked_index = idx;
                audio_start_sample(audio_table[idx]);
            }
        }
    }
}

void update_aircraft(void) {
    int i;
    for (i = 0; i < NUM_AIRCRAFT; i++) {
        double dx = aircraft[i].dir_x;
        double dy = aircraft[i].dir_y;
        double len = sqrt(dx * dx + dy * dy);

        if (len == 0.0) {
            continue;
        }

        {
            double unit_dx = dx / len;
            double unit_dy = dy / len;
            double speed_km_per_sec = aircraft[i].speed_kmh / 3600.0;
            double distance_km_this_frame = speed_km_per_sec * SIM_SECONDS_PER_FRAME;
            double distance_units_this_frame = distance_km_this_frame / KM_PER_UNIT;

            aircraft[i].x += unit_dx * distance_units_this_frame;
            aircraft[i].y += unit_dy * distance_units_this_frame;

            {
                double d2 = aircraft[i].x * aircraft[i].x + aircraft[i].y * aircraft[i].y;
                double max2 = (double)MAX_RADIUS_UNITS * (double)MAX_RADIUS_UNITS;

                if (d2 > max2) {
                    aircraft[i].x -= unit_dx * distance_units_this_frame;
                    aircraft[i].y -= unit_dy * distance_units_this_frame;
                    aircraft[i].dir_x = -aircraft[i].dir_x;
                    aircraft[i].dir_y = -aircraft[i].dir_y;
                }
            }
        }
    }
}

bool aircraft_in_current_sweep(int ax, int ay) {
    int trail_start = sweep_index - SWEEP_WIDTH_STEPS;
    int ax0;
    int ay0;
    int bx0;
    int by0;
    long cross1;
    long cross2;

    if (trail_start < 0) {
        trail_start += SWEEP_STEPS;
    }

    ax0 = sweep_dx[trail_start];
    ay0 = sweep_dy[trail_start];
    bx0 = sweep_dx[sweep_index];
    by0 = sweep_dy[sweep_index];

    cross1 = (long)ax0 * ay - (long)ay0 * ax;
    cross2 = (long)ax * by0 - (long)ay * bx0;

    return (cross1 >= 0 && cross2 >= 0);
}

int find_closest_aircraft_in_sweep(void) {
    int current_radius = radius_modes[mode_index];
    int current_units = current_radius * SCALE;
    int best_idx = -1;
    double best_d2 = 1e30;
    double limit2 = (double)current_units * (double)current_units;
    int i;

    for (i = 0; i < NUM_AIRCRAFT; i++) {
        double x = aircraft[i].x;
        double y = aircraft[i].y;
        double d2 = x * x + y * y;

        if (d2 <= limit2) {
            if (aircraft_in_current_sweep((int)x, (int)y)) {
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_idx = i;
                }
            }
        }
    }

    return best_idx;
}

void aircraft_to_latlon(int index, double *lat, double *lon) {
    double x_km = aircraft[index].x / 10.0;
    double y_km = aircraft[index].y / 10.0;

    *lat = CENTER_LAT + (y_km / 111.0);
    *lon = CENTER_LON + (x_km / (111.0 * COS_CENTER_LAT));
}

void update_sweep(void) {
    sweep_frame_counter++;

    if (sweep_frame_counter >= SWEEP_FRAMES_PER_STEP) {
        sweep_frame_counter = 0;
        sweep_index++;
        if (sweep_index >= SWEEP_STEPS) {
            sweep_index = 0;
        }
    }
}

void draw_sweep_sector(void) {
    int trail_start = sweep_index - SWEEP_WIDTH_STEPS;
    int k;

    if (trail_start < 0) {
        trail_start += SWEEP_STEPS;
    }

    k = trail_start;

    while (1) {
        draw_line(RADAR_CX, RADAR_CY,
                  RADAR_CX + sweep_dx[k],
                  RADAR_CY - sweep_dy[k],
                  SWEEP_FILL);

        if (k == sweep_index) {
            break;
        }

        k++;
        if (k >= SWEEP_STEPS) {
            k = 0;
        }
    }

    draw_line(RADAR_CX, RADAR_CY,
              RADAR_CX + sweep_dx[trail_start],
              RADAR_CY - sweep_dy[trail_start],
              DARK_GREEN);

    draw_line(RADAR_CX, RADAR_CY,
              RADAR_CX + sweep_dx[sweep_index],
              RADAR_CY - sweep_dy[sweep_index],
              GREEN);
}

void draw_target_info(void) {
    if (!target_locked || locked_index < 0 || locked_index >= NUM_AIRCRAFT) {
        draw_text(6, 6, "NO LOCK", CYAN, TEXT_SCALE);
        return;
    }

    {
        double lat;
        double lon;
        char line1[32];
        char line2[32];
        char line3[32];
        char line4[32];
        char line5[32];

        aircraft_to_latlon(locked_index, &lat, &lon);

        snprintf(line1, sizeof(line1), "ID:%s", aircraft[locked_index].id);
        snprintf(line2, sizeof(line2), "ORG:%s", aircraft[locked_index].origin);
        snprintf(line3, sizeof(line3), "CAP:%d", aircraft[locked_index].capacity);
        snprintf(line4, sizeof(line4), "LAT:%.4f", lat);
        snprintf(line5, sizeof(line5), "LON:%.4f", lon);

        draw_text(6, 6,  line1, CYAN, TEXT_SCALE);
        draw_text(6, 18, line2, CYAN, TEXT_SCALE);
        draw_text(6, 30, line3, CYAN, TEXT_SCALE);
        draw_text(6, 42, line4, CYAN, TEXT_SCALE);
        draw_text(6, 54, line5, CYAN, TEXT_SCALE);
    }
}

const uint8_t *glyph_for_char(char c) {
    static const uint8_t SPACE[7] = {0,0,0,0,0,0,0};
    static const uint8_t DASH[7]  = {0,0,0,31,0,0,0};
    static const uint8_t DOT[7]   = {0,0,0,0,0,12,12};
    static const uint8_t COLON[7] = {0,12,12,0,12,12,0};

    static const uint8_t ZERO[7]  = {14,17,19,21,25,17,14};
    static const uint8_t ONE[7]   = {4,12,4,4,4,4,14};
    static const uint8_t TWO[7]   = {14,17,1,2,4,8,31};
    static const uint8_t THREE[7] = {30,1,1,14,1,1,30};
    static const uint8_t FOUR[7]  = {2,6,10,18,31,2,2};
    static const uint8_t FIVE[7]  = {31,16,16,30,1,1,30};
    static const uint8_t SIX[7]   = {14,16,16,30,17,17,14};
    static const uint8_t SEVEN[7] = {31,1,2,4,8,8,8};
    static const uint8_t EIGHT[7] = {14,17,17,14,17,17,14};
    static const uint8_t NINE[7]  = {14,17,17,15,1,1,14};

    static const uint8_t A[7] = {14,17,17,31,17,17,17};
    static const uint8_t B[7] = {30,17,17,30,17,17,30};
    static const uint8_t C[7] = {14,17,16,16,16,17,14};
    static const uint8_t D[7] = {30,17,17,17,17,17,30};
    static const uint8_t E[7] = {31,16,16,30,16,16,31};
    static const uint8_t F[7] = {31,16,16,30,16,16,16};
    static const uint8_t G[7] = {14,17,16,23,17,17,14};
    static const uint8_t H[7] = {17,17,17,31,17,17,17};
    static const uint8_t I[7] = {14,4,4,4,4,4,14};
    static const uint8_t J[7] = {1,1,1,1,17,17,14};
    static const uint8_t K[7] = {17,18,20,24,20,18,17};
    static const uint8_t L[7] = {16,16,16,16,16,16,31};
    static const uint8_t M[7] = {17,27,21,21,17,17,17};
    static const uint8_t N[7] = {17,25,21,19,17,17,17};
    static const uint8_t O[7] = {14,17,17,17,17,17,14};
    static const uint8_t P[7] = {30,17,17,30,16,16,16};
    static const uint8_t Q[7] = {14,17,17,17,21,18,13};
    static const uint8_t R[7] = {30,17,17,30,20,18,17};
    static const uint8_t S[7] = {15,16,16,14,1,1,30};
    static const uint8_t T[7] = {31,4,4,4,4,4,4};
    static const uint8_t U[7] = {17,17,17,17,17,17,14};
    static const uint8_t V[7] = {17,17,17,17,17,10,4};
    static const uint8_t W[7] = {17,17,17,21,21,21,10};
    static const uint8_t X[7] = {17,17,10,4,10,17,17};
    static const uint8_t Y[7] = {17,17,10,4,4,4,4};
    static const uint8_t Z[7] = {31,1,2,4,8,16,31};

    switch (c) {
        case ' ': return SPACE;
        case '-': return DASH;
        case '.': return DOT;
        case ':': return COLON;
        case '0': return ZERO;
        case '1': return ONE;
        case '2': return TWO;
        case '3': return THREE;
        case '4': return FOUR;
        case '5': return FIVE;
        case '6': return SIX;
        case '7': return SEVEN;
        case '8': return EIGHT;
        case '9': return NINE;
        case 'A': return A;
        case 'B': return B;
        case 'C': return C;
        case 'D': return D;
        case 'E': return E;
        case 'F': return F;
        case 'G': return G;
        case 'H': return H;
        case 'I': return I;
        case 'J': return J;
        case 'K': return K;
        case 'L': return L;
        case 'M': return M;
        case 'N': return N;
        case 'O': return O;
        case 'P': return P;
        case 'Q': return Q;
        case 'R': return R;
        case 'S': return S;
        case 'T': return T;
        case 'U': return U;
        case 'V': return V;
        case 'W': return W;
        case 'X': return X;
        case 'Y': return Y;
        case 'Z': return Z;
        default:  return SPACE;
    }
}

void draw_char(int x, int y, char c, short int colour, int scale) {
    const uint8_t *g = glyph_for_char(c);
    int row;
    int col;
    int dy;
    int dx;

    for (row = 0; row < 7; row++) {
        for (col = 0; col < 5; col++) {
            if (g[row] & (1 << (4 - col))) {
                for (dy = 0; dy < scale; dy++) {
                    for (dx = 0; dx < scale; dx++) {
                        plot_pixel(x + col * scale + dx,
                                   y + row * scale + dy,
                                   colour);
                    }
                }
            }
        }
    }
}

void draw_text(int x, int y, const char *str, short int colour, int scale) {
    int cursor_x = x;

    while (*str) {
        draw_char(cursor_x, y, *str, colour, scale);
        cursor_x += 6 * scale;
        str++;
    }
}

void plot_pixel(int x, int y, short int colour) {
    volatile short int *one_pixel_address;

    if (x < 0 || x >= SCREEN_WIDTH || y < 0 || y >= SCREEN_HEIGHT) {
        return;
    }

    one_pixel_address =
        (volatile short int *)(pixel_buffer_start + (y << 10) + (x << 1));
    *one_pixel_address = colour;
}

void clear_screen(void) {
    int y;
    int x;

    for (y = 0; y < SCREEN_HEIGHT; y++) {
        for (x = 0; x < SCREEN_WIDTH; x++) {
            plot_pixel(x, y, BLACK);
        }
    }
}

void draw_filled_box(int cx, int cy, int half_size, short int colour) {
    int y;
    int x;

    for (y = cy - half_size; y <= cy + half_size; y++) {
        for (x = cx - half_size; x <= cx + half_size; x++) {
            plot_pixel(x, y, colour);
        }
    }
}

void draw_line(int x0, int y0, int x1, int y1, short int colour) {
    bool is_steep = abs_int(y1 - y0) > abs_int(x1 - x0);
    int temp;
    int delta_x;
    int delta_y;
    int error;
    int y;
    int y_step;
    int x;

    if (is_steep) {
        temp = x0; x0 = y0; y0 = temp;
        temp = x1; x1 = y1; y1 = temp;
    }

    if (x0 > x1) {
        temp = x0; x0 = x1; x1 = temp;
        temp = y0; y0 = y1; y1 = temp;
    }

    delta_x = x1 - x0;
    delta_y = abs_int(y1 - y0);
    error = -(delta_x / 2);
    y = y0;
    y_step = (y0 < y1) ? 1 : -1;

    for (x = x0; x <= x1; x++) {
        if (is_steep) {
            plot_pixel(y, x, colour);
        } else {
            plot_pixel(x, y, colour);
        }

        error += delta_y;
        if (error > 0) {
            y += y_step;
            error -= delta_x;
        }
    }
}

void draw_circle(int cx, int cy, int r, short int colour) {
    int x = r;
    int y = 0;
    int err = 0;

    while (x >= y) {
        plot_pixel(cx + x, cy + y, colour);
        plot_pixel(cx + y, cy + x, colour);
        plot_pixel(cx - y, cy + x, colour);
        plot_pixel(cx - x, cy + y, colour);
        plot_pixel(cx - x, cy - y, colour);
        plot_pixel(cx - y, cy - x, colour);
        plot_pixel(cx + y, cy - x, colour);
        plot_pixel(cx + x, cy - y, colour);

        y++;
        if (err <= 0) {
            err += 2 * y + 1;
        } else {
            x--;
            err += 2 * (y - x) + 1;
        }
    }
}

void draw_radar_scene(void) {
    int current_radius = radius_modes[mode_index];
    int current_units = current_radius * SCALE;
    double limit2 = (double)current_units * (double)current_units;
    int i;

    clear_screen();

    draw_circle(RADAR_CX, RADAR_CY, RADAR_RADIUS_PIX, GREEN);
    draw_circle(RADAR_CX, RADAR_CY, (RADAR_RADIUS_PIX * 3) / 4, DARK_GREEN);
    draw_circle(RADAR_CX, RADAR_CY, (RADAR_RADIUS_PIX * 2) / 4, DARK_GREEN);
    draw_circle(RADAR_CX, RADAR_CY, (RADAR_RADIUS_PIX * 1) / 4, DARK_GREEN);

    draw_line(RADAR_CX - RADAR_RADIUS_PIX, RADAR_CY,
              RADAR_CX + RADAR_RADIUS_PIX, RADAR_CY, DARK_GREEN);
    draw_line(RADAR_CX, RADAR_CY - RADAR_RADIUS_PIX,
              RADAR_CX, RADAR_CY + RADAR_RADIUS_PIX, DARK_GREEN);
    draw_line(RADAR_CX - 60, RADAR_CY - 60,
              RADAR_CX + 60, RADAR_CY + 60, DARK_GREEN);
    draw_line(RADAR_CX - 60, RADAR_CY + 60,
              RADAR_CX + 60, RADAR_CY - 60, DARK_GREEN);

    draw_sweep_sector();
    draw_filled_box(RADAR_CX, RADAR_CY, 2, YELLOW);

    for (i = 0; i < NUM_AIRCRAFT; i++) {
        double x = aircraft[i].x;
        double y = aircraft[i].y;
        double d2 = x * x + y * y;

        if (d2 <= limit2) {
            int sx = RADAR_CX + (int)((x * RADAR_RADIUS_PIX) / current_units);
            int sy = RADAR_CY - (int)((y * RADAR_RADIUS_PIX) / current_units);
            short int colour = RED;

            if (target_locked && i == locked_index) {
                colour = YELLOW;
            }

            draw_filled_box(sx, sy, 1, colour);
        }
    }

    draw_target_info();
}

void wait_for_vsync(void) {
    volatile int *pixel_ctrl_ptr = (int *)PIXEL_BUF_CTRL_BASE;
    int status;

    *pixel_ctrl_ptr = 1;
    status = *(pixel_ctrl_ptr + 3);

    while ((status & 0x01) != 0) {
        status = *(pixel_ctrl_ptr + 3);
    }
}

void key_isr(void) {
    volatile int *key_edge = (int *)KEY_EDGE;
    int press = *key_edge;

    *key_edge = press;

    if (press & 0x1) {
        request_toggle_run = 1;
    }
    if (press & 0x2) {
        request_zoom_in = 1;
    }
    if (press & 0x4) {
        request_zoom_out = 1;
    }
    if (press & 0x8) {
        request_lock_toggle = 1;
    }
}

void interrupt_handler(void) __attribute__((interrupt));
void interrupt_handler(void) {
    unsigned int mcause;
    unsigned int cause;

    asm volatile ("csrr %0, mcause" : "=r"(mcause));
    cause = mcause & 0x7FFFFFFF;

    if (cause == 16) {
        audio_timer_isr();
    } else if (cause == 18) {
        key_isr();
    }
}

int main(void) {
    volatile int *pixel_ctrl_ptr = (int *)PIXEL_BUF_CTRL_BASE;

    reset_system_state();
    init_graphics();
    init_aircraft();
    init_pushbutton_interrupts();
    audio_init();
    init_interrupts();

    display_radius_on_hex(radius_modes[mode_index]);

    clear_screen();
    wait_for_vsync();
    pixel_buffer_start = *(pixel_ctrl_ptr + 1);
    clear_screen();

    while (1) {
        process_requests();
        display_radius_on_hex(radius_modes[mode_index]);

        if (running) {
            update_aircraft();
            update_sweep();
        }

        draw_radar_scene();

        wait_for_vsync();
        pixel_buffer_start = *(pixel_ctrl_ptr + 1);
    }

    return 0;
}
