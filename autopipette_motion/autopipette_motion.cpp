#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"

// ── Pin assignments ───────────────────────────────────
#define Z_STEP_PIN      2
#define Z_DIR_PIN       3
#define X_STEP_PIN      6
#define X_DIR_PIN       7
#define EN_PIN          8
#define IR_BEAM_PIN     15

// ── Motion constants ──────────────────────────────────
#define STEPS_PER_REV   3200
#define MM_PER_REV      8.0f
#define STEPS_PER_MM    (STEPS_PER_REV / MM_PER_REV)
#define DEFAULT_SPEED   10.0f   // mm/s, safe starting speed

// ── State ─────────────────────────────────────────────
static float z_position_mm = 0.0f;

// ── Motion functions ──────────────────────────────────
void motion_init() {
    gpio_init(Z_STEP_PIN);  gpio_set_dir(Z_STEP_PIN, GPIO_OUT);
    gpio_init(Z_DIR_PIN);   gpio_set_dir(Z_DIR_PIN,  GPIO_OUT);
    gpio_init(EN_PIN);      gpio_set_dir(EN_PIN,      GPIO_OUT);
    gpio_put(EN_PIN, 0);    // TMC2209: EN low = enabled
}

void move_z_mm(float mm, float speed_mm_s) {
    int steps = (int)(mm * STEPS_PER_MM);
    if (steps == 0) return;

    // Direction
    if (steps > 0) {
        gpio_put(Z_DIR_PIN, 1);  // down
    } else {
        gpio_put(Z_DIR_PIN, 0);  // up
        steps = -steps;
    }

    // Step delay from speed
    uint32_t step_delay_us = (uint32_t)(1000000.0f / (speed_mm_s * STEPS_PER_MM));

    for (int i = 0; i < steps; i++) {
        gpio_put(Z_STEP_PIN, 1);
        sleep_us(step_delay_us / 2);
        gpio_put(Z_STEP_PIN, 0);
        sleep_us(step_delay_us / 2);
    }

    // Update position
    z_position_mm += mm;
}

float get_z_position_mm() {
    return z_position_mm;
}

void home_z() {
    // For now: move up until IR beam clears or fixed distance
    // Replace with real endstop logic later
    gpio_put(Z_DIR_PIN, 0);  // up
    z_position_mm = 0.0f;
}

// ── Main ──────────────────────────────────────────────
int main() {
    stdio_init_all();
    motion_init();

    sleep_ms(2000);  // wait for USB serial to connect
    printf("Autopipette motion test starting...\n");

    // Test: move down 20mm, wait, move back up
    printf("Moving down 20mm\n");
    move_z_mm(20.0f, DEFAULT_SPEED);
    printf("Position: %.2f mm\n", get_z_position_mm());

    sleep_ms(1000);

    printf("Moving up 20mm\n");
    move_z_mm(-20.0f, DEFAULT_SPEED);
    printf("Position: %.2f mm\n", get_z_position_mm());

    while (true) {
        tight_loop_contents();
    }
}