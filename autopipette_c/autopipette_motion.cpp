// #include <stdio.h>
// #include "pico/stdlib.h"
// #include "hardware/i2c.h"
// #include "hardware/timer.h"
// #include "hardware/uart.h"

// // ── Pin assignments (locked) ──────────────────────────
// #define Z_STEP_PIN      2
// #define Z_DIR_PIN       3
// #define X_STEP_PIN      6
// #define X_DIR_PIN       7
// #define EN_PIN          8

// #define I2C_PORT        i2c0
// #define I2C_SDA         4       // MPR121 SDA
// #define I2C_SCL         5       // MPR121 SCL

// #define UART_ID         uart0
// #define BAUD_RATE       115200
// #define UART_TX_PIN     0       // TMC2209 UART
// #define UART_RX_PIN     1

// #define ADC_PRESSURE    26      // MPXV7002
// #define IR_BEAM_PIN     15      // IR break-beam

// // ── Motion constants ──────────────────────────────────
// #define STEPS_PER_REV   3200    // 200 full steps × 16 microsteps
// #define MM_PER_REV      8.0f   // T8 8mm lead
// #define STEPS_PER_MM    (STEPS_PER_REV / MM_PER_REV)  // 400 steps/mm
// #define STEP_DELAY_US   500     // starting point, tune later

// // ── State ─────────────────────────────────────────────
// static float z_position_mm = 0.0f;



// int main()
// {
//     // stdio_init_all();

//     // // I2C Initialisation. Using it at 400Khz.
//     // i2c_init(I2C_PORT, 400*1000);
    
//     // gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
//     // gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
//     // gpio_pull_up(I2C_SDA);
//     // gpio_pull_up(I2C_SCL);
//     // // For more examples of I2C use see https://github.com/raspberrypi/pico-examples/tree/master/i2c

//     // // Timer example code - This example fires off the callback after 2000ms
//     // add_alarm_in_ms(2000, alarm_callback, NULL, false);
//     // // For more examples of timer use see https://github.com/raspberrypi/pico-examples/tree/master/timer

//     // // Set up our UART
//     // uart_init(UART_ID, BAUD_RATE);
//     // // Set the TX and RX pins by using the function select on the GPIO
//     // // Set datasheet for more information on function select
//     // gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
//     // gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
    
//     // // Use some the various UART functions to send out data
//     // // In a default system, printf will also output via the default UART
    
//     // // Send out a string, with CR/LF conversions
//     // uart_puts(UART_ID, " Hello, UART!\n");
    
//     // // For more examples of UART use see https://github.com/raspberrypi/pico-examples/tree/master/uart

//     // while (true) {
//     //     printf("Hello, world!\n");
//     //     sleep_ms(1000);
//     // }
// }
