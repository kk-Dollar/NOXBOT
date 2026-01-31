#include "uart_transport.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include <string.h>

/* ================= UART CONFIG ================= */

#define UART_PORT   UART_NUM_1
#define TX_PIN      17
#define RX_PIN      16
#define BAUD_RATE   115200

/* Binary frame: 16 bytes
 * [float posL][float velL][float posR][float velR]
 */

/* ================= INTERNAL STATE ================= */

static float pos_l = 0.0f;
static float vel_l = 0.0f;
static float pos_r = 0.0f;
static float vel_r = 0.0f;
static int64_t last_rx_ms = -1;

/* ================= RX TASK ================= */

/* ================= RX TASK ================= */

static void uart_rx_task(void *arg)
{
    uint8_t buf[16];
    int offset = 0;

    while (1)
    {
        int n = uart_read_bytes(
            UART_PORT,
            buf + offset,
            sizeof(buf) - offset,
            pdMS_TO_TICKS(50)
        );

        if (n <= 0)
            continue;

        offset += n;

        /* Wait until full frame is received */
        if (offset < sizeof(buf))
            continue;

        /* Full 16-byte frame received */
        memcpy(&pos_l, &buf[0],  4);
        memcpy(&vel_l, &buf[4],  4);
        memcpy(&pos_r, &buf[8],  4);
        memcpy(&vel_r, &buf[12], 4);

        last_rx_ms = esp_timer_get_time() / 1000;

        /* Reset for next frame */
        offset = 0;
    }
}


/* ================= PUBLIC API ================= */

void uart_transport_init(void)
{
    uart_config_t cfg = {
        .baud_rate = BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };

    uart_driver_install(UART_PORT, 256, 0, 0, NULL, 0);
    uart_param_config(UART_PORT, &cfg);
    uart_set_pin(UART_PORT, TX_PIN, RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    xTaskCreate(uart_rx_task, "uart_rx", 4096, NULL, 7, NULL);
}

/* ESP32 → STM32 */
void uart_send_wheel_cmd(float left_rad_s, float right_rad_s)
{
    uint8_t buf[8];
    memcpy(&buf[0], &left_rad_s, 4);
    memcpy(&buf[4], &right_rad_s, 4);
    uart_write_bytes(UART_PORT, buf, sizeof(buf));
}

/* STM32 → ESP32 */
bool uart_get_feedback(float *pl, float *vl,
                       float *pr, float *vr,
                       int64_t *age_ms)
{
    if (last_rx_ms < 0)
        return false;

    if (pl) *pl = pos_l;
    if (vl) *vl = vel_l;
    if (pr) *pr = pos_r;
    if (vr) *vr = vel_r;

    if (age_ms)
        *age_ms = (esp_timer_get_time() / 1000) - last_rx_ms;

    return true;
}

/* Startup synchronization helper */
bool uart_wait_ready(uint32_t timeout_ms)
{
    int64_t start = esp_timer_get_time() / 1000;

    while ((esp_timer_get_time() / 1000 - start) < timeout_ms)
    {
        uart_send_wheel_cmd(0.0f, 0.0f);
        vTaskDelay(pdMS_TO_TICKS(50));

        int64_t age;
        if (uart_get_feedback(NULL, NULL, NULL, NULL, &age))
        {
            if (age < 100)
                return true;
        }
    }
    return false;
}
