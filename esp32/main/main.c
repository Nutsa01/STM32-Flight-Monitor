/* Reads the STM32 messages on UART0 and updates the screen */
#include "driver/uart.h"
#include "waveshare_rgb_lcd_port.h"
#include "flight_message.h"
#include "flight_display.h"

// UART used for the STM32
#define ESP32_UART_NUM      UART_NUM_0
#define ESP32_UART_TX_PIN   43
#define ESP32_UART_RX_PIN   44
#define ESP32_UART_BAUD     115200
#define ESP32_RX_BUFFER     1024

// Max line length
#define LINE_MAX            160

// Time without a valid message before NO DATA
#define NO_DATA_MS          1000

static void esp32_uart_init(void);
static void rx_task(void *arg);


void app_main(void)
{
    waveshare_esp32_s3_rgb_lcd_init();
    esp32_uart_init();

    // Create the screen before starting the task
    flight_display_init();

    // UART task, 8 KB
    xTaskCreate(rx_task, "rx_task", 8192, NULL, 3, NULL);

    ESP_LOGI(TAG, "Flight monitor display ready");
}


// Same settings as USART1 on the STM32
static void esp32_uart_init(void)
{
    uart_config_t uart_config = {
        .baud_rate = ESP32_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };

    ESP_ERROR_CHECK(uart_driver_install(ESP32_UART_NUM, ESP32_RX_BUFFER, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(ESP32_UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(ESP32_UART_NUM, ESP32_UART_TX_PIN, ESP32_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

// Read the bytes, build the line, then parse it
static void rx_task(void *arg)
{
    uint8_t c;
    char line[LINE_MAX];
    int line_length = 0;

    uint32_t good_messages = 0;
    uint32_t bad_messages = 0;
    flight_message_t message;

    TickType_t last_message = xTaskGetTickCount();
    bool no_data = false;

    while (1) {

        // Read one byte, wait 100 ms max
        if (uart_read_bytes(ESP32_UART_NUM, &c, 1, pdMS_TO_TICKS(100)) != 1) {

            // Show NO DATA once (after 1 s without message)
            if (!no_data && ((xTaskGetTickCount() - last_message) > pdMS_TO_TICKS(NO_DATA_MS))) {
                no_data = true;
                flight_display_no_data();
            }
            continue;
        }

        if (c == '\n') {
            line[line_length] = '\0';
            line_length = 0;

            if (flight_message_parse(line, &message)) {
                good_messages++;
                last_message = xTaskGetTickCount();
                no_data = false;
                flight_display_update(&message);
            } else {
                bad_messages++;
            }

            flight_display_set_counters(good_messages, bad_messages);

        } else if (c == '\r') {
            // Ignore \r

        } else if (line_length < (LINE_MAX - 1)) {
            line[line_length] = c;
            line_length++;

        } else {
            // Reset the line
            line_length = 0;
        }
    }
}
