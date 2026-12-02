# STM32-Flight-Monitor

<h3 align="center"><b>English</b> · <a href="README.fr.md">Français</a></h3>

Personal project to learn embedded programming on STM32. The STM32 reads an MPU6050 and a BME280, computes the attitude, the altitude and the vertical speed, triggers alarms with a buzzer and sends the data to an ESP32-S3 screen.

## Diagram

<p align="center">
  <img src="docs/diagram.png" width="700">
</p>

## Screen

<p align="center">
  <img src="docs/screen.jpg" width="700">
</p>

## Features

### STM32

- Reads the MPU6050 (100 Hz) and the BME280 (10 Hz) over I2C
- Roll and pitch from the accelerometer and the gyroscope (complementary filter), heading from the gyroscope
- Altitude from the barometer, vertical speed from the accelerometer corrected by the barometer
- Buzzer alarms with a different beep for each one: bank over 45°, pitch over 30°, vertical speed under -2 m/s, temperature over 50 °C or under 0 °C, sensor lost
- Detects when a sensor stops answering on the I2C bus, and restarts it when it comes back
- Watchdog that resets the board if the main loop freezes
- Sends the data to the ESP32 at 20 Hz over UART with DMA, with a checksum

### ESP32-S3

- Receives the messages in a FreeRTOS task and checks the checksum
- Cockpit style screen made with LVGL: artificial horizon, heading tape, altitude, vertical speed, temperature, pressure, uptime
- Sensor status and active alarm at the top of the screen
- Shows how many messages were received and how many were rejected
- NO DATA alert when nothing valid arrives for 1 s

## Wiring

| STM32 | To |
|---|---|
| PB8 (SCL), PB9 (SDA) | MPU6050 (0x68) and BME280 (0x76) |
| PB6 | Buzzer |
| PA9 (TX) | ESP32-S3, GPIO44 (RX) on the H3 header |
| PA10 (RX) | ESP32-S3, GPIO43 (TX) on the H3 header |
| 5V | MPU6050, BME280 and buzzer |
| GND | Common GND |

## Message

One line every 50 ms, at 115200 baud:

```
$FLT,time,roll,pitch,heading,altitude,vspeed,temp,pressure,status,alarm*CS
$FLT,80342,3.3,-0.1,359,0.02,0.00,24.53,1023.80,3,0*79
```

`CS` is the XOR of every character between `$` and `*`. The ESP32 rejects the message if the checksum doesn't match.

## Technologies

- STM32F446RE (Nucleo-64), bare-metal C, register level, STM32CubeIDE
- STM32 peripherals: I2C, USART, DMA, SysTick
- ESP32-S3-Touch-LCD-7 (Waveshare), ESP-IDF 5.5, FreeRTOS, LVGL 8

## Structure

```
stm32/
  Src/drivers/    I2C, UART, MPU6050, BME280, buzzer, watchdog
  Src/managers/   sensors, flight, alarms, message
esp32/
  main/main.c             UART task
  main/flight_message.c   checksum and parsing
  main/flight_display.c   screen
```

The `lvgl_port` and `waveshare_rgb_lcd_port` files on the ESP32 come from the Waveshare demo.

## Run the project

- STM32: import the `stm32` folder in STM32CubeIDE, build and flash.
- ESP32: open the `esp32` folder with the ESP-IDF extension for VS Code, build and flash with the switch on UART1, then put it back on UART2.

## Limitations

- The heading only comes from the gyroscope, it drifts over time.
- The altitude comes from the barometer, it changes with the weather.

## Next step

- Second ESP32 with a BME280 on the ground, to correct the altitude when the weather changes
