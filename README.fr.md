# STM32-Flight-Monitor

<h3 align="center"><a href="README.md">English</a> · <b>Français</b></h3>

Projet personnel pour apprendre la programmation embarquée sur STM32. Le STM32 lit un MPU6050 et un BME280, calcule l'attitude, l'altitude et la vitesse verticale, déclenche des alarmes avec un buzzer et envoie les données à un écran ESP32-S3.

## Schéma

<p align="center">
  <img src="docs/diagram.png" width="700">
</p>

## Écran

<p align="center">
  <img src="docs/screen.jpg" width="700">
</p>

## Fonctionnalités

### STM32

- Lit le MPU6050 (100 Hz) et le BME280 (10 Hz) en I2C
- Roll et pitch avec l'accéléromètre et le gyroscope (filtre complémentaire), cap avec le gyroscope
- Altitude avec le baromètre, vitesse verticale avec l'accéléromètre corrigé par le baromètre
- Alarmes avec un bip différent pour chacune : inclinaison au-delà de 45°, pitch au-delà de 30°, vitesse verticale sous -2 m/s, température au-dessus de 50 °C ou sous 0 °C, capteur perdu
- Détecte quand un capteur ne répond plus sur le bus I2C, et le redémarre quand il revient
- Watchdog qui redémarre la carte si la boucle principale bloque
- Envoie les données à l'ESP32 à 20 Hz en UART avec DMA, avec un checksum

### ESP32-S3

- Reçoit les messages dans une tâche FreeRTOS et vérifie le checksum
- Écran style cockpit fait avec LVGL : horizon artificiel, bande de cap, altitude, vitesse verticale, température, pression, uptime
- État des capteurs et alarme active en haut de l'écran
- Affiche le nombre de messages reçus et le nombre de messages rejetés
- Alerte NO DATA quand rien de valide n'arrive pendant 1 s

## Câblage

| STM32 | Vers |
|---|---|
| PB8 (SCL), PB9 (SDA) | MPU6050 (0x68) et BME280 (0x76) |
| PB6 | Buzzer |
| PA9 (TX) | ESP32-S3, GPIO44 (RX) sur le connecteur H3 |
| PA10 (RX) | ESP32-S3, GPIO43 (TX) sur le connecteur H3 |
| 5V | MPU6050, BME280 et buzzer |
| GND | GND commun |

## Message

Une ligne toutes les 50 ms, à 115200 bauds :

```
$FLT,time,roll,pitch,heading,altitude,vspeed,temp,pressure,status,alarm*CS
$FLT,80342,3.3,-0.1,359,0.02,0.00,24.53,1023.80,3,0*79
```

`CS` est le XOR de tous les caractères entre `$` et `*`. L'ESP32 rejette le message si le checksum ne correspond pas.

## Technologies

- STM32F446RE (Nucleo-64), C bare-metal, au niveau des registres, STM32CubeIDE
- Périphériques STM32 : I2C, USART, DMA, SysTick
- ESP32-S3-Touch-LCD-7 (Waveshare), ESP-IDF 5.5, FreeRTOS, LVGL 8

## Structure

```
stm32/
  Src/drivers/    I2C, UART, MPU6050, BME280, buzzer, watchdog
  Src/managers/   capteurs, vol, alarmes, message
esp32/
  main/main.c             tâche UART
  main/flight_message.c   checksum et lecture du message
  main/flight_display.c   écran
```

Les fichiers `lvgl_port` et `waveshare_rgb_lcd_port` de l'ESP32 viennent de la démo Waveshare.

## Lancer le projet

- STM32 : importer le dossier `stm32` dans STM32CubeIDE, compiler et flasher.
- ESP32 : ouvrir le dossier `esp32` avec l'extension ESP-IDF de VS Code, compiler et flasher avec l'interrupteur sur UART1, puis le remettre sur UART2.

## Limites

- Le cap vient seulement du gyroscope, il dérive avec le temps.
- L'altitude vient du baromètre, elle change avec la météo.

## Prochaine étape

- Deuxième ESP32 avec un BME280 au sol, pour corriger l'altitude quand la météo change
