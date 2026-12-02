# Smart Insole — Hardware and Wiring Guide

## 1. Overview

This document describes the hardware configuration and wiring of the Smart Insole prototype, a DIY plantar pressure measurement system based on ESP32-C3 microcontrollers.

The system uses 16 pressure sensing points per foot, with a separate ESP32-C3 controller and CD74HC4067 analog multiplexer for each foot.

The two controllers communicate using ESP-NOW.

**Note:** This document reconstructs the original prototype wiring from the Arduino firmware, project footage, and assembly notes. Some physical connections have not been independently verified against the original hardware.

**Correction:** The resistor value shown in the original prototype video (50kΩ) is incorrect. The actual configuration uses two 100kΩ resistors connected in series, resulting in a total resistance of 200kΩ per foot.

## 2. Hardware Components

The following components are used in the system.

| Component | Per Foot | Total |
|---|---:|---:|
| ESP32-C3 SuperMini | 1 | 2 |
| CD74HC4067 16-channel analog multiplexer | 1 | 2 |
| Pressure sensing points | 16 | 32 |
| 100kΩ resistors | 2 | 4 |
| MicroSD module | As required | Depends on logging configuration |
| Jumper wires / connecting cables | As required | — |
| Power supply | As required | — |

Two 100kΩ resistors are connected in series for each foot, resulting in an equivalent resistance of 200kΩ.

## 3. ESP32-C3 to CD74HC4067 Wiring

The following GPIO assignments are defined in the Arduino firmware.

| ESP32-C3 Pin | CD74HC4067 Pin | Description |
|---|---|---|
| GPIO 1 | S0 | Multiplexer address bit 0 |
| GPIO 2 | S1 | Multiplexer address bit 1 |
| GPIO 3 | S2 | Multiplexer address bit 2 |
| GPIO 10 | S3 | Multiplexer address bit 3 |
| GPIO 0 | SIG / COM | Analog signal input |
| GND | EN | Multiplexer enable, active LOW |
| 3.3V | VCC | Multiplexer power supply |
| GND | GND | Common ground |

The multiplexer address pins select one of the 16 analog inputs.

The selected input is connected internally to the SIG terminal, allowing the ESP32-C3 to measure all 16 sensing channels through one ADC input.

In the firmware, the multiplexer enable control is disabled (`USE_EN = 0`). The intended hardware configuration is to keep EN connected to GND.

## 4. Pressure Sensor Wiring

Each insole contains 16 pressure sensing points.

| MUX Channel | Sensor Channel |
|---|---|
| C0 | Sensor 1 |
| C1 | Sensor 2 |
| C2 | Sensor 3 |
| C3 | Sensor 4 |
| C4 | Sensor 5 |
| C5 | Sensor 6 |
| C6 | Sensor 7 |
| C7 | Sensor 8 |
| C8 | Sensor 9 |
| C9 | Sensor 10 |
| C10 | Sensor 11 |
| C11 | Sensor 12 |
| C12 | Sensor 13 |
| C13 | Sensor 14 |
| C14 | Sensor 15 |
| C15 | Sensor 16 |

These are logical channel numbers. The physical positions of the sensors on the insole should be checked against the actual sensor layout.

### Analog Measurement Circuit

The original prototype used a nominal 200kΩ pull-up resistance connected between 3.3V and the multiplexer SIG terminal.

The 200kΩ resistance was achieved by connecting two 100kΩ resistors in series.

Equivalent resistance:

`100kΩ + 100kΩ = 200kΩ`

**Reconstructed circuit:**

```text
                 3.3V
                   |
                 100kΩ
                   |
                 100kΩ
                   |
                   +---------- ESP32-C3 GPIO 0 (ADC)
                   |
              MUX SIG / COM
                   |
           Selected MUX channel
                   |
           Pressure sensor (FSR)
                   |
                  GND
```

The pressure sensor common return is assumed to be connected to GND. This connection should be verified against the original hardware.

Under this configuration, the pressure sensor and the 200kΩ pull-up resistance form a voltage divider.

As pressure increases, the resistance of a typical FSR decreases, causing the ADC voltage to decrease.

The approximate relationship is:

`V_ADC = 3.3 × R_FSR / (R_FSR + 200,000)`

where `R_FSR` is the resistance of the selected pressure sensor in ohms.

This relationship assumes the sensor behaves as a resistive element and other loading effects are negligible.

### ADC Reading Behavior

In the original prototype, the raw ADC readings were approximately 4095 when no pressure was applied.

When pressure was applied to a sensor, its ADC reading decreased.

- No pressure: ADC reading close to 4095.
- Increasing pressure: decreasing ADC reading.
- Releasing pressure: ADC reading returns toward its idle value.

Small fluctuations in other sensor channels were occasionally observed during individual sensor pressure tests.

The actual ADC readings may vary depending on the sensor characteristics, reference resistance, ADC configuration, wiring, and sampling timing.

The 200kΩ resistance is the value used in this prototype and is not necessarily the optimal value for every FSR sensor.

### Why Use a Shared Pull-up Resistor?

Placing the pull-up resistor at the multiplexer SIG terminal allows all 16 channels to share one voltage-divider reference resistor.

This reduces the number of fixed resistors required in the prototype.

Each foot therefore uses:

- 16 pressure sensing channels
- 1 analog multiplexer
- 2 series-connected 100kΩ resistors, equivalent to 200kΩ
- 1 ESP32-C3 ADC input

## 5. ESP32-C3 to MicroSD Module Wiring

The Arduino firmware defines the following SPI connections.

| ESP32-C3 Pin | MicroSD Module Pin | Function |
|---|---|---|
| GPIO 4 | SCK | SPI clock |
| GPIO 5 | MISO | SPI data from SD card |
| GPIO 6 | MOSI | SPI data to SD card |
| GPIO 7 | CS | Chip select |
| 3.3V | VCC | Power, if supported by the module |
| GND | GND | Common ground |

The SPI clock is configured to 8MHz.

**Important:** Verify the supply-voltage requirements of your particular MicroSD module before connecting power. Some modules have onboard regulators and level-shifting circuitry, while others are designed for direct 3.3V operation.

## 6. ESP-NOW Communication

Each foot uses a separate ESP32-C3 controller.

The system supports a master/slave communication architecture.

- The left-foot controller can be configured as a slave.
- The right-foot controller can be configured as a master.
- Pressure measurements are transmitted between the controllers using ESP-NOW.
- The firmware configuration determines each controller's role and side.

The provided Arduino source includes `ROLE_SLAVE` and `SIDE_LEFT` configuration options.

Verify the role definitions, peer addresses, and logging configuration before uploading the firmware to each controller.

## 7. Basic Assembly Procedure

1. Connect the ESP32-C3 to the CD74HC4067 using the GPIO assignments in Section 3.
2. Connect the 16 pressure sensor signal lines to multiplexer channels C0–C15.
3. Connect the pressure sensor common return to GND, if using the reconstructed circuit in Section 4.
4. Connect two 100kΩ resistors in series between 3.3V and MUX SIG, resulting in a total resistance of 200kΩ.
5. Connect MUX SIG to ESP32-C3 GPIO 0.
6. Connect the multiplexer power and ground terminals.
7. Connect the MicroSD module where required by the logging configuration.
8. Check all connections with a multimeter before applying power.
9. Upload the appropriate Arduino firmware for each foot.
10. Test each pressure channel individually before installing the electronics into the final assembly.

## 8. Wiring Management Recommendations

For a wearable prototype, mechanical durability and cable routing are important.

- Keep sensor wiring flat and organized along the insole.
- Avoid routing fragile solder joints through areas that bend repeatedly.
- Use flexible wiring where possible.
- Provide strain relief near the controller and sensor connections.
- Insulate exposed conductive connections to prevent shorts.
- Keep the controller and power supply away from pressure-bearing regions whenever practical.
- Test the assembly for intermittent connections during bending and walking.

These are general assembly recommendations rather than a complete record of the original prototype's mechanical construction.

## 9. Important Notes

This is an experimental DIY prototype, not a validated medical or commercial measurement device.

Before reproducing the hardware:

- Confirm the pressure sensor electrical characteristics.
- Verify the sensor return connection and the 200kΩ pull-up circuit.
- Verify the physical sensor-to-channel mapping.
- Check the ESP32-C3 GPIO assignments against the firmware version being used.
- Confirm power supply compatibility and battery safety.
- Calibrate the pressure sensors before interpreting measured values.

The original wiring guide was reconstructed after the prototype was built. Please treat connections explicitly marked as assumed or reconstructed as provisional until verified.

## 10. Project Resources

- **Source code:** https://github.com/Brilliant-Star-ch/Insole-Pressure-Sensor
- **Prototype video:** https://youtu.be/FMhggBEbbYE
