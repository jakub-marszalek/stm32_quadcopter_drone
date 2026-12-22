# Additional Tools

A set of helper tools created while developing the quadcopter flight controller software. At this stage of the project,
tools are mainly focused on Mahony filter tuning for proper attitude estimation and data visualization. The current list 
of tools:

| Tool                              | Purpose                                                                                     |
|-----------------------------------|---------------------------------------------------------------------------------------------|
| [Quadcopter PFD](#quadcopter-pfd) | Visialize the quadcopter attitude in real-time                                              |
| [Mahony capture](#mahony-capture) | Capture the IMU data logs from the serial port and save them to the CSV file                |
| [Mahony tuning](#mahony-tuning)   | Replicate the Mahony filter with given parameters and compare simulation data with MCU logs |

**Note:** All the tools (except tuning) require data logging over USB CDC to communicate with the serial port. In the 
final build this feature might be disabled, so make sure to enable it if needed.

## Enabling a USB CDC

Open the project `.ioc` file in STM32CubeMX, then go to: **Connectivity -> USB_OTG_FS -> Mode -> Device_Only**. Copy the
settings from the screenshot below:

<table align="center">
    <tr>
        <td align="center" valign="top" width="50%">
            <img src="../docs/cubemx/usb_otg.png" alt="STM32CubeMX USB OTG configuration">
        </td>
    </tr>
</table>

After setting all the USB parameters, click the **GENERATE CODE** button to apply changes to the code. You do not have 
to configure the clock. It is already configured to match the USB requirements.

**Note:** Make sure that floating-point formatting is enabled in [`CMakeLists.txt`](../quadcopter_firmware/CMakeLists.txt) 
while USB logging is active.

```
# Enable float printf (disabled by default) - Uncomment while using USB logging
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -Wl,-u,_printf_float)
```

### Using a USB CDC

Logging functions are already integrated into the firmware flow and controlled by the `LOG_USB_MODE` parameter in 
[`log_usb.h`](../quadcopter_firmware/Core/Inc/log_usb.h). To change logging mode, set the `LOG_USB_MODE` parameter to one of the listed values:

| Mode                    | Meaning                                             |
|-------------------------|-----------------------------------------------------|
| `LOG_USB_MODE_DISABLED` | Disabled (default for the final build)              |
| `LOG_USB_MODE_MAHONY`   | IMU data with Euler angles for Mahony filter tuning |
| `LOG_USB_MODE_PFD`      | Euler angles telemetry for attitude visualization   |

**Note:** Remember to recompile the firmware and flash it to the flight controller after changing this parameter.

Connect the flight controller via USB and select the corresponding serial port in the tool parameters.

## Quadcopter PFD

A lightweight tool that visualizes drone attitude in real-time, inspired by Primary Flight Displays used in aviation.
Captures the Euler angles (roll and pitch), which represent the current attitude, over a serial port and renders it by
rotating and shifting the horizon.

**Requirements:**
- Python
- PySerial library (https://www.pyserial.com/)
- Pygame-ce library (https://pyga.me/)
- `LOG_USB_MODE_PFD` mode enabled

### Using a tool

Create and activate a virtual environment inside the [`pfd/`](pfd_display/pfd) directory:

```bash
python -m venv .venv
source .venv/bin/activate

# On Windows: .venv\Scripts\activate
```

Install required libraries:

```bash
python -m pip install pyserial
python -m pip install pygame-ce
```

Configure the `SERIAL_PORT` constant to match your device before running:

```python
# Example serial port - replace with your device
SERIAL_PORT = '/dev/cu.usbmodem316F354E34351'
```

Once configured, run the script from the [`pfd/`](pfd_display/pfd) directory:

```bash
python main.py
```

When running, the tool should look like the example below, displaying the current attitude:

<table align="center">
    <tr>
        <td align="center" valign="top" width="50%">
            <img src="../docs/tools/pfd_example.png" alt="Primary Flight Display example" width="2530">
        </td>
    </tr>
</table>

**Note:** More features are planned for later stages of the project.

## Mahony capture

A Python script that captures readings from the IMU and the Euler angles as a reference data for filter tuning. Data is 
read from the serial port and saved to a CSV file in the [`mahony_tuning/`](mahony_tuning) directory.

**Requirements:**
- Python
- PySerial library (https://www.pyserial.com/)
- `LOG_USB_MODE_MAHONY` mode enabled

### Using a tool

Create and activate a virtual environment inside the [`mahony_capture`](mahony_capture) directory:

```bash
python -m venv .venv
source .venv/bin/activate

# On Windows: .venv\Scripts\activate
```

Install the PySerial library:

```bash
python -m pip install pyserial
```

Before running [`mahony_capture.py`](mahony_capture/mahony_capture.py), edit the configuration constants at the top of 
the file:

| Constant         | Meaning                                                                                                 |
|------------------|---------------------------------------------------------------------------------------------------------|
| `SERIAL_PORT`    | Serial device path (e.g. `/dev/cu.usbmodem...` on MacOS, `/dev/tty...` on Linux or `COM...` on Windows) |
| `CSV_FILENAME`   | Target CSV file name                                                                                    |
| `CAPTURE_TIME_S` | The recording time in seconds                                                                           |

When configured, run the script from the [`mahony_capture`](mahony_capture) directory:

```bash
python mahony_capture.py
```

## Mahony tuning

A MATLAB script that replicates the Mahony filter algorithm using configurable parameters. It loads IMU data from a CSV 
file produced by [Mahony capture](#mahony-capture) and estimates the attitude. Euler angles logged by the MCU are used
as a reference to compare the attitude plots.

**Requirements:**
- MATLAB

### Using a tool

Set the filter P and I gain parameters to `0.00f` in [`mahony.c`](../quadcopter_firmware/Core/Src/mahony.c) - this 
disables an attitude correction so you can see how the gains affect attitude estimation. Then recompile and flash firmware 
into the device.

```c
/* Parameter tuning */
#define MAHONY_KP (0.00f)
#define MAHONY_KI (0.00f)
```

Then connect the flight controller via USB and generate the data CSV file with the [Mahony capture](#mahony-capture).

Open the [`mahony_tuning.m`](mahony_tuning/mahony_tuning.m) file in MATLAB and configure the simulation parameters at 
the top of the file:

| Constant   | Meaning                                                                      |
|------------|------------------------------------------------------------------------------|
| `CSV_FILE` | Name of the IMU data CSV file generated by [Mahony capture](#mahony-capture) |
| `Kp`       | Proportional part gain - P                                                   |
| `Ki`       | Integral part gain - I                                                       |

Then click the **Run** button to run the simulation. The resulting plots should look like the example below:

<table align="center">
    <tr>
        <td align="center" valign="top" width="50%">
            <img src="../docs/tools/roll_example_plots.png" alt="Mahony tuning tool roll plots" width="2408">
        </td>
        <td align="center" valign="top" width="50%">
            <img src="../docs/tools/pitch_example_plots.png" alt="Mahony tuning tool pitch plots" width="2430">
        </td>
    </tr>
</table>

When the same `Kp` and `Ki` gains are used in both the script and the firmware, the simulated (`SIM`) and logged 
(`MCU log`) plots should closely overlap, with minor differences coming from floating-point formatting in the log 
functions.

At this stage of the project, motor vibrations are not present in the logs, so there is no big difference between the 
simulation and the actual MCU logs. However, the tool is ready for the filter tuning in future once the motor vibrations 
are present.

**Note:** Once you finish tuning, remember to set the tuned gains back in
[`mahony.c`](../quadcopter_firmware/Core/Src/mahony.c), recompile, and flash the firmware to the device.