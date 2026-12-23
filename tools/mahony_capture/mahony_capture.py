# SPDX-License-Identifier: MIT
#
# Copyright (c) 2026 Jakub Marszałek
#
# This software is provided "as is", without warranty of any kind.
# See the LICENSE file for details.

"""Capture IMU log data from the serial port (USB CDC) and save it to the CSV file"""


import serial
import sys
import time


# Seiral port parameters
SERIAL_PORT       = '/dev/cu.usbmodem316F354E34351' # <-- Enter the serial port
SERIAL_BAUD       = 115200
SERIAL_BYTE_SIZE  = 8
SERIAL_PARITY     = "N"
SERIAL_STOP_BITS  = 1
SERIAL_R_TIMEOUT  = 0.2
SERIAL_W_TIMEOUT  = 0.2
SERIAL_XONXOFF    = False
SERIAL_RTSCTS     = False
SERIAL_DSRDTR     = False
SERIAL_IB_TIMEOUT = None
SERIAL_EXCLUSIVE  = True

# Data capture parameters
CSV_FILENAME   = "example_session.csv" # <-- Enter the target file name
CAPTURE_TIME_S = 15.0                  # <-- Enter the capture time [s]

CSV_TARGET_DIR = "../mahony_tuning/"
CSV_FILE       = f"{CSV_TARGET_DIR}{CSV_FILENAME}"


def main() -> None:
    # Establish connection with the serial port
    try:
        with (
            serial.Serial(
                port=SERIAL_PORT,
                baudrate=SERIAL_BAUD,
                bytesize=SERIAL_BYTE_SIZE,
                parity=SERIAL_PARITY,
                stopbits=SERIAL_STOP_BITS,
                timeout=SERIAL_R_TIMEOUT,
                xonxoff=SERIAL_XONXOFF,
                rtscts=SERIAL_RTSCTS,
                write_timeout=SERIAL_W_TIMEOUT,
                dsrdtr=SERIAL_DSRDTR,
                inter_byte_timeout=SERIAL_IB_TIMEOUT,
                exclusive=SERIAL_EXCLUSIVE
            ) as ser,
                open(CSV_FILE, "w", encoding="utf-8") as csv_f 
            ):
                
            csv_f.write("dt,gx,gy,gz,ax,ay,az,roll,pitch\n")
            start_time = time.monotonic()
            first_line = True

            # Read data from serial port and stream it to the file
            while (time.monotonic() - start_time < CAPTURE_TIME_S):
                raw_line = ser.readline()

                if raw_line:
                    line = raw_line.decode("utf-8", errors="replace").strip()

                    if not line:
                        continue

                    # Skip the first line
                    if (first_line):
                        first_line = False
                        continue

                    csv_f.write(line + "\n")

            print("Data captured successfully.")
            sys.exit(0)

    except serial.SerialException:
        print(f"Could not connect to the {SERIAL_PORT} port.")
        sys.exit(1)
        

if __name__ == "__main__":
    main()