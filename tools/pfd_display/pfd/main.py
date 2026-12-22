# SPDX-License-Identifier: MIT
#
# Copyright (c) 2026 Jakub Marszałek
#
# This software is provided "as is", without warranty of any kind.
# See the LICENSE file for details.

"""
Simple desktop telemetry viewer for a quadcopter flight controller.

Configure the SERIAL_PORT to match your device before running.
"""


from config import *
from draw import *
import pygame
import serial
import sys


# Example serial port - replace with your device
SERIAL_PORT = '/dev/cu.usbmodemXXXXX'


def main() -> None:
    # Establish connection with the serial port
    try:
        with serial.Serial(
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
            ) as ser:
            print(f"Connected to the {ser.name} port.")

            # Initialize Pygame
            pygame.init()
            pygame.display.set_caption(DISPLAY_TITLE)
            screen      = pygame.display.set_mode((DISPLAY_WIDTH, DISPLAY_HEIGHT))
            font_header = pygame.font.Font(FONT_TYPE, FONT_HEADER_SIZE)
            font_angles = pygame.font.Font(FONT_TYPE, FONT_ANGLES_SIZE)
            font_scale  = pygame.font.Font(FONT_TYPE, FONT_HOR_LINES_SIZE)
            clock       = pygame.time.Clock()

            # Horizon surface
            horizon = pygame.Surface((HORIZON_WIDTH, HORIZON_HEIGHT), flags=pygame.SRCALPHA)
            ai_init_horizon(horizon, font_scale)

            # Attitude indicator masks
            ai_surface = create_ai_surface()
            ai_rotated = create_ai_surface()
            ai_pointer = create_roll_pointer()
            ai_mask = create_ai_mask()

            # Initialize the serial port reading
            first_line = True
            roll, pitch = 0.00, 0.00
            ser.reset_input_buffer()

            running = True
            while running:

                # Quit event
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False

                # Clear the screen
                screen.fill(DISPLAY_BG_COLOR)

                # Read line form serial port
                raw_line = ser.readline()
                if raw_line:
                    line = raw_line.decode("utf-8").strip()
                    if line:
                        if first_line:
                            first_line = False
                        else:
                            try:
                                angles = line.split(",")
                                [roll, pitch] = float(angles[0]), float(angles[1])
                            except (IndexError, ValueError):
                                pass

                # Display an attitude indicator
                ai_apply_roll_pitch(
                    screen=screen, 
                    horizon=horizon, 
                    ai_surf=ai_surface, 
                    ai_mask=ai_mask, 
                    ai_rotated=ai_rotated, 
                    roll=roll, 
                    pitch=pitch
                )
                draw_crosshair(screen)
                draw_wings(screen)
                draw_top_lines(screen)
                draw_angles(screen, (font_header, font_angles), roll, pitch)
                draw_roll_scale(screen)
                draw_roll_pointer(screen, ai_pointer, roll)

                pygame.display.flip()
                clock.tick(DISPLAY_FRAMERATE)


            pygame.quit()
            sys.exit(0)


    except serial.SerialException:
        print(f"Could not connect to the {SERIAL_PORT} port.")
        sys.exit(1)


if __name__ == "__main__":
    main()