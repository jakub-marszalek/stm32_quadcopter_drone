# SPDX-License-Identifier: MIT
#
# Copyright (c) 2026 Jakub Marszałek
#
# This software is provided "as is", without warranty of any kind.
# See the LICENSE file for details.

"""Pygame drawing functions for the Primary Flight Dislpay"""


from config import *
import math
import pygame


def create_ai_surface() -> pygame.Surface:
    surf = pygame.Surface((AI_SIZE, AI_SIZE), flags=pygame.SRCALPHA)
    surf.fill(COLOR_RGBA_TRANSP)
    return surf


def create_ai_mask() -> pygame.Surface:
    mask = create_ai_surface()
    pygame.draw.circle(mask, COLOR_RGBA_WHITE, (AI_RADIUS, AI_RADIUS), AI_RADIUS)

    clip = create_ai_surface()
    pygame.draw.rect(clip, (COLOR_RGBA_WHITE), (AI_RADIUS - AI_CLIP_CENTER, 0, AI_CLIP_WIDTH, AI_SIZE))

    mask.blit(clip, (0, 0), special_flags=pygame.BLEND_RGB_MIN) # Clip the circular mask
    return mask


def draw_roll_scale(screen: pygame.Surface) -> None:
    for angle in (10, 20, 30, 45):
        for sign in (-1, 1):
            start = get_ai_polar(AI_RADIUS, sign * angle)
            end = get_ai_polar(AI_RADIUS + AI_ROLL_LINE_LEN, sign * angle)
            pygame.draw.line(screen, AI_COLOR_HORIZON_LINES, start, end, AI_ROLL_LINE_THICK)

    points: list[tuple[float, float]] = []
    for i in range (-45, 46):
        points.append(get_ai_polar(AI_RADIUS, i))

    pygame.draw.lines(screen, AI_COLOR_HORIZON_LINES, False, points, AI_ROLL_LINE_THICK)

    triangle = [
        (AI_CENTER[0], AI_CENTER[1] - AI_RADIUS - AI_ROLL_TRIANGLE_OFFSET),
        (AI_CENTER[0] + AI_ROLL_TRIANGLE_WIDTH // 2, AI_CENTER[1] - AI_RADIUS - AI_ROLL_TRIANGLE_HEIGHT - AI_ROLL_TRIANGLE_OFFSET),
        (AI_CENTER[0] - AI_ROLL_TRIANGLE_WIDTH // 2, AI_CENTER[1] - AI_RADIUS - AI_ROLL_TRIANGLE_HEIGHT - AI_ROLL_TRIANGLE_OFFSET)
    ]

    pygame.draw.polygon(screen, AI_COLOR_CROSSHAIR_Y, triangle, AI_ROLL_LINE_THICK)


def create_roll_pointer() -> pygame.Surface:
    pointer = create_ai_surface()
    triangle = [
        (AI_RADIUS, 0),
        (AI_RADIUS - AI_ROLL_TRIANGLE_WIDTH // 2, AI_ROLL_TRIANGLE_HEIGHT + AI_ROLL_TRIANGLE_OFFSET),
        (AI_RADIUS + AI_ROLL_TRIANGLE_WIDTH // 2, AI_ROLL_TRIANGLE_HEIGHT + AI_ROLL_TRIANGLE_OFFSET)
    ]

    top_l = (AI_RADIUS - AI_ROLL_TRIANGLE_WIDTH // 2 - AI_ROLL_POLY_OFFSET_X, AI_ROLL_TRIANGLE_HEIGHT + AI_ROLL_POLY_OFFSET_Y)
    top_r = (AI_RADIUS + AI_ROLL_TRIANGLE_WIDTH // 2 + AI_ROLL_POLY_OFFSET_X, AI_ROLL_TRIANGLE_HEIGHT + AI_ROLL_POLY_OFFSET_Y)
    bot_r = (top_r[0] + AI_ROLL_POLY_WIDTH // 2, top_r[1] + AI_ROLL_POLY_HEIGHT)
    bot_l = (top_l[0] - AI_ROLL_POLY_WIDTH // 2, top_l[1] + AI_ROLL_POLY_HEIGHT)

    poly: list[tuple[float, float]] = [top_l, top_r, bot_r, bot_l]
    
    pygame.draw.polygon(pointer, AI_COLOR_CROSSHAIR_Y, triangle, AI_ROLL_LINE_THICK)
    pygame.draw.polygon(pointer, AI_COLOR_CROSSHAIR_Y, poly, AI_ROLL_LINE_THICK)
    
    return pointer


def draw_roll_pointer(screen: pygame.Surface, pointer: pygame.Surface, angle: float) -> None:
    rotated = pygame.transform.rotate(pointer, angle)
    screen.blit(rotated, rotated.get_rect(center=AI_CENTER))
    

def get_ai_polar(radius: float, alpha_deg: float) -> tuple[float, float]:
    alpha_rad = math.radians(alpha_deg)
    return (AI_CENTER[0] + radius * math.sin(alpha_rad), AI_CENTER[1] - radius * math.cos(alpha_rad))


def ai_init_horizon(horizon: pygame.Surface, font_scale: pygame.Font) -> None:
    horizon.fill(AI_COLOR_SKY)
    pygame.draw.rect(horizon, AI_COLOR_GROUND, (0, HORIZON_CENTER[1], HORIZON_WIDTH, HORIZON_CENTER[1]))
    
    axis = pygame.Rect(0, 0, HORIZON_WIDTH, HORIZON_LINES_THICK)
    axis.center = HORIZON_CENTER
    
    draw_rect_with_outline(horizon, axis, AI_COLOR_HORIZON_LINES, AI_COLOR_HORIZON_OUT, HORIZON_OUTLINE)
    draw_horizon_lines(horizon, font_scale)


def clear_ai_surfaces(
    ai_surf: pygame.Surface,
    ai_rotated: pygame.Surface
) -> None:
    
    ai_surf.fill(COLOR_RGBA_TRANSP)
    ai_rotated.fill(COLOR_RGBA_TRANSP)


def ai_apply_roll_pitch(
    screen: pygame.Surface,
    horizon: pygame.Surface,
    ai_surf: pygame.Surface,
    ai_mask: pygame.Surface,
    ai_rotated: pygame.Surface,
    roll: float,
    pitch: float        
) -> None:
    
    clear_ai_surfaces(ai_surf=ai_surf, ai_rotated=ai_rotated)

    # Apply the pitch angle
    pitch_offset = int(round(pitch * HORIZON_PX_PER_DEG))
    ai_surf.blit(horizon, horizon.get_rect(center=(AI_RADIUS, AI_RADIUS + pitch_offset)))

    # Rotate by the roll angle
    rotated = pygame.transform.rotate(ai_surf, roll)                    
    ai_rotated.blit(rotated, rotated.get_rect(center=(AI_RADIUS, AI_RADIUS)))
    ai_rotated.blit(ai_mask, (0, 0), special_flags=pygame.BLEND_RGBA_MIN)

    # Update the screen
    screen.blit(ai_rotated, (AI_CENTER[0] - AI_RADIUS, AI_CENTER[1] - AI_RADIUS))


def draw_rect_with_outline(
    screen: pygame.Surface,
    rect: pygame.Rect,
    fill_color: tuple[int, int, int] | tuple[int, int, int, int],
    outline_color: tuple[int, int, int] | tuple[int, int, int, int],
    outline_width: int = 1,
    border_width: int = 0
) -> None:

    if (outline_width > 0):
        pygame.draw.rect(
            screen,
            outline_color,
            rect.inflate(outline_width * 2, outline_width * 2),
            width=outline_width
        )

    pygame.draw.rect(screen, fill_color, rect, width=border_width)


def draw_horizon_lines(horizon: pygame.Surface, font: pygame.Font) -> None:
    for i in range (1, HORIZON_LINES_COUNT):
        line_type  = HORIZON_LINE_NONE
        line_width = 0
        angle  = i * 2.5
        offset = int(round(angle * HORIZON_PX_PER_DEG)) 
    
        if (i % 4 == 0):
            line_type  = HORIZON_LINE_BIG
            line_width = HORIZON_BIG_STEP_LEN
        elif (i % 2 == 0):
            line_type  = HORIZON_LINE_MID
            line_width = HORIZON_MID_STEP_LEN
        elif (i % 1 == 0):
            line_type  = HORIZON_LINE_SML
            line_width = HORIZON_SML_STEP_LEN
    
        x        = HORIZON_CENTER[0]
        y        = HORIZON_CENTER[1] - offset
        y_mirror = HORIZON_CENTER[1] + offset
                
        x_start = x - line_width // 2
        x_end   = x + line_width // 2

        left_num_x   = x_start - int(HORIZON_LEFT_NUM_MUL * HORIZON_NUMBER_OFFSET_X)
        right_num_x  = x_end + HORIZON_NUMBER_OFFSET_X
        num_y        = y - HORIZON_NUMBER_OFFSET_Y
        num_y_mirror = y_mirror - HORIZON_NUMBER_OFFSET_Y
    
        if (line_type != HORIZON_LINE_NONE):
            pygame.draw.line(
                horizon, AI_COLOR_HORIZON_LINES, (x_start, y), (x_end, y), HORIZON_STEP_LINE_THICK)
            pygame.draw.line(
                horizon, AI_COLOR_HORIZON_LINES, (x_start, y_mirror), (x_end, y_mirror), HORIZON_STEP_LINE_THICK)

            if(line_type == HORIZON_LINE_BIG):
                horizon.blit(font.render(str(int(angle)), True, AI_COLOR_HORIZON_LINES), (left_num_x, num_y))
                horizon.blit(font.render(str(int(angle)), True, AI_COLOR_HORIZON_LINES), (right_num_x, num_y))
                horizon.blit(font.render(str(int(angle)), True, AI_COLOR_HORIZON_LINES), (left_num_x, num_y_mirror))
                horizon.blit(font.render(str(int(angle)), True, AI_COLOR_HORIZON_LINES), (right_num_x, num_y_mirror))


def draw_crosshair(screen: pygame.Surface) -> None:
    h_axis = pygame.Rect(0, 0, CROSSHAIR_H_LINE_LEN, CROSSHAIR_LINES_THICK)
    h_axis.center = AI_CENTER
    draw_rect_with_outline(screen, h_axis, AI_COLOR_CROSSHAIR_G, AI_COLOR_CROSSHAIR_OUT)

    v_axis = pygame.Rect(0, 0, CROSSHAIR_LINES_THICK, CROSSHAIR_V_LINE_LEN)
    v_axis.center = AI_CENTER
    draw_rect_with_outline(screen, v_axis, AI_COLOR_CROSSHAIR_G, AI_COLOR_CROSSHAIR_OUT)

    center_dot = pygame.Rect(0, 0, CROSSHAIR_DOT_WIDTH, CROSSHAIR_DOT_HEIGHT)
    center_dot.center = AI_CENTER
    pygame.draw.rect(screen, AI_COLOR_CROSSHAIR_G, center_dot)

    center_square = pygame.Rect(0, 0, CROSSHAIR_SQUARE_SIZE, CROSSHAIR_SQUARE_SIZE)
    center_square.center = AI_CENTER
    draw_rect_with_outline(screen, center_square, AI_COLOR_CROSSHAIR_Y, AI_COLOR_CROSSHAIR_OUT, border_width=2)


def draw_wing(screen: pygame.Surface, origin: tuple[int, int], side: int) -> None:
    x, y = origin

    outer_points = [
        (x, y),
        (x + side * WING_WIDTH, y),
        (x + side * WING_WIDTH, y + WING_DROP),
        (x + side * (WING_WIDTH - WING_THICKNESS), y + WING_DROP),
        (x + side * (WING_WIDTH - WING_THICKNESS), y + WING_THICKNESS),
        (x, y + WING_THICKNESS)
    ]

    pygame.draw.polygon(screen, AI_COLOR_CROSSHAIR_OUT, outer_points)
    pygame.draw.polygon(screen, AI_COLOR_CROSSHAIR_OUT, outer_points, width=WING_OUTLINE + 2)
    pygame.draw.polygon(screen, AI_COLOR_CROSSHAIR_Y, outer_points, width=WING_OUTLINE)

    
def draw_wings(screen: pygame.Surface) -> None:
    draw_wing(screen, (WING_L_X, WINGS_Y),  1)
    draw_wing(screen, (WING_R_X, WINGS_Y), -1)


def draw_top_lines(screen: pygame.Surface) -> None:
    for line in range(1, TOP_LINES):
        x = 0 + line * TOP_LINE_OFFSET
        pygame.draw.line(
            screen,
            TOP_LINE_COLOR,
            (x, TOP_LINE_START_Y),
            (x, TOP_LINE_START_Y + TOP_LINE_LEN),
            TOP_LINE_WIDTH
        )


def draw_angles(
        screen: pygame.Surface,
        fonts: tuple[pygame.font.Font, pygame.font.Font],
        roll: float,
        pitch: float
    ) -> None:
    
    font_header, font_angles = fonts

    screen.blit(font_header.render("ROLL", True, FONT_COLOR_HEADER), (HEADER_ROLL_X, HEADERS_Y))
    screen.blit(font_header.render("PITCH", True, FONT_COLOR_HEADER), (HEADER_PITCH_X, HEADERS_Y))
    screen.blit(font_angles.render(f"{roll:.2f}", True, FONT_COLOR_ANGLES), (ANGLE_ROLL_X, ANGLES_Y))
    screen.blit(font_angles.render(f"{pitch:.2f}", True, FONT_COLOR_ANGLES), (ANGLE_PITCH_X, ANGLES_Y))