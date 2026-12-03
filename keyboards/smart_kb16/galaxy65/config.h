/* Copyright 2022 Epomaker (@Epomaker)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */


#pragma once

#define DYNAMIC_KEYMAP_LAYER_COUNT 8

#define RGB_MATRIX_LED_COUNT 67
#define WS2812_PWM_DRIVER PWMD4
#define WS2812_PWM_CHANNEL 3
#define WS2812_DMA_STREAM STM32_DMA1_STREAM7
#define WS2812_DMA_CHANNEL 7

/*UART Config*/
#define SERIAL_DRIVER SD1
#define SD1_TX_PAL_MODE PAL_MODE_ALTERNATE_PUSHPULL

#define MOUSEKEY_INTERVAL 5

#define WEAR_LEVELING_LOGICAL_SIZE 4096
#define WEAR_LEVELING_BACKING_SIZE (WEAR_LEVELING_LOGICAL_SIZE * 2)

#define INTERRUPT_TRIGGER_0
#define INTERRUPT_TRIGGER_1
#define INTERRUPT_TRIGGER_2
#define INTERRUPT_TRIGGER_3
#define INTERRUPT_TRIGGER_4

#define RGB_MATRIX_FRAMEBUFFER_EFFECTS
#define RGB_MATRIX_KEYPRESSES
#define RGB_MATRIX_DEFAULT_SPD 128 // Sets the default animation speed, if none has been set
#define RGB_MATRIX_MAXIMUM_BRIGHTNESS 165
#define RGB_MATRIX_VAL_STEP 42
#define RGB_MATRIX_SPD_STEP 64

#define Module_Updata

#define DEBOUNCE 6

#define EECONFIG_KB_DATA_SIZE  5
