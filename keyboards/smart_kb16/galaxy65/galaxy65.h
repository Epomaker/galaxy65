#pragma once

#include "quantum.h"

#define RENUM_PIN   A8
#define EN_BACKLIT  B7
#define SYS_SW      B6
#define PLUG_IN     B9
#define PIN_BLE     C15
#define PIN_2P4G    C14
#define OSC_IN      D0          //晶振输入引脚
#define OSC_OUT     D1          //晶振输出引脚



enum custom_keycodes {
#ifdef VIA_ENABLE
//    KC_USB = QK_USER,
    KC_24G = QK_KB_0,
#else
    KC_24G = SAFE_RANGE,
#endif
    KC_BLE1,
    KC_BLE2,
    KC_BLE3,
    WIN_LOCK,
    KC_RESET,
    KC_BAT,
    KC_Mctl,
    KC_Lpad,
    KC_Lopt,
    KC_Lcmd,
    KC_Rcmd,
    LYR_TOG,
};

enum kb_mode_t get_kb_mode(void);
bool get_plug_mode(void) ;
void communicate_mode_toggle(void);
void wireless_connected_or_disconnected_operate(void);
void mode_indicator_light_init(void);
void slow_switch_fast(void);
void ble_send_battery(void);
void set_row_and_col_when_sleep(void);
void key_debounce(void);
void First_Level_Sleep(void);
void Second_Level_Sleep(void);
void usb_suspend_power_down(void);
void sleep_mode(void);
void mcu_reset_init(void);
void key_pressd_update_heartbeat_time(void);
void toggle_layer(void);
void key_nkro_toggle(void);
void avoid_hold_key_when_usb_wakeup(void);
