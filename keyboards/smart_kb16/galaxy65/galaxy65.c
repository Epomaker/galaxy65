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
#include "quantum.h"
#include "uart.h"
#include "smart_ble.h"
#include "keyboard.h"
#include "analog.h"
#include "print.h"
#include "usb_main.h"
#include "usb_util.h"
#include "usb_driver.h"
#include "rtc.h"
#include "adc.h"
#include "battery.h"
#include "galaxy65.h"

extern matrix_row_t raw_matrix[MATRIX_ROWS]; // raw values
extern bool   peek_matrix(uint8_t row_index, uint8_t col_index, bool read_raw); //这个函数可以检测按键是否一直处于被按下
/*loop_10Hz函数的定义*/
#define LOOP_10HZ_PERIOD    100
deferred_token loop10hz_token  = INVALID_DEFERRED_TOKEN;
uint32_t loop_10Hz(uint32_t trigger_time, void *cb_arg);

extern enum kb_mode_t kb_mode;
enum kb_mode_t        new_kb_mode;
/***********************外部变量和一些枚举变量***************************/
extern bool           wireless_connected; /*连接标志位*/
extern bool           suspend;            /*2.4G休眠标志位*/
extern bool           first_sleep_flag;   /*进入一级休眠标志位*/
extern bool           interrupt_source_flag;
extern bool           rgb_matrix_off_flag; /*关闭矩阵灯标志位*/
extern bool           keyboard_no_idle_flag;      /*按键休眠不分连接以解决切模式异常*/
extern bool           rtc_interrupt_source_flag;          /*中断标志位*/
extern uint8_t        packet_send_time;        /*发送心跳包次数*/
extern uint32_t       last_wireless_mode; /*用来记忆之前的无线模式*/
extern uint32_t       wireless_no_operation_time; /*无线模式无操作计时*/
extern uint32_t       first_sleep_time;  /*发送心跳包计时*/
extern uint32_t       keyboard_idle_time;   /*按键空闲计时*/
/****************变量定义************************/
uint8_t blink_period = 5 ;
uint8_t blink_count  = 0;
uint8_t blink_led_period = 5;
uint8_t blink_led_count  = 0;
uint8_t blink_reset_count  = 0;
uint8_t blink_reset_period = 5;
uint8_t blink_ctrl_period = 5;
uint8_t blink_ctrl_count  = 0;
/***********************模式指示灯***************************/
#define LONG_PRESS_TIME 3000 //3000ms
bool     wireless_connect_flag = false; //无线连接标志位
bool     long_press_ble_flag   = false; //长按蓝牙通道标志位
bool     long_press_24G_flag   = false; //长按2.4G通道标志位
uint32_t long_press_ble_time;           //蓝牙通道键按下计时变量
uint32_t long_press_24G_time;           // 2.4G通道键按下计时变量
uint32_t usb_rgb_light_time;
uint32_t ble_rgb_light_time;
uint32_t prf_rgb_light_time;
uint32_t blink_wireless_time;           //正常闪烁计时
uint32_t higher_blink_wireless_time;    //快闪计时
/***********************自定义功能键的变量***************************/
/*复位*/
uint32_t long_press_reset_time; //按下复位键开始计时变量
uint8_t  blink_reset_time;
uint8_t  mcu_reset_flag;
bool     reset_flag        = false; //恢复出厂标志位
bool     higher_blink_flag = false;
/*锁win*/
bool win_lock_flag = false;
/*切层*/
uint8_t blink_ctrl_time;
/***********************电量检测***************************/
extern enum batt_charge_status_t batt_charge_status;
extern bool                      battery_first_test_flag;   /*一旦重新上电就会重新检测一次adc的标志位*/
extern bool                      ble_connect_flag;          /*蓝牙连接标志位*/
extern bool                      battery_level_report_flag; /*电池待更新标志*/
extern uint8_t                   battery_level;             /*电池电量百分比*/
extern uint8_t                   temp;                      /*电量百分比*/
extern uint8_t                   last_temp;                 /*记忆上次电量百分比*/
bool                             battery_consult_flag = false;         //电池电量检测标志位
/***********************休眠***************************/
#define RGB_MATRIX_WIRELESS_TIME 120000
/*2.4G跟随休眠*/
bool     sleep_24G_flag   = false;   // 2.4G进入休眠标志位
/*无线模式超时休眠*/
bool     wakeup_first_sleep_flag = false;
uint32_t wakeup_first_sleep_time;
/*有线休眠*/
bool     usb_wakeup_send_code_flag;
uint8_t  usb_suspend_flag = 2; // usb检测到suspend标志位;0：ACTIVE和在USB模式下;1:SUSPEND和在USB模式下;2:不在0,1的情况；
uint8_t  release_count    = 0; // usb休眠唤醒添加释放包，防止hold键
uint32_t wakeup_count;
uint32_t usb_suspend_time; // usb检测到suspend计时
/*休眠关灯标志位*/
bool     enable_rgb_pin_flag  = false;
uint8_t  rgb_matrix_off_state;

/*插入检测  PLUG_IN为高电平USB插入;PLUG_IN为低电平USB没插1*/
bool get_plug_mode(void) {
    if (gpio_read_pin(PLUG_IN)) {
        return true;
    } else {
        return false;
    }
}

/*模式切换，带强转功能*/
enum kb_mode_t get_kb_mode(void) {
    enum kb_mode_t new_buff;
     if (!gpio_read_pin(PIN_BLE)) {
        new_buff = KB_MODE_BLE;
    } else if (!gpio_read_pin(PIN_2P4G)) {
        new_buff = KB_MODE_24G;
    } else{
        new_buff = KB_MODE_USB;
    }
    return new_buff;
}

/*模式切换*/
void communicate_mode_toggle(void) {
    new_kb_mode = get_kb_mode();
    if (kb_mode != new_kb_mode) // ONLY DO IT ONCE WHEN MODE SWITCHED
    {
        kb_mode = new_kb_mode;
        if (higher_blink_flag == false) {
            if (kb_mode == KB_MODE_BLE) {
                if (last_wireless_mode > 3) {
                    last_wireless_mode = last_wireless_mode & 0x03;
                }
                /*开启蓝牙通道*/
                WIRELESS_START(last_wireless_mode);
                blink_wireless_time = timer_read32();
                /*发送心跳包变量*/
                first_sleep_time = timer_read32();
                packet_send_time = 0;
            } else if (kb_mode == KB_MODE_24G) {
                WIRELESS_START(4);
                blink_wireless_time = timer_read32(); //慢闪超时计时
                /*发送心跳包变量*/
                first_sleep_time = timer_read32();
                packet_send_time = 0;
            } else if (kb_mode == KB_MODE_USB) {
                WIRELESS_STOP();
                usb_rgb_light_time = timer_read32();
            }
            wireless_no_operation_time = timer_read32(); //无线模式无操作计时
            blink_count        = 0;
            blink_period       = 5;
        } else {
            if (kb_mode != KB_MODE_USB) {
                if (kb_mode == KB_MODE_BLE) {
					if (last_wireless_mode > 3) {
                    	last_wireless_mode = last_wireless_mode & 0x03;
                	}
                    WIRELESS_PAIR(last_wireless_mode);
                } else {
                    WIRELESS_PAIR(4);
                }
                wireless_no_operation_time         = timer_read32(); //无线模式无操作计时
                higher_blink_wireless_time = timer_read32();
                /*发送心跳包变量*/
                first_sleep_time = timer_read32();
                packet_send_time = 0;
                blink_count      = 0;
                blink_period     = 2;
            } else {
                WIRELESS_STOP();
                usb_rgb_light_time = timer_read32();
            }
            higher_blink_flag = false;
            variable_data.eeconfig_higher_blink_flag = higher_blink_flag;
            eeconfig_update_kb_datablock(&variable_data);
        }
    }
}

/*无线模式断开或连上要改变的一些变量*/
void wireless_connected_or_disconnected_operate(void) {
    /*无线断连*/
    if (!wireless_connected) {
        if (wireless_connect_flag == true) {
            blink_wireless_time   = timer_read32();
            wireless_connect_flag = false;
            ble_connect_flag      = false;
        }
    }
    /*无线连接上操作*/
    if (wireless_connected) {
        if (wireless_connect_flag == false) {
            wireless_no_operation_time = timer_read32();
            blink_period               = 5;
            //发送心跳包变量
            first_sleep_time      = timer_read32();
            packet_send_time      = 0;
            wireless_connect_flag = true;
        }
    }
}
/*模式指示灯*/
void mode_indicator_light_init(void) {
    if (kb_mode == KB_MODE_USB) {
        if (timer_elapsed32(usb_rgb_light_time) < 2000) {
            rgb_matrix_off_state |= 0x01 << 4;
            rgb_matrix_set_color(24, 165, 165, 165);
        }else {
            rgb_matrix_off_state &= ~(0x01 << 4);
        }
    }
    if (kb_mode == KB_MODE_BLE && !wireless_connected) {
        rgb_matrix_off_state |= 0x01 << 4;
        ble_rgb_light_time = timer_read32();
        switch (last_wireless_mode) {
            case 1:
                if (blink_count > blink_period)
                    rgb_matrix_set_color(28, 165, 0, 0);
                else
                    rgb_matrix_set_color(28, 0, 0, 0);
                break;
            case 2:
                if (blink_count > blink_period)
                    rgb_matrix_set_color(27, 0, 0, 165);
                else
                    rgb_matrix_set_color(27, 0, 0, 0);
                break;
            case 3:
                if (blink_count > blink_period)
                    rgb_matrix_set_color(26, 165, 165, 0);
                else
                    rgb_matrix_set_color(26, 0, 0, 0);
                break;
            default:
                break;
        }
    } else if (kb_mode == KB_MODE_BLE && wireless_connected) {
        if (timer_elapsed32(ble_rgb_light_time) < 2000) {
            rgb_matrix_off_state |= 0x01 << 4;
            switch (last_wireless_mode) {
                case 1:
                    rgb_matrix_set_color(28, 165, 0, 0);
                    break;
                case 2:
                    rgb_matrix_set_color(27, 0, 0, 165);
                    break;
                case 3:
                    rgb_matrix_set_color(26, 165, 165, 0);
                    break;
                default:
                    break;
            }
        }else {
            rgb_matrix_off_state &= ~(0x01 << 4);
        }
    } else if (kb_mode == KB_MODE_24G && !wireless_connected) {
        rgb_matrix_off_state |= 0x01 << 4;
        prf_rgb_light_time = timer_read32();
        if (blink_count > blink_period)
            rgb_matrix_set_color(25, 0, 165, 0);
        else
            rgb_matrix_set_color(25, 0, 0, 0);
    } else if (kb_mode == KB_MODE_24G && wireless_connected) {
        if (timer_elapsed32(prf_rgb_light_time) < 2000) {
            rgb_matrix_off_state |= 0x01 << 4;
            rgb_matrix_set_color(25, 0, 165, 0);
        }else {
            rgb_matrix_off_state &= ~(0x01 << 4);
        }
        if (sleep_24G_flag == true) {
            tap_code(KC_F24);
            sleep_24G_flag = false;
        }
    }else {
        rgb_matrix_off_state &= ~(0x01 << 4);
    }
}

/*慢闪变快闪*/
void slow_switch_fast(void) {
    if (timer_elapsed32(long_press_ble_time) > LONG_PRESS_TIME) {
        if (long_press_ble_flag == true) {
            WIRELESS_PAIR(last_wireless_mode);
            higher_blink_wireless_time = timer_read32();
            blink_period               = 2;
            blink_count                = 0;
            long_press_ble_flag        = false;
        }
    }
    if (timer_elapsed32(long_press_24G_time) > LONG_PRESS_TIME) {
        if (long_press_24G_flag == true) {
            WIRELESS_PAIR(4);
            higher_blink_wireless_time = timer_read32();
            blink_period               = 2;
            blink_count                = 0;
            long_press_24G_flag        = false;
        }
    }
}

void ble_send_battery(void) {
    /*没有按键被按下超过一秒钟，keyboard_idle_flag这个标志位才会是 fasle*/
    if (timer_elapsed32(keyboard_idle_time) >= 1000) {
        keyboard_no_idle_flag = false;
    }
    if (kb_mode == KB_MODE_BLE && wireless_connected) {
        /*蓝牙断连后，又重新连上*/
        if (ble_connect_flag == false) {
            battery_level_report_flag = true;
            ble_connect_flag          = true;
        }
        if ((battery_level_report_flag == true) && (keyboard_no_idle_flag == false)) {
            sc_ble_battary(temp);
            battery_level_report_flag = false;
        }
    }
}

/*休眠时需要设置键盘的row和col脚*/
void set_row_and_col_when_sleep(void) {
#if (DIODE_DIRECTION == ROW2COL)

    pin_t col_pins[] = MATRIX_COL_PINS;

    for (uint8_t x = 0; x < MATRIX_COLS; x++) {
        pin_t pin;
        pin = col_pins[x];
        if (pin != NO_PIN) {
            gpio_set_pin_output(pin);
            gpio_write_pin_low(pin);
        }
    }
    const long unsigned int row_pins[] = MATRIX_ROW_PINS;
    for (uint8_t x = 0; x < MATRIX_ROWS; x++) {
        pin_t pin;
        pin = row_pins[x];
        if (pin != NO_PIN) {
            gpio_set_pin_input_high(pin);
            palEnableLineEvent(pin, PAL_EVENT_MODE_BOTH_EDGES);
        }
    }
#else

    const long unsigned int row_pins[] = MATRIX_ROW_PINS;
    for (uint8_t x = 0; x < MATRIX_ROWS; x++) {
        pin_t pin;
        pin = row_pins[x];
        if (pin != NO_PIN) {
            gpio_set_pin_output(pin);
            gpio_write_pin_low(pin);
        }
    }

    const long unsigned int col_pins[] = MATRIX_COL_PINS;
    for (uint8_t x = 0; x < MATRIX_COLS; x++)
    // for(uint8_t x=0; x<9; x++)
    {
        pin_t pin;
        pin = col_pins[x];
        gpio_set_pin_input_high(pin);
        palEnableLineEvent(pin, PAL_EVENT_MODE_BOTH_EDGES);
    }
#endif
}

/*按键休眠防抖*/
void key_debounce(void) {
    uint8_t                 isr_source[5];
    uint8_t                 i;
    const long unsigned int row_pins[] = MATRIX_ROW_PINS;
    //休眠防抖处理,前提是中断源是按键唤醒
    if (interrupt_source_flag) {
        while (1) {
            wait_ms(3);
            //读10次row口的电平
            for (uint8_t j = 0; j < 10; j++) {
                for (i = 0; i < 5; i++) {
                    isr_source[i] = gpio_read_pin(row_pins[i]);
                    if (!isr_source[i]) break;
                }
                if (i < 5) {
                    break;
                }
            }
            if (i >= 5) {
                set_row_and_col_when_sleep();
                PWR->CR |= (1 << 0) | (1 << 10) | (1 << 11) | (3 << 18);
                PWR->CR |= PWR_CR_CWUF | PWR_CR_CSBF;
                SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
                __WFI();
                SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
            } else {
                break;
            }
        }
    }
    /*关闭0~15号中断线*/
    EXTI->IMR &= ~0xFFFF;
    EXTI->EMR &= ~0xFFFF;
    EXTI->RTSR &= ~0xFFFF;
    EXTI->FTSR &= ~0xFFFF;
    EXTI->PR = 0xFFFF;
    interrupt_source_flag = false;
}

void variable_configuration(void) {
    blink_count          = 0;
    wakeup_count         = 0;
    release_count        = 0;
    blink_led_count      = 0;
    blink_reset_time     = 0;
    enable_rgb_pin_flag  = false;
    long_press_ble_flag  = false;
    long_press_24G_flag  = false;
    battery_consult_flag = false;
    gpio_set_pin_input_high(A6);
    gpio_set_pin_input_high(A7);
}

void First_Level_Sleep(void) {
    gpio_write_pin_low(EN_BACKLIT);
    cancel_deferred_exec(loop10hz_token);
    usb_disconnect();    //Don't enter SLEEP when USB mode
    gpio_write_pin_low(RENUM_PIN);
    gpio_set_pin_input(A11);
    gpio_set_pin_input(A12);
    /*关闭晶振*/
    palSetLineMode(OSC_IN,PAL_MODE_INPUT_ANALOG);
    palSetLineMode(OSC_OUT,PAL_MODE_INPUT_ANALOG);
    /*设置按键唤醒休眠*/
    set_row_and_col_when_sleep();
    gpio_set_pin_input(PLUG_IN);
    palEnableLineEvent(PLUG_IN, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(PIN_BLE);
    palEnableLineEvent(PIN_BLE, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(PIN_2P4G);
    palEnableLineEvent(PIN_2P4G, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(A6);
    palEnableLineEvent(A6, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(A7);
    palEnableLineEvent(A7, PAL_EVENT_MODE_BOTH_EDGES);
    ADC1->CR2 &= ~ADC_CR2_ADON;
    PWR->CR |= (1<<0)|(1<< 10) |(1<< 11)|(3<<18);
    /* Clear Wake-up flag */
    PWR->CR |= PWR_CR_CWUF | PWR_CR_CSBF;
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    /* Request Wait For Interrupt */
    __WFI();
    /* Reset SLEEPDEEP bit of Cortex System Control Register */
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    /*按键唤醒去抖*/
    key_debounce();
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    stm32_clock_init();
    /*矩阵初始化以及矩阵扫描*/
    matrix_init();
    matrix_scan();
    adc_init();
    /*发送心跳包变量*/
    first_sleep_time = timer_read32();
    packet_send_time = 0;
    /*超时会重新休眠的变量*/
    blink_wireless_time = timer_read32();
    higher_blink_wireless_time = timer_read32();
    wireless_no_operation_time = timer_read32();
    /*usb初始化延时*/
    wakeup_first_sleep_flag = true;
    wakeup_first_sleep_time = timer_read32();
    /*一旦进入休眠，会失效的变量*/
    variable_configuration();
    loop10hz_token = defer_exec(LOOP_10HZ_PERIOD, loop_10Hz, NULL);
}

//二级休眠
void Second_Level_Sleep(void) {
    gpio_write_pin_low(EN_BACKLIT);
    cancel_deferred_exec(loop10hz_token);
    kb_mode = 4;
    WIRELESS_STOP();
    wait_ms(10);
    usb_disconnect();    //Don't enter SLEEP when USB mode
    /*关闭晶振*/
    palSetLineMode(OSC_IN,PAL_MODE_INPUT_ANALOG);
    palSetLineMode(OSC_OUT,PAL_MODE_INPUT_ANALOG);
    /*关闭USB的DP、DN*/
    gpio_write_pin_low(RENUM_PIN);
    gpio_set_pin_input(A11);
    gpio_set_pin_input(A12);
    /*设置按键唤醒休眠*/
    set_row_and_col_when_sleep();
    gpio_set_pin_input(PLUG_IN);
    palEnableLineEvent(PLUG_IN, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(PIN_BLE);
    palEnableLineEvent(PIN_BLE, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(PIN_2P4G);
    palEnableLineEvent(PIN_2P4G, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(A6);
    palEnableLineEvent(A6, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(A7);
    palEnableLineEvent(A7, PAL_EVENT_MODE_BOTH_EDGES);
    ADC1->CR2 &= ~ADC_CR2_ADON;
    /* Clear Wake-up flag */
    PWR->CR |= (1<<0)|(1<< 10) |(1<< 11)|(3<<18);
    PWR->CR |= PWR_CR_CWUF | PWR_CR_CSBF;
    /* Set SLEEPDEEP bit of Cortex System Control Register */
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    /* Request Wait For Interrupt */
    __WFI();
    /* Reset SLEEPDEEP bit of Cortex System Control Register */
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    /*按键唤醒消抖*/
    key_debounce();
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    stm32_clock_init();
    init_usb_driver(&USB_DRIVER); //Should not enter SLEEP when USB mode
    matrix_init();
    adc_init();
    gpio_write_pin_high(RENUM_PIN);
    /*发送心跳包变量*/
    first_sleep_time = timer_read32();
    packet_send_time = 0;
    /*超时会重新休眠的变量*/
    blink_wireless_time = timer_read32();
    higher_blink_wireless_time = timer_read32();
    wireless_no_operation_time = timer_read32();
    /*一旦进入休眠，会失效的变量*/
    variable_configuration();
    loop10hz_token = defer_exec(LOOP_10HZ_PERIOD, loop_10Hz, NULL);
}

//有线休眠
void usb_suspend_power_down(void) {
    gpio_write_pin_low(EN_BACKLIT);
    cancel_deferred_exec(loop10hz_token);
    //晶振
    palSetLineMode(OSC_IN, PAL_MODE_INPUT_ANALOG);
    palSetLineMode(OSC_OUT, PAL_MODE_INPUT_ANALOG);
    /*设置按键唤醒休眠*/
    set_row_and_col_when_sleep();
    /*设置拔插usb唤醒休眠*/
    gpio_set_pin_input(PLUG_IN);
    palEnableLineEvent(PLUG_IN, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(PIN_BLE);
    palEnableLineEvent(PIN_BLE, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(PIN_2P4G);
    palEnableLineEvent(PIN_2P4G, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(A6);
    palEnableLineEvent(A6, PAL_EVENT_MODE_BOTH_EDGES);
    gpio_set_pin_input(A7);
    palEnableLineEvent(A7, PAL_EVENT_MODE_BOTH_EDGES);
    _pal_lld_enablepadevent(0, 18, PAL_EVENT_MODE_BOTH_EDGES);
    ADC1->CR2 &= ~ADC_CR2_ADON;
    PWR->CR |= (1 << 0) | (1 << 10) | (1 << 11) | (3 << 18);
    PWR->CR |= PWR_CR_CWUF | PWR_CR_CSBF;
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    __WFI();
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    key_debounce();
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
    /*关闭18号线中断*/
    EXTI->IMR &= ~(1 << 18);
    EXTI->EMR &= ~(1 << 18);
    EXTI->RTSR &= ~(1 << 18);
    EXTI->FTSR &= ~(1 << 18);
    EXTI->PR = (1 << 18);
    stm32_clock_init();
    clear_keyboard();
    send_keyboard_report();
    usbWakeupHost(&USB_DRIVER); //解决休眠无法唤醒的问题
    restart_usb_driver(&USB_DRIVER);
    init_usb_driver(&USB_DRIVER); // Should not enter SLEEP when USB mode
    matrix_init();
    adc_init();
    gpio_write_pin_high(RENUM_PIN);
    release_count    = 2;
    usb_suspend_flag = 2;
    wakeup_count     = 0;
    /*一旦进入休眠，之前的恢复出厂将会失效*/
    variable_configuration();
    loop10hz_token   = defer_exec(LOOP_10HZ_PERIOD, loop_10Hz, NULL);
}

void sleep_mode(void) {
    if((rgb_matrix_off_flag && rgb_matrix_off_state == 0)){
        if (enable_rgb_pin_flag) {
            gpio_write_pin_low(EN_BACKLIT);
            enable_rgb_pin_flag = !enable_rgb_pin_flag;
        }
    }else {
        if(!enable_rgb_pin_flag){
            gpio_write_pin_high(EN_BACKLIT);
            enable_rgb_pin_flag = !enable_rgb_pin_flag;
        }
    }
    //未连接是灯闪烁:快闪60，慢闪20
    if (kb_mode != KB_MODE_USB) {
        if (timer_elapsed32(blink_wireless_time) > 20000) {
            if ((blink_period == 5) && !wireless_connect_flag) {
                Second_Level_Sleep();
            }
        }
        if (timer_elapsed32(higher_blink_wireless_time) > 60000) {
            if ((blink_period == 2) && !wireless_connect_flag) {
                Second_Level_Sleep();
            }
        }
    }
    /*有线跟随休眠*/
    if (USB_DRIVER.state == USB_SUSPENDED && kb_mode == KB_MODE_USB) {
        if (usb_suspend_flag == 0) // USB之前时ACTIVE的状态
        {
            usb_suspend_time = timer_read32();
            usb_suspend_flag = 1; // USB之前是ACTIVE,现在是SUSPENED
        }
    } else if (USB_DRIVER.state == USB_ACTIVE && kb_mode == KB_MODE_USB) {
        usb_suspend_flag = 0; // USB是ACTIVE的状态
    } else {
        usb_suspend_flag = 2;
    }
    if (timer_elapsed32(usb_suspend_time) > 500) {
        if (get_plug_mode() && kb_mode == KB_MODE_USB) {
            if (usb_suspend_flag == 1) {
                usb_suspend_power_down();
                usb_wakeup_send_code_flag = true;
            }
        }
    }
    /*2.4G跟随休眠*/
    if (suspend) {
        Second_Level_Sleep();
        sleep_24G_flag = true;
        suspend = !suspend;
    }
    /*无线连接上了无操作超时*/
    if (wireless_connected) {
        if (timer_elapsed32(wireless_no_operation_time) > RGB_MATRIX_WIRELESS_TIME) {
            config_time_alarm();
            First_Level_Sleep();
            ble_connect_flag = false;
            exti_stop_config();
            //如果唤醒源不是按键唤醒，才进去下面
            if (rtc_interrupt_source_flag) {
                rtc_interrupt_source_flag = false;
                wakeup_first_sleep_flag   = false;
                Second_Level_Sleep();
            } else {
                first_sleep_flag = true;
                gpio_write_pin_high(RENUM_PIN);
            }
        }
    }

    /*一级休眠唤醒0.1s后再初始化usb_driver,初始化过程中有延时，防止吞键*/
    if (timer_elapsed32(wakeup_first_sleep_time) > 100) {
        if (wakeup_first_sleep_flag == true) {
            init_usb_driver(&USB_DRIVER);
            wakeup_first_sleep_flag = false;
        }
    }
    /*低电量软关机*/
    if (temp == 0 && batt_charge_status == batt_no_charge) {
        Second_Level_Sleep();
    }
}

/*恢复出厂设置*/
void mcu_reset_init(void) {
    if (timer_elapsed32(long_press_reset_time) > LONG_PRESS_TIME) {
        if (reset_flag == true) {
            blink_reset_time  = 3;
            blink_reset_count = 0;
            reset_flag        = false;
            mcu_reset_flag    = 1;
        }
        if (blink_reset_time == 0) {
            if (mcu_reset_flag == 1){
                mcu_reset_flag = 2;
            }
            if (mcu_reset_flag == 2) {
                if (blink_period == 2) {
                    higher_blink_flag                        = true;
                    variable_data.eeconfig_higher_blink_flag = higher_blink_flag;
                    eeconfig_update_kb_datablock(&variable_data);
                }
                eeconfig_init();
                mcu_reset();
            }
        }
    }
}

/*按键按下更新心跳时间*/
void key_pressd_update_heartbeat_time(void) {
    if (wireless_connected) {
        /*有按键被按下*/
        if ((raw_matrix[0] != 0) || (raw_matrix[1] != 0) || (raw_matrix[2] != 0) || (raw_matrix[3] != 0) || (raw_matrix[4] != 0)) {
            wireless_no_operation_time = timer_read32();
            packet_send_time           = 0;
        }
        /*给moduel模块发送心跳包*/
        if (timer_elapsed32(first_sleep_time) > 8000 && (packet_send_time < 15)) /*休眠前20s停止发送*/
        {
            first_sleep_time = timer_read32();
            packet_send_time++;
            for (int i = 0; i < 5; i++) {
                uart_write(0x00);
            }
        }
    }
}
//切层函数
void toggle_layer(void) {
    //通过读取layer_pin引脚的电平来确定，键盘是处于windowns层和mac层
    if (gpio_read_pin(SYS_SW)) {
        if (eeconfig_read_default_layer() == 16) {
            set_single_persistent_default_layer(0);
        }else  if (eeconfig_read_default_layer() == 64) {
            set_single_persistent_default_layer(2);
        }
    } else {
        if (eeconfig_read_default_layer() == 1) {
            set_single_persistent_default_layer(4); // mac层
        }else if (eeconfig_read_default_layer() == 4) {
            set_single_persistent_default_layer(6); // mac层
        }
    }
}
/*全键无冲切换*/
void key_nkro_toggle(void) {
    if (variable_data.eeconfig_nkro_flag != keymap_config.nkro) {
        variable_data.eeconfig_nkro_flag = keymap_config.nkro;
        eeconfig_update_kb_datablock(&variable_data);
    }
}

/*防止usb唤醒hold键*/
void avoid_hold_key_when_usb_wakeup(void) {
    if(USB_DRIVER.state == USB_ACTIVE){
        if(usb_wakeup_send_code_flag){
            tap_code16(KC_F24);
            usb_wakeup_send_code_flag = false;
        }
        if(release_count){
            if(wakeup_count == 0){
                if (keymap_config.nkro == 1) {
                    report_nkro_t send_nkro_report;
                    memset(&send_nkro_report, 0, sizeof(report_nkro_t));
                    host_nkro_send(&send_nkro_report);
                } else {
                    report_keyboard_t send_6nkro_report;
                    memset(&send_6nkro_report, 0, sizeof(report_keyboard_t));
                    host_keyboard_send(&send_6nkro_report);
                }
            }
            wakeup_count++;
            if(wakeup_count == 10){
                wakeup_count = 0;
                release_count--;
            }
        }
    }
}

/*复位指示灯*/
void mcu_reset_indicator_light(void){
    if (blink_reset_time != 0) {
        rgb_matrix_off_state |= 0x01 << 5;
        if (blink_reset_count > blink_reset_period) {
            rgb_matrix_set_color_all(80,80,80);
        } else {
            rgb_matrix_set_color_all(0,0,0);
        }
    }else {
        rgb_matrix_off_state &= ~(0x01 << 5);
    }
}


/*休眠关灯*/
void sleep_off_rgb(void){
    if (enable_rgb_pin_flag == false || (batt_charge_status == batt_no_charge && temp == 0) || wakeup_first_sleep_flag) {
        rgb_matrix_set_color_all(RGB_OFF);
    }
}

/*键盘提前初始化*/
void keyboard_pre_init_kb(void) {
    gpio_set_pin_output(RENUM_PIN);
    gpio_write_pin_high(RENUM_PIN);
    gpio_set_pin_input(PLUG_IN);
    gpio_set_pin_input(PIN_BLE);
    gpio_set_pin_input(PIN_2P4G);
    gpio_set_pin_input(SYS_SW);
    gpio_write_pin_low(EN_BACKLIT);
    gpio_set_pin_output(EN_BACKLIT);

}
/*键盘初始化*/
void keyboard_post_init_kb(void) {
    encode_boot();
    AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG_Msk);
    AFIO->MAPR|= AFIO_MAPR_SWJ_CFG_DISABLE;
    adc_init();
    Rtc_Config_Api();
    uart_init(460800);
    wait_ms(450);
    eeconfig_read_kb_datablock(&variable_data);
    last_wireless_mode = variable_data.eeconfig_last_wireless_mode;
    rgb_matrix_off_flag = variable_data.eeconfig_rgb_matrix_off_flag;
    higher_blink_flag = variable_data.eeconfig_higher_blink_flag;
    win_lock_flag = variable_data.eeconfig_win_lock_flag;
    keymap_config.nkro = variable_data.eeconfig_nkro_flag;
    eeconfig_update_keymap(keymap_config.raw);
    loop10hz_token = defer_exec(LOOP_10HZ_PERIOD, loop_10Hz, NULL);
}

uint32_t loop_10Hz(uint32_t trigger_time, void *cb_arg) {
    /*blink_counte为1~10*/
    blink_count = (blink_count+1) % (blink_period*2);
    blink_led_count = (blink_led_count+1) % (blink_led_period*2);
    blink_ctrl_count  = (blink_ctrl_count + 1) % (blink_ctrl_period * 2);
    blink_reset_count = (blink_reset_count + 1) % (blink_reset_period * 2);

    if (blink_reset_count == 0) {
        if (blink_reset_time > 0)   blink_reset_time--;
    }
    if(blink_ctrl_count == 0){
        if(blink_ctrl_time > 0)         blink_ctrl_time--;
    }

    /*从usb休眠中唤醒，防止hold键*/
    avoid_hold_key_when_usb_wakeup();
    /*充电标志位*/
    battery_charge_status();
    /*电池电量检测*/
    battery_level_test();
    /*按键切换模式，会在这里面进行处理*/
    communicate_mode_toggle();
    /*蓝牙发送电池百分比电量*/
    ble_send_battery();
    /*按下按键更新心跳和休眠时间*/
    key_pressd_update_heartbeat_time();
    /*无线连上或是断开要执行的操作*/
    wireless_connected_or_disconnected_operate();
    /*休眠*/
    sleep_mode();
    /*切换操作系统*/
    toggle_layer();
    /*全键无冲切换*/
    key_nkro_toggle();
    /*复位*/
    mcu_reset_init();
    /*长按快闪*/
    slow_switch_fast();

    return LOOP_10HZ_PERIOD;
}

bool rgb_matrix_indicators_advanced_kb(uint8_t led_min, uint8_t led_max) {
    if(rgb_matrix_off_flag || (batt_charge_status == batt_no_charge && temp <= 10)){
        rgb_matrix_set_color_all(0, 0, 0);
    }
    /*电量指示灯*/
    if(batt_charge_status == batt_no_charge && temp <= 10){
        rgb_matrix_off_state |= 0x01;
        if (blink_led_count > blink_led_period)
            rgb_matrix_set_color(62, 165, 0, 0);
        else
            rgb_matrix_set_color(62, 0, 0, 0);
    }else {
        if (battery_consult_flag) {
            rgb_matrix_off_state |= 0x01;
            rgb_matrix_set_color_all(0, 0, 0);
            for (uint8_t i = 0; i < temp  / 10 ; i++) {
                rgb_matrix_set_color(2 + i, 165, 0, 0);
            }
        }else {
            rgb_matrix_off_state &= ~0x01;
        }
    }
    /*指示灯*/
    if (kb_mode == KB_MODE_USB || wireless_connected) {
        if (host_keyboard_led_state().caps_lock){
            rgb_matrix_off_state |= 0x01 << 1;
            rgb_matrix_set_color(30, 165, 165, 165);
        }else {
            rgb_matrix_off_state &= ~(0x01 << 1);
        }
        if (win_lock_flag && (gpio_read_pin(SYS_SW))){
            rgb_matrix_off_state |= 0x01 << 2;
            rgb_matrix_set_color(59, 165, 165, 165);
        }else {
            rgb_matrix_off_state &= ~(0x01 << 2);
        }
    }else {
        rgb_matrix_off_state &= ~(0x03 << 1);
    }
    //模式指示
    if(get_highest_layer(layer_state) == 1 || get_highest_layer(layer_state) ==  3|| get_highest_layer(layer_state) ==  5 || get_highest_layer(layer_state) == 7){
        if(kb_mode == KB_MODE_USB){
            rgb_matrix_off_state |= 0x01 << 3;
            rgb_matrix_set_color(24,165,165,165);
        }else if(kb_mode == KB_MODE_BLE) {
            rgb_matrix_off_state |= 0x01 << 3;
            switch (last_wireless_mode) {
                case 1:
                    rgb_matrix_set_color(28,165,165,165);
                    break;
                case 2:
                    rgb_matrix_set_color(27,165,165,165);
                    break;
                case 3:
                    rgb_matrix_set_color(26,165,165,165);
                    break;
                default:
                    break;
            }
        }else if(kb_mode == KB_MODE_24G)  {
            rgb_matrix_off_state |= 0x01 << 3;
            rgb_matrix_set_color(25,165,165,165);
        }else {
            rgb_matrix_off_state &= ~(0x01 << 3);
        }
    }else {
        rgb_matrix_off_state &= ~(0x01 << 3);
    }
    /*切层指示灯*/
    if(blink_ctrl_time > 0){
        rgb_matrix_off_state |= 0x01 << 6;
        if(blink_ctrl_count > blink_ctrl_period)
            rgb_matrix_set_color(58, 165, 165, 165);
        else
            rgb_matrix_set_color(58, 0, 0, 0);
    }else {
        if(get_highest_layer(layer_state) == 3){
            rgb_matrix_off_state |= 0x01 << 6;
            rgb_matrix_set_color(58, 165, 165, 165);
        }else if(get_highest_layer(layer_state) == 7){
            rgb_matrix_off_state |= 0x01 << 6;
            rgb_matrix_set_color(58, 165, 165, 165);
        }else {
            rgb_matrix_off_state &= ~(0x01 << 6);
        }
    }
    /*模式指示灯*/
    mode_indicator_light_init();
    /*复位指示灯*/
    mcu_reset_indicator_light();
    /*休眠关灯*/
    sleep_off_rgb();
    rgb_matrix_set_color(0, 0, 0, 0);
    return false;
}

bool process_record_kb(uint16_t keycode, keyrecord_t* record) {

    /*蓝牙长按快闪，短按慢闪*/
    if (kb_mode == KB_MODE_BLE) {
        if ((keycode >= KC_BLE1 && keycode <= KC_BLE3)) {
            if (last_wireless_mode != keycode - KC_24G) {
                if (record->event.pressed) {
                    WIRELESS_START(keycode - KC_24G);
                    blink_wireless_time = timer_read32();
                    long_press_ble_time = timer_read32();
                    long_press_ble_flag = true;
                    blink_period = 5;
                    blink_count  = 0;
                }
            } else {
                if (record->event.pressed) {
                    long_press_ble_time = timer_read32();
                    long_press_ble_flag = true;
                } else {
                    if (timer_elapsed32(long_press_ble_time) < LONG_PRESS_TIME) {
                        long_press_ble_flag = false;
                    }
                }
            }
            return false;
        }
    }
    /*2.4G长按快闪,短按慢闪*/
    if (kb_mode == KB_MODE_24G) {
        if (keycode == KC_24G) {
            if (record->event.pressed) {
                long_press_24G_flag = true;
                long_press_24G_time = timer_read32();
            } else {
                if (timer_elapsed32(long_press_24G_time) < LONG_PRESS_TIME) {
                    long_press_24G_flag = false;
                }
            }
            return false;
        }
    }

    /*切层*/
    if(keycode == LYR_TOG){
        if(record->event.pressed){
            switch (eeconfig_read_default_layer()) {
                case 1:
                    set_single_persistent_default_layer(2);
                    break;
                case 4:
                    set_single_persistent_default_layer(0);
                    break;
                case 16:
                    set_single_persistent_default_layer(6);
                    break;
                case 64:
                    set_single_persistent_default_layer(4);
                    break;
                default:
                    break;
            }
        }
        if(blink_ctrl_time == 0){
            blink_ctrl_count = 0;
        }
        blink_ctrl_time = 3;
        return false;
    }

    /*锁win*/
    if (keycode == WIN_LOCK && record->event.pressed) {
        win_lock_flag = !win_lock_flag;
        variable_data.eeconfig_win_lock_flag = win_lock_flag ;
        eeconfig_update_kb_datablock(&variable_data);
    }
    if (keycode == KC_LGUI  && record->event.pressed) {
        if ((win_lock_flag == true) && (gpio_read_pin(SYS_SW)))  return false;
    }
    /*复位*/
    if (keycode == KC_RESET) {
        if (record->event.pressed) {
            long_press_reset_time = timer_read32(); //按下按键时就给个标志位，开始计时+
            reset_flag            = true;
        } else {
            if (timer_elapsed32(long_press_reset_time) < 3000) {
                reset_flag = false;
            }
        }
    }
    /*关灯*/
    if(batt_charge_status != batt_no_charge || temp > 10){
        if (keycode == RGB_TOG && record->event.pressed) {
            rgb_matrix_off_flag = !rgb_matrix_off_flag; /*关闭矩阵灯标志位*/
            variable_data.eeconfig_rgb_matrix_off_flag = rgb_matrix_off_flag;
            eeconfig_update_kb_datablock(&variable_data);
            return false;
        }
    }
    /*关灯时候，所以调模式的全部失效*/
    if (rgb_matrix_off_flag  || (batt_charge_status == batt_no_charge && temp <= 10)) {
        if(keycode == RGB_VAI || keycode == RGB_VAD || keycode == RGB_SPI  || keycode == RGB_SPD || keycode == RGB_MOD \
        ||keycode  == RGB_HUI || keycode == RGB_HUD || keycode == RGB_RMOD || keycode == RGB_SAI || keycode == RGB_SAD){
            return false;
        }
    }
    /*电池电量检测*/
    if (keycode == KC_BAT) {
        if (record->event.pressed)
            battery_consult_flag = true;
        else
            battery_consult_flag = false;
    }

    if (keycode == KC_Mctl) {
        if (record->event.pressed)
            register_code16(KC_MCTL);
        else
            unregister_code16(KC_MCTL);
    }
    if (keycode == KC_Lpad) {
        if (record->event.pressed)
            register_code16(KC_LPAD);
        else
            unregister_code16(KC_LPAD);
    }
    if (keycode == KC_Lopt) {
        if (record->event.pressed)
            register_code16(KC_LOPT);
        else
            unregister_code16(KC_LOPT);
    }
    if (keycode == KC_Lcmd) {
        if (record->event.pressed)
            register_code16(KC_LCMD);
        else
            unregister_code16(KC_LCMD);
    }
    if (keycode == KC_Rcmd) {
        if (record->event.pressed)
            register_code16(KC_RCMD);
        else
            unregister_code16(KC_RCMD);
    }
    return process_record_user(keycode, record);
}


#ifdef Module_Updata
bool via_command_kb(uint8_t *data, uint8_t length) {
    static uint16_t packcount = 0;
    uint8_t         modele_updata[66];
    if (data[0] == 0x0a) {
        switch (data[1]) {
            case 0x55: // connect
                for (uint8_t i = 0; i < 60; i++) {
                    uart_write(0x00);
                }
                wait_ms(5);
                modele_updata[0] = 0x55;
                modele_updata[1] = 0x40;
                for (uint8_t i = 2; i < 66; i++) {
                    modele_updata[i] = data[i - 2];
                }
                uart_transmit(modele_updata, sizeof(modele_updata));
                wait_ms(3);
                break;

            case 0x20: // disable EP1
                modele_updata[0] = 0x55;
                modele_updata[1] = 0x40;
                for (uint8_t i = 2; i < 66; i++) {
                    modele_updata[i] = data[i - 2];
                }
                uart_transmit(modele_updata, sizeof(modele_updata));
                wait_ms(3);
                break;

            case 0x00:
                for (uint8_t i = 0; i < 60; i++) {
                    uart_write(0x00);
                }
                wait_ms(5);
                modele_updata[0] = 0x55;
                modele_updata[1] = 0x40;
                for (uint8_t i = 2; i < 66; i++) {
                    modele_updata[i] = data[i - 2];
                }
                uart_transmit(modele_updata, sizeof(modele_updata));
                wait_ms(3);
                break;

            case 0x01: // check version
                modele_updata[0] = 0x55;
                modele_updata[1] = 0x40;
                for (uint8_t i = 2; i < 66; i++) {
                    modele_updata[i] = data[i - 2];
                }
                uart_transmit(modele_updata, sizeof(modele_updata));
                wait_ms(3);
                break;

            case 0x02: // DFU start
                packcount = 0;

                modele_updata[0] = 0x55;
                modele_updata[1] = 0x40;
                for (uint8_t i = 2; i < 30; i++) {
                    modele_updata[i] = data[i - 2];
                }
                uart_transmit(modele_updata, sizeof(modele_updata));
                wait_ms(3);
                break;

            case 0x03:
                packcount        = 0;
                modele_updata[0] = 0x55;
                modele_updata[1] = 0x40;
                for (uint8_t i = 2; i < 66; i++) {
                    modele_updata[i] = data[i - 2];
                }
                uart_transmit(modele_updata, sizeof(modele_updata));
                wait_ms(3);
                break;

            case 0x04:
                modele_updata[0] = 0x55;
                modele_updata[1] = 0x40;
                for (uint8_t i = 2; i < 66; i++) {
                    modele_updata[i] = data[i - 2];
                }
                uart_transmit(modele_updata, sizeof(modele_updata));
                wait_ms(3);
                break;

            case 0x10:
                //打印发下来的数据
                // if( ( (((packcount+1)*62)/256) >   ((packcount*62)/256)  )  || ((packcount+1)*62 >= bin_size)   )
                // {
                //     data[2]=((packcount*62)/256)%256;
                //     data[3]=((packcount*62)/256)/256;
                //     raw_hid_send(data, length);
                // }
                packcount++;
                //透传module数据，增加2个字节
                //在串口接收处拆掉2个字节，上传pc
                modele_updata[0] = 0x55;
                modele_updata[1] = 0x40;
                for (uint8_t i = 2; i < 66; i++) {
                    modele_updata[i] = data[i - 2];
                }
                uart_transmit(modele_updata, sizeof(modele_updata));
                wait_ms(3);
                break;

            default:
                if (data[1] <= 0x40) {
                    modele_updata[0] = 0x55;
                    modele_updata[1] = 0x40;
                    for (uint8_t i = 2; i < 66; i++) {
                        modele_updata[i] = data[i - 2];
                    }
                    uart_transmit(modele_updata, sizeof(modele_updata));
                    wait_ms(3);
                    break;
                } else {
                    return false;
                }
        }

        return true;
    }
    return false;
}
#endif

