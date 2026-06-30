
MCU_LDSCRIPT = STM32F103xB

DEFERRED_EXEC_ENABLE = yes
UART_DRIVER_REQUIRED = yes
# Enter lower-power sleep mode when on the ChibiOS idle thread
OPT_DEFS += -DCORTEX_ENABLE_WFI_IDLE=TRUE

SRC +=  analog.c \
		smart_ble.c\
		adc.c\
		rtc.c\
		smart.c\
		battery.c
