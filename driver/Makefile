obj-m := alarm_drv.o

# 여러 .c 를 묶어 alarm_drv.ko 하나로 만듦 (모듈 이름은 그대로 alarm_drv)
alarm_drv-y := alarm_main.o alarm_ctrl.o alarm_led.o alarm_buzzer.o alarm_key.o alarm_ultra.o

ccflags-y += -I$(src)/../include
KDIR := /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
