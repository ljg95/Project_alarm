CFLAGS = -Wall -I ../include
SRCS   = main.c dev.c conf.c auth.c logger.c threads.c

alarm_app: $(SRCS) alarm_app.h
	gcc $(CFLAGS) -o $@ $(SRCS) -lpthread -lcrypt

clean:
	rm -f alarm_app