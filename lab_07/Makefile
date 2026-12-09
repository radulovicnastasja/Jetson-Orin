CC = gcc
CFLAGS = -Wall -Wextra -O2 -std=gnu11 -pthread
LDLIBS = -lgpiod -lpthread -lm

TARGET = lab07
OBJS = main.o gamepad.o encoder.o pwm.o imu.o bno055.o balance_pid.o

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)

.PHONY: all clean
