CC = gcc

CFLAGS = -Wall -Wextra -O2 -std=c11

TARGET = vision_test

SRCS = vision_test.c vision.c

OBJS = $(SRCS:.c=.o)

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) -o $(TARGET) $(OBJS) -lm

%.o: %.c vision.h
	$(CC) $(CFLAGS) -c $< -o $@

check: $(TARGET)
	python3 check.py

clean:
	rm -f $(OBJS) $(TARGET)

.PHONY: all clean check