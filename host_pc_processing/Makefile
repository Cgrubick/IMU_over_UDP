CC      := gcc
CFLAGS  := -Wall -Wextra -std=c11 -O2
TARGET  := imu_udp_rx
SRC     := imu_udp_rx.c

.PHONY: all clean run

all: $(TARGET)

$(TARGET): $(SRC)
	$(CC) $(CFLAGS) -o $@ $<

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET)
