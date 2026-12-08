CC     = gcc
CFLAGS = -std=c99 -Wall -Wextra -O2
ifeq ($(OS),Windows_NT)
  TARGET = vehicle.exe
  LIBS   = -lws2_32
else
  TARGET = vehicle
  LIBS   =
endif

$(TARGET): vehicle.c
	$(CC) $(CFLAGS) vehicle.c -o $(TARGET) $(LIBS)

demo: $(TARGET)
	./$(TARGET) demo tcp 10 10 0 0 greedy 7
	./$(TARGET) demo udp 10 10 0 0 dp 7

clean:
	rm -f vehicle vehicle.exe
