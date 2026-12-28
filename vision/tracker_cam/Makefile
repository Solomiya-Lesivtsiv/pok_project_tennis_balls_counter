# Збірка для VISION ver1.51 (RV1126B, aarch64).
# Тулчейн: будь-який aarch64-linux-gnu-gcc (glibc старіша за плату).
CC ?= aarch64-linux-gnu-gcc
CFLAGS = -O2 -Wall -Wextra -std=gnu11
LDLIBS = -lpthread -ldl -lm

tracker_cam: tracker_cam.c rknn_api.h trk_link.h yolo26_post.h
	$(CC) $(CFLAGS) -o $@ tracker_cam.c $(LDLIBS)

clean:
	rm -f tracker_cam
