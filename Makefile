CC          ?= gcc
PKG         := libfprint-2-tod-1 glib-2.0 gobject-2.0 gio-2.0 gmodule-2.0 gusb
CFLAGS      := -O2 -Wall -Wextra -Wno-unused-parameter -fPIC $(shell pkg-config --cflags $(PKG))
LDFLAGS_TOD := -shared $(shell pkg-config --libs $(PKG)) -lm

TARGET      := libfprint-2-tod-surface-fpc.so
TOD_DIR     ?= $(shell pkg-config --variable=tod_driversdir libfprint-2-tod-1 2>/dev/null || echo /usr/lib/x86_64-linux-gnu/libfprint-2/tod-1)
UDEV_DIR    ?= /etc/udev/rules.d

all: $(TARGET)

$(TARGET): surface_fpc.c
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS_TOD)

install: $(TARGET)
	install -d -m 755 $(DESTDIR)$(TOD_DIR)
	install -m 755 $(TARGET) $(DESTDIR)$(TOD_DIR)/$(TARGET)
	install -m 644 60-surface-fingerprint.rules $(DESTDIR)$(UDEV_DIR)/60-surface-fingerprint.rules
	udevadm control --reload-rules
	udevadm trigger --subsystem-match=usb --attr-match=idVendor=045e
	systemctl restart fprintd.service

uninstall:
	rm -f $(DESTDIR)$(TOD_DIR)/$(TARGET)
	rm -f $(DESTDIR)$(UDEV_DIR)/60-surface-fingerprint.rules
	udevadm control --reload-rules
	systemctl restart fprintd.service

clean:
	rm -f $(TARGET)

.PHONY: all install uninstall clean
