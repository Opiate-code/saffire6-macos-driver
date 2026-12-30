CC          := clang
VERSION     := 0.1.0
ARCHFLAGS   := -arch x86_64 -arch arm64 -mmacosx-version-min=12.0
CFLAGS      := -O2 -Wall -Wextra -std=gnu11 -fvisibility=hidden $(ARCHFLAGS)
FRAMEWORKS  := -framework CoreFoundation -framework IOKit -framework CoreAudio

BUILD_DIR   := build
DIST_DIR    := dist
TEST_BIN    := $(BUILD_DIR)/saffire6_test
DRIVER_NAME := Saffire6USB.driver
DRIVER_DIR  := $(BUILD_DIR)/$(DRIVER_NAME)
DRIVER_BIN  := $(DRIVER_DIR)/Contents/MacOS/Saffire6USB
HAL_DEST    := /Library/Audio/Plug-Ins/HAL/$(DRIVER_NAME)

PKG_ID      := com.community.saffire6usb.driver.pkg
PKG_BASE    := Saffire6USB-Driver-$(VERSION)-macOS-Universal
COMP_PKG    := $(BUILD_DIR)/Saffire6USB-component.pkg
FINAL_PKG   := $(DIST_DIR)/$(PKG_BASE).pkg
FINAL_DMG   := $(DIST_DIR)/$(PKG_BASE).dmg
FINAL_ZIP   := $(DIST_DIR)/$(PKG_BASE).zip

.PHONY: all clean test-probe test-tone install uninstall logs pkg

all: $(TEST_BIN) $(DRIVER_BIN)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(DIST_DIR):
	mkdir -p $(DIST_DIR)

$(TEST_BIN): src/saffire_test.c src/saffire_usb.c src/saffire_usb.h src/ring_buffer.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) src/saffire_test.c src/saffire_usb.c -o $(TEST_BIN) $(FRAMEWORKS) -lm

$(DRIVER_BIN): src/saffire_hal_plugin.c src/saffire_usb.c src/saffire_usb.h src/ring_buffer.h bundle/Info.plist | $(BUILD_DIR)
	mkdir -p $(DRIVER_DIR)/Contents/MacOS
	cp bundle/Info.plist $(DRIVER_DIR)/Contents/Info.plist
	$(CC) $(CFLAGS) -bundle src/saffire_hal_plugin.c src/saffire_usb.c -o $(DRIVER_BIN) $(FRAMEWORKS) -lm
	codesign --force --deep --sign - $(DRIVER_DIR)

pkg: $(DRIVER_BIN) pkg/scripts/postinstall pkg/distribution.xml pkg/welcome.html pkg/conclusion.html pkg/Desinstalar-Saffire6USB.command pkg/LEEME.txt | $(DIST_DIR)
	chmod +x pkg/scripts/postinstall pkg/Desinstalar-Saffire6USB.command
	rm -rf $(BUILD_DIR)/pkgroot $(BUILD_DIR)/dmgroot $(COMP_PKG) $(FINAL_PKG) $(FINAL_DMG) $(FINAL_ZIP)
	mkdir -p $(BUILD_DIR)/pkgroot/Library/Audio/Plug-Ins/HAL
	cp -R $(DRIVER_DIR) $(BUILD_DIR)/pkgroot/Library/Audio/Plug-Ins/HAL/$(DRIVER_NAME)
	pkgbuild \
		--root $(BUILD_DIR)/pkgroot \
		--scripts pkg/scripts \
		--identifier $(PKG_ID) \
		--version $(VERSION) \
		--install-location / \
		$(COMP_PKG)
	productbuild \
		--distribution pkg/distribution.xml \
		--package-path $(BUILD_DIR) \
		--resources pkg \
		$(FINAL_PKG)
	mkdir -p $(BUILD_DIR)/dmgroot
	cp $(FINAL_PKG) $(BUILD_DIR)/dmgroot/
	cp pkg/Desinstalar-Saffire6USB.command $(BUILD_DIR)/dmgroot/
	cp pkg/LEEME.txt $(BUILD_DIR)/dmgroot/
	hdiutil create -volname "Saffire 6 USB Driver" -srcfolder $(BUILD_DIR)/dmgroot -ov -format UDZO $(FINAL_DMG)
	cd $(BUILD_DIR)/dmgroot && zip -r ../../$(FINAL_ZIP) .
	@echo ""
	@echo "Instaladores listos en $(DIST_DIR)/:"
	@ls -lh $(DIST_DIR)/

test-probe: $(TEST_BIN)
	./$(TEST_BIN) probe

test-tone: $(TEST_BIN)
	./$(TEST_BIN) tone 48000

install: $(DRIVER_BIN)
	sudo mkdir -p /Library/Audio/Plug-Ins/HAL
	sudo rm -rf "$(HAL_DEST)"
	sudo cp -R "$(DRIVER_DIR)" "$(HAL_DEST)"
	sudo chown -R root:wheel "$(HAL_DEST)"
	sudo killall coreaudiod || true
	@echo "Instalado en $(HAL_DEST) y coreaudiod reiniciado."

uninstall:
	sudo rm -rf "$(HAL_DEST)"
	sudo killall coreaudiod || true
	@echo "Driver desinstalado y coreaudiod reiniciado."

logs:
	/usr/bin/log stream --info --debug --predicate 'subsystem == "com.community.saffire6usb"'

clean:
	rm -rf $(BUILD_DIR) $(DIST_DIR)
