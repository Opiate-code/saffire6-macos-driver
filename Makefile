CC           := clang
VERSION      := 0.2.0
ARCHFLAGS    := -arch x86_64 -arch arm64 -mmacosx-version-min=12.0
CFLAGS       := -O2 -Wall -Wextra -std=gnu11 -fvisibility=hidden $(ARCHFLAGS)
OBJCFLAGS    := -O2 -Wall -Wextra -fobjc-arc $(ARCHFLAGS)
FRAMEWORKS   := -framework CoreFoundation -framework IOKit -framework CoreAudio
APP_FW       := -framework Cocoa -framework CoreAudio -framework CoreMIDI -framework IOKit -framework CoreFoundation

BUILD_DIR    := build
DIST_DIR     := dist
TEST_BIN     := $(BUILD_DIR)/saffire6_test
DRIVER_NAME  := Saffire6USB.driver
DRIVER_DIR   := $(BUILD_DIR)/$(DRIVER_NAME)
DRIVER_BIN   := $(DRIVER_DIR)/Contents/MacOS/Saffire6USB
APP_NAME     := Saffire 6 Control.app
APP_DIR      := $(BUILD_DIR)/$(APP_NAME)
APP_BIN      := $(APP_DIR)/Contents/MacOS/Saffire6Control
HAL_DEST     := /Library/Audio/Plug-Ins/HAL/$(DRIVER_NAME)
APP_DEST     := /Applications/$(APP_NAME)

PKG_ID       := com.community.saffire6usb.suite.pkg
PKG_BASE     := Saffire6USB-StudioSuite-$(VERSION)-macOS-Universal
COMP_PKG     := $(BUILD_DIR)/Saffire6USB-component.pkg
FINAL_PKG    := $(DIST_DIR)/$(PKG_BASE).pkg
FINAL_DMG    := $(DIST_DIR)/$(PKG_BASE).dmg
FINAL_ZIP    := $(DIST_DIR)/$(PKG_BASE).zip

.PHONY: all app clean test-probe test-tone install uninstall logs pkg pkg-files

all: $(TEST_BIN) $(DRIVER_BIN) app

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(DIST_DIR):
	mkdir -p $(DIST_DIR)

$(TEST_BIN): src/saffire_test.c src/saffire_usb.c src/saffire_usb.h src/ring_buffer.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) src/saffire_test.c src/saffire_usb.c -o $(TEST_BIN) $(FRAMEWORKS) -lm

$(DRIVER_BIN): src/saffire_hal_plugin.c src/saffire_usb.c src/saffire_usb.h src/saffire_protocol.h src/ring_buffer.h bundle/Info.plist | $(BUILD_DIR)
	mkdir -p $(DRIVER_DIR)/Contents/MacOS
	cp bundle/Info.plist $(DRIVER_DIR)/Contents/Info.plist
	$(CC) $(CFLAGS) -bundle src/saffire_hal_plugin.c src/saffire_usb.c -o $(DRIVER_BIN) $(FRAMEWORKS) -lm
	codesign --force --deep --sign - $(DRIVER_DIR)

app: src/SaffireControl.m src/saffire_midi.c src/saffire_midi.h src/saffire_protocol.h src/saffire_usb.h bundle/ControlInfo.plist | $(BUILD_DIR)
	mkdir -p "$(APP_DIR)/Contents/MacOS"
	cp bundle/ControlInfo.plist "$(APP_DIR)/Contents/Info.plist"
	$(CC) $(OBJCFLAGS) src/SaffireControl.m src/saffire_midi.c -o "$(APP_BIN)" $(APP_FW) -lm
	codesign --force --deep --sign - "$(APP_DIR)"

pkg-files: $(DRIVER_BIN) app pkg/scripts/postinstall pkg/distribution.xml pkg/welcome.html pkg/conclusion.html pkg/Desinstalar-Saffire6USB.command pkg/LEEME.txt | $(DIST_DIR)
	chmod +x pkg/scripts/postinstall pkg/Desinstalar-Saffire6USB.command
	rm -rf $(BUILD_DIR)/pkgroot $(BUILD_DIR)/dmgroot $(COMP_PKG) $(FINAL_PKG) $(FINAL_DMG) $(FINAL_ZIP)
	mkdir -p $(BUILD_DIR)/pkgroot/Library/Audio/Plug-Ins/HAL
	mkdir -p $(BUILD_DIR)/pkgroot/Applications
	cp -R "$(DRIVER_DIR)" "$(BUILD_DIR)/pkgroot/Library/Audio/Plug-Ins/HAL/$(DRIVER_NAME)"
	cp -R "$(APP_DIR)" "$(BUILD_DIR)/pkgroot/Applications/$(APP_NAME)"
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
	cd $(BUILD_DIR)/dmgroot && zip -r ../../$(FINAL_ZIP) .

pkg: pkg-files
	hdiutil create -volname "Saffire 6 USB Studio Suite" -srcfolder $(BUILD_DIR)/dmgroot -ov -format UDZO $(FINAL_DMG)
	@echo ""
	@echo "Instaladores v$(VERSION) listos en $(DIST_DIR)/:"
	@ls -lh $(DIST_DIR)/

test-probe: $(TEST_BIN)
	./$(TEST_BIN) probe

test-tone: $(TEST_BIN)
	./$(TEST_BIN) tone 48000

install: $(DRIVER_BIN) app
	sudo mkdir -p /Library/Audio/Plug-Ins/HAL
	sudo rm -rf "$(HAL_DEST)" "$(APP_DEST)"
	sudo cp -R "$(DRIVER_DIR)" "$(HAL_DEST)"
	sudo cp -R "$(APP_DIR)" "$(APP_DEST)"
	sudo chown -R root:wheel "$(HAL_DEST)"
	sudo /bin/launchctl kickstart -kp system/com.apple.audio.coreaudiod 2>/dev/null || sudo killall -9 coreaudiod || true
	killall Saffire6Control 2>/dev/null || true
	open "$(APP_DEST)"
	@echo "Saffire 6 Studio Suite v$(VERSION) instalada y activa."

uninstall:
	killall Saffire6Control 2>/dev/null || true
	rm -f ~/Library/LaunchAgents/com.community.saffire6control.plist
	sudo rm -rf "$(HAL_DEST)" "$(APP_DEST)"
	sudo /bin/launchctl kickstart -kp system/com.apple.audio.coreaudiod 2>/dev/null || sudo killall -9 coreaudiod || true
	@echo "Suite desinstalada y coreaudiod reiniciado."

logs:
	/usr/bin/log stream --info --debug --predicate 'subsystem == "com.community.saffire6usb"'

clean:
	rm -rf $(BUILD_DIR) $(DIST_DIR)
