#!/bin/bash
echo "========================================================="
echo "  Desinstalador — Focusrite Saffire 6 USB Studio Suite   "
echo "========================================================="
echo ""
echo "Se eliminará:"
echo "  - /Library/Audio/Plug-Ins/HAL/Saffire6USB.driver"
echo "  - /Applications/Saffire 6 Control.app"
echo "  - Inicio automático (si estaba activado)"
echo ""

pkill -x Saffire6Control 2>/dev/null || true
rm -f "$HOME/Library/LaunchAgents/com.community.saffire6control.plist"
sudo rm -rf "/Library/Audio/Plug-Ins/HAL/Saffire6USB.driver" "/Applications/Saffire 6 Control.app"
sudo /bin/launchctl kickstart -kp system/com.apple.audio.coreaudiod 2>/dev/null || sudo killall -9 coreaudiod 2>/dev/null || true

echo ""
echo "Desinstalación completada correctamente."
read -r -p "Presiona Enter para salir..."
