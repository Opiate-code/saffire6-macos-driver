#!/bin/bash
echo "=================================================="
echo "  Desinstalador — Focusrite Saffire 6 USB Driver  "
echo "=================================================="
echo ""
echo "Se eliminará /Library/Audio/Plug-Ins/HAL/Saffire6USB.driver"
echo "y se reiniciará el servicio de audio de macOS (coreaudiod)."
echo ""

sudo rm -rf "/Library/Audio/Plug-Ins/HAL/Saffire6USB.driver"
sudo /bin/launchctl kickstart -kp system/com.apple.audio.coreaudiod 2>/dev/null || sudo killall -9 coreaudiod 2>/dev/null || true

echo ""
echo "Driver desinstalado correctamente. Puedes cerrar esta ventana."
read -r -p "Presiona Enter para salir..."
