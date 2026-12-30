# Focusrite Saffire 6 USB (1.1) — macOS Driver

Driver open-source en espacio de usuario (`AudioServerPlugIn` + `IOKit`) que devuelve la vida a la interfaz **Focusrite Saffire 6 USB 1.1** (`VID 0x1235`, `PID 0x0010`) en versiones modernas de macOS (**macOS 12 Monterey hasta macOS 15+ Sequoia**, **Intel `x86_64` y Apple Silicon `arm64`**).

> *Open-source user-space Core Audio HAL driver (`AudioServerPlugIn` + native `IOKit`) for the discontinued **Focusrite Saffire 6 USB 1.1** (`VID 0x1235`, `PID 0x0010`) on modern macOS (macOS 12+, Universal Binary for Intel & Apple Silicon). No kexts, no firmware flashing, no third-party dependencies.*

---

## Características / Features

- **4 canales de salida** (Main 1–2 + Cue/Audífonos 3–4) en **24-bit** (`S24_3LE`).
- **2 canales de entrada** (Mic/Line/Inst 1–2) en **24-bit** (`S24_3LE`).
- **Frecuencias soportadas:** `44.1 kHz` y `48 kHz`.
- **Controles nativos de macOS:** volumen maestro y silencio (*mute*).
- **100% espacio de usuario:** sin extensiones de kernel (*kexts*), sin desactivar SIP y sin modificar el firmware del equipo.
- **Binario Universal:** compilado nativamente para **Intel (`x86_64`)** y **Apple Silicon (`arm64`)**.

---

## ¿Qué versión de Saffire 6 USB necesitas?

Revisa el número de serie en la parte inferior de tu interfaz:

| Versión | Serie | USB PID | ¿Necesita este driver? |
| :--- | :--- | :--- | :--- |
| **Saffire 6 USB 1.1** | Empieza por **`SU`** | `0x0010` | **Sí** (no es *Class Compliant*, perdió soporte oficial tras macOS 10.14) |
| **Saffire 6 USB 2.0** | Empieza por **`S2`** | Otro | **No** (es *Class Compliant* y funciona de fábrica en macOS) |

---

## Instalación rápida (desde Releases)

1. Descarga **`Saffire6USB-Driver-0.1.0-macOS-Universal.dmg`** (o `.zip`) desde la sección **Releases** de este repositorio.
2. Abre el archivo y haz doble clic en **`Saffire6USB-Driver-0.1.0-macOS-Universal.pkg`**.
   - **Aviso de Gatekeeper:** al ser un driver comunitario sin firma pagada de Apple Developer, macOS puede bloquearlo al primer clic. Haz **clic derecho → Abrir** (o en macOS 15 Sequoia ve a **Ajustes del Sistema → Privacidad y Seguridad → Abrir de todos modos**).
3. Sigue los pasos del instalador. El servicio `coreaudiod` se reiniciará automáticamente (no necesitas reiniciar tu Mac).
4. Abre **Ajustes del Sistema → Sonido** (o **Configuración de Audio MIDI**) y selecciona **Focusrite Saffire 6 USB**.
5. En la interfaz física, gira la perilla **Mixer** hacia **Playback**.

### Desinstalación
Haz doble clic en **`Desinstalar-Saffire6USB.command`** incluido en el `.dmg`/`.zip`, o corre en Terminal:
```bash
sudo rm -rf /Library/Audio/Plug-Ins/HAL/Saffire6USB.driver
sudo killall -9 coreaudiod
```

---

## Compilar desde el código fuente

Requisitos: **Xcode Command Line Tools** (`xcode-select --install`). No requiere Homebrew ni `libusb`.

```bash
# Compilar herramienta de diagnóstico y driver Universal (x86_64 + arm64)
make

# 1. Verificar detección y descriptores USB del hardware
./build/saffire6_test probe

# 2. Probar audio directo (tono 440 Hz durante 5 segundos + medidor de entradas)
./build/saffire6_test tone 48000 5

# 3. Probar monitoreo directo (Entradas 1-2 -> Salidas 1-4)
./build/saffire6_test loopback 48000

# 4. Instalar driver en Core Audio
make install

# 5. Generar instaladores distribuibles (.pkg, .dmg, .zip) en dist/
make pkg
```

---

## Diagnóstico y logs

Si el dispositivo no aparece o no reproduce audio, revisa los logs en vivo:
```bash
/usr/bin/log stream --info --debug --predicate 'subsystem == "com.community.saffire6usb"'
```
O consulta los últimos 5 minutos:
```bash
/usr/bin/log show --last 5m --info --predicate 'subsystem == "com.community.saffire6usb" OR (process == "coreaudiod" AND eventMessage CONTAINS[c] "saffire")' --style compact
```

**Nota para Apple Silicon (M1–M4):** algunos hubs USB-C multi-puerto presentan problemas con dispositivos USB 1.1; se recomienda conectar la interfaz con un cable directo **USB-B a USB-C** o un adaptador simple **USB-A a USB-C**.

---

## Arquitectura técnica

- [`src/saffire_usb.c`](src/saffire_usb.c): motor USB isócrono nativo sobre `IOKit.framework` (`IOUSBDeviceInterface320` / `IOUSBInterfaceInterface300`), activando Interface 0 Alt 1, enviando `SET_CUR` (`bmRequestType=0x22`, `bRequest=0x01`, `wValue=0x0100`) a `EP 0x01` / `EP 0x82` con espera de enganche PLL (300 ms), y transfiriendo paquetes isócronos de 1 ms en un hilo dedicado con `CFRunLoop`.
- [`src/ring_buffer.h`](src/ring_buffer.h): buffer circular SPSC *lock-free* (C11 `<stdatomic.h>`) entre el hilo USB y el hilo de tiempo real de Core Audio.
- [`src/saffire_hal_plugin.c`](src/saffire_hal_plugin.c): implementación de `AudioServerPlugInDriverInterface` con cálculo de timestamps vía `mach_timebase_info()` (compatible con Intel y el reloj de 24 MHz de Apple Silicon).

---

## Aviso legal / Disclaimer

Proyecto comunitario independiente, no afiliado ni respaldado por Focusrite Audio Engineering Ltd. Distribuido bajo licencia [MIT](LICENSE).
