# Focusrite Saffire 6 USB (1.1) — macOS Studio Suite

Driver open-source en espacio de usuario (`AudioServerPlugIn` + `IOKit`) y panel de control nativo en barra de menú (**Saffire 6 Control**) con **puente CoreMIDI** que transforma la clásica **Focusrite Saffire 6 USB 1.1** (`VID 0x1235`, `PID 0x0010`) en una interfaz moderna de estudio en **macOS 12 Monterey hasta macOS 15+ Sequoia** (**Intel `x86_64` y Apple Silicon `arm64`**).

> *Open-source user-space Core Audio HAL driver, native CoreMIDI DIN bridge, and macOS Menu Bar Studio Control app for the discontinued **Focusrite Saffire 6 USB 1.1** (`VID 0x1235`, `PID 0x0010`). Universal Binary (`x86_64` + `arm64`), macOS 12+. Zero kexts, zero firmware flashing, zero external dependencies.*

---

## Qué incluye la Studio Suite (v0.2.0)

### 1. Driver Core Audio HAL (`Saffire6USB.driver`)
- **Audio 24-bit Full-Duplex:** 4 salidas (`Main Out 1–2` + `Cue/HP Out 3–4`) y 2 entradas (`Mic/Inst In 1–2`) a **44.1 kHz** y **48 kHz**.
- **USB Hot-Plug automático:** conecta y desconecta la interfaz en caliente; aparece y desaparece limpiamente en macOS sin colgar `coreaudiod`.
- **Compensación adaptativa de reloj (*clock drift*):** mantiene el buffer USB centrado en ~20 ms con microajustes inaudibles para sesiones continuas de varias horas sin clics ni *underruns*.
- **Nombres de canales pro para DAWs:** Logic Pro, Ableton Live, GarageBand, Reaper y Pro Tools muestran etiquetas claras (`Main Out 1 (L)`, `Cue / HP Out 3 (L)`, `Mic / Inst In 1`, etc.).
- **Motor DSP en tiempo real (*lock-free*, latencia cero) con preferencias persistentes:**
  - **Ruteo de salidas:**
    - *Espejo 1–2 → 3–4* (escucha Spotify/YouTube/Zoom en monitores y audífonos A/B sin configurar DAWs).
    - *4 canales independientes* (ruteo discreto para DJ cueing en Traktor/Rekordbox/djay y mezclas DAW).
    - *Mono Check* (suma L+R en todas las salidas para revisar fase y compatibilidad mono al instante).
  - **Modos de entrada (Micrófono / Instrumento):**
    - *Estéreo* (`In 1 = L, In 2 = R`).
    - *Mic Mono Canal 1 → L+R* (elimina el clásico problema de *"solo me escuchan por el oído izquierdo"* en Zoom, Discord, Meet y OBS).
    - *Mic Mono Canal 2 → L+R* y *Suma Mono (In 1 + In 2 → L+R)*.
  - **Filtro Pasa-Altos 80 Hz (*Low-Cut*):** filtro Butterworth de 2º orden que elimina retumbes de escritorio, aire acondicionado y golpes de micrófono.
  - **Inversión de fase en Canal 2 (`Ø`):** corrige cancelaciones de fase en grabaciones con dos micrófonos.
  - **Ganancia digital de entrada (+0 a +18 dB):** empuje limpio ideal para micrófonos dinámicos de baja salida (SM58/SM7B) en llamadas o streaming.
  - **Limitador de seguridad (*Soft-Clip*):** curva suave `tanh` sobre -1.5 dBFS para evitar distorsión digital dura.

### 2. App de Barra de Menú + Puente CoreMIDI (`Saffire 6 Control.app`)
- **Puente CoreMIDI nativo (5-pin DIN):** activa los puertos traseros **MIDI IN y MIDI OUT** de la Saffire 6 (`Interface 1`, `EP 0x03` / `EP 0x84`) con soporte *hot-plug* para Logic, Ableton, GarageBand, sintetizadores y controladores MIDI.
- **Medidores de pico IN/OUT y telemetría USB en vivo** (buffer en ms, drift en ppm, underruns y actividad MIDI).
- **Control en 1 clic:** dispositivo predeterminado, frecuencia `44.1 / 48 kHz`, todos los modos DSP/ruteo e inicio automático al encender la Mac.

---

## ¿Qué versión de Saffire 6 USB necesitas?

Revisa el número de serie en la parte inferior de tu interfaz:

| Versión | Serie | USB PID | ¿Necesita esta Suite? |
| :--- | :--- | :--- | :--- |
| **Saffire 6 USB 1.1** | Empieza por **`SU`** | `0x0010` | **Sí** (no es *Class Compliant*, perdió soporte oficial tras macOS 10.14) |
| **Saffire 6 USB 2.0** | Empieza por **`S2`** | Otro | **No** (es *Class Compliant* y funciona de fábrica en macOS) |

---

## Instalación rápida (desde Releases)

1. Descarga **`Saffire6USB-StudioSuite-0.2.0-macOS-Universal.dmg`** (o `.zip`) desde [Releases](https://github.com/Opiate-code/saffire6-macos-driver/releases).
2. Abre el archivo y haz **clic derecho → Abrir** sobre **`Saffire6USB-StudioSuite-0.2.0-macOS-Universal.pkg`**.
   - **Gatekeeper (macOS 15 Sequoia):** si el aviso no muestra el botón *Abrir*, ve a **Ajustes del Sistema → Privacidad y Seguridad → Abrir de todos modos**.
3. Al finalizar, el servicio de audio se reiniciará automáticamente y verás el ícono **`S6 ●`** en tu barra de menú superior.
4. Haz clic en **`S6 ● → Usar como dispositivo predeterminado`** y gira la perilla física **Mixer** hacia **Playback**.

### Desinstalación
Ejecuta **`Desinstalar-Saffire6USB.command`** incluido en el `.dmg`/`.zip`, o corre `make uninstall`.

---

## Compilar desde el código fuente

Requisitos: **Xcode Command Line Tools** (`xcode-select --install`). Sin Homebrew ni librerías externas.

```bash
# Compilar driver HAL, Saffire 6 Control.app (con CoreMIDI) y herramienta CLI (Universal x86_64 + arm64)
make all

# Probar descriptores Audio (Interface 0) y MIDI (Interface 1)
./build/saffire6_test probe

# Probar tono 440 Hz durante 5 segundos
./build/saffire6_test tone 48000 5

# Instalar driver + Saffire 6 Control.app en este Mac
make install

# Generar instaladores distribuibles (.pkg, .dmg, .zip) en dist/
make pkg
```

---

## Diagnóstico y logs

```bash
/usr/bin/log show --last 5m --info --predicate 'subsystem == "com.community.saffire6usb" OR (process == "coreaudiod" AND eventMessage CONTAINS[c] "saffire")' --style compact
```

**Consejo para Apple Silicon (M1–M4):** algunos hubs USB-C multi-puerto son inestables con audio USB 1.1; usa preferentemente un cable directo **USB-B a USB-C** o un adaptador simple **USB-A a USB-C**.

---

## Aviso legal / Disclaimer

Proyecto comunitario independiente, no afiliado ni respaldado por Focusrite Audio Engineering Ltd. Distribuido bajo licencia [MIT](LICENSE).
