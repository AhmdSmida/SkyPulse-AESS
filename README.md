# SkyPulse-AESS-PFE

**Phase:** Sensors Wiring and Data Sampling

## Repository Structure
- `firmware/esp32s3-rtos/src/main.cpp` — ESP32-S3 Arduino/FreeRTOS sampling and telemetry firmware
- `hardware/wokwi-sim/chips/` — Custom Wokwi sensor chips (`bme280`, `tmp117`, `bmi088`, `lis3dh`, `ina3221`, `inmp441`)
- `hardware/sim/ltspice/` — Analog SPICE simulations
- `hardware/sensor-node-pcb/` — 4-layer KiCad 8 schematics and PCB layout
- `hardware/production/` — Gerbers, iBOM, schematic PDFs, 3D STEP exports
- `firmware/stm32/{drivers,crypto-comms,rtos-tasks}/` — STM32H753/L4 avionics reference modules
- `edge-ai/{datasets,notebooks,cube-ai-export}/` — Fault datasets, training notebooks, quantized C exports
- `docs/{adr,link-budget,compliance,icd,fmea}/` — Systems-engineering documentation
- `.github/workflows/` — CI pipelines

## Local Build & Simulation Verification

1. **Install Wokwi CLI (Windows PowerShell):**
   ```powershell
   iwr https://wokwi.com/ci/install.ps1 -useb | iex
   ```

2. **Compile Custom Wokwi Chips to WebAssembly:**
   ```powershell
   cd "$HOME\Desktop\SkyPulse-AESS-PFE\hardware\wokwi-sim\chips"
   $chips = @("bme280", "tmp117", "bmi088", "lis3dh", "ina3221", "inmp441")
   foreach ($c in $chips) {
       wokwi-cli chip compile "$c.chip.c" -o "$c.chip.wasm"
   }
   ```

3. **Lint `diagram.json` and Build Firmware:**
   ```powershell
   cd "$HOME\Desktop\SkyPulse-AESS-PFE"
   wokwi-cli lint
   pio run -e esp32s3-wokwi
   ```

4. **Run Simulation in VS Code:**
   Open `diagram.json` in VS Code and run `F1 -> Wokwi: Start Simulator`.
