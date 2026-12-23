# ESP32-S3, con filtro kalman mas PID a 200 Hz encoders y interfaz en bluetooth.
# Robot de Balanceo PID — Proyecto Individual (ESP32-S3)

Sistema de control para péndulo invertido de dos ruedas desarrollado de forma individual sobre **ESP32-S3 N8R2**. Integra fusión sensorial con **Filtro de Kalman discreto** (MPU-6050), control **PID a 200 Hz**, lectura de encoders en cuadratura, persistencia en NVS (`balancinC`) y telemetría/sintonización por **BLE UART**.

## Estado actual
- **Hardware:** Chasis impreso en 3D de 3 niveles armado; esquemático pendiente de recrear en herramienta EDA.
- **Firmware:** Base funcional con control diferencial, protección por ángulo de caída y comandos BLE.
- **Validación:** Registros CSV iniciales a 200 Hz y borrador técnico en LaTeX.

## Seguridad eléctrica previa
- Verificar **5.0 V** en `5Vin` antes de energizar la lógica.
- Confirmar ausencia de continuidad entre `VM` y `GND`.
- Desconectar USB-C al operar con batería **LiPo 2S (7.4 V)**.

## Estructura
- `firmware/` — Código fuente (`firmware_balancin_esp32s3.ino`).
- `hardware/` — `pinout.md`, `bom.md`, `power-and-safety.md`, `schematic/` y `media/`.
- `ble-protocol/` — Especificación de comandos y tramas.
- `data/logs/` — Capturas CSV y notas de ensayo.
- `docs/` — Documento LaTeX (`main.tex`) y figuras.