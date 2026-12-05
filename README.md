# SynapSense

SynapSense is the ECE4144 wrist-worn motion-alert prototype for the Seeed Studio XIAO nRF52840 Sense. The firmware uses the board's built-in IMU and Bluetooth, so the USB bench demo needs only the Sense board and a phone.

## Upload and demo

1. Open this folder in VS Code. Plug in the Sense board with a USB data cable and click **PlatformIO: Upload** for **xiao_nrf52840_sense**.
2. On the phone, open **nRF Connect**, scan for **SynapSense**, and connect. Open **Nordic UART Service** and enable notifications on **TX**. Its characteristic UUID starts with **6E400003**. Select text display to read the message.
3. Let the board sit still for a few seconds. Then move it back and forth at a steady, brisk rhythm for about five seconds. The expected response is a red board LED for three seconds and one phone message such as **Motion @27s**. The number is seconds since power-up. Let the board settle and wait at least ten seconds between trials.
4. For a recorded demo, frame the board and phone together. Show the quiet baseline, the motion, the red LED, and the incoming message on the same take.

A blue LED indicates an IMU initialization or sample error. To inspect the last event's CSV, send **d** in the PlatformIO Serial Monitor at 115200 baud. The columns contain elapsed milliseconds and raw accelerometer and gyroscope counts.

## Assemble

Import the four STL files in Enclosure/ into a slicer in millimeters at 100% scale. They come from the course STEP models. Fit the board, battery, covers, and 22 mm watch strap after printing.

The one-page project description is in SynapSense.pdf. The firmware built successfully for the Sense board. Synthetic traces exercised the motion detector. The physical print, battery fit, and phone demo are pending bench verification.
