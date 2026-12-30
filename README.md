NIR Wrist Monitoring Device
A low-cost, wearable DIY sensor for student projects. It measures the visible and near-infrared (NIR) light returned from the skin, together with ambient light and temperature. It works without a laptop or internet connection and saves the data in its own memory.
The complete device
For education and research only. This is not a medical device.
Parts
Part	Job	I2C address
ESP32-C3 Super Mini	Reads the sensors and saves the data	-
AS7341	Light from the skin: 8 visible channels, Clear and NIR (about 910 nm)	0x39
VEML7700	Ambient light (lux)	0x10
TMP117	Temperature	0x48
OLED display, 1.3 inch	Shows live values	0x3C or 0x3D

You also need a USB power bank, a USB-C data cable, a black wrist band and the 3D-printed box and lid. The parts cost about 220 EUR in December 2026.
Wiring
All sensors and the display share the same four wires:
Sensor or display	ESP32-C3
VIN / VCC	3V3
GND	GND
SDA	GPIO 8
SCL	GPIO 9

Build and use
1.	Print box.stl and lid.stl (PLA, standard settings).
2.	Connect the parts as shown in the wiring table.
3.	In the Arduino IDE, install the ESP32 board package and these libraries: Adafruit AS7341, Adafruit VEML7700, Adafruit GFX and Adafruit BusIO.
4.	Set USB CDC On Boot to Enabled and the partition scheme to No OTA (1MB APP/3MB SPIFFS).
5.	Upload the .ino file.
6.	Fix the AS7341 to the inner side of the band, facing the skin, and close the band firmly.
7.	Connect the power bank. The device saves one row of data every second.
8.	After the session, connect the device to a computer by USB. Close the Arduino Serial Monitor and open the local HTML page in desktop Chrome (version 89 or later) to view the data and save it as CSV.
Safety
•	Do not look directly into the LED. Remove the device if you feel heat or irritation.
•	Keep the power bank out of direct sun. The device is not waterproof.
•	The device does not measure UV and cannot tell you how long it is safe to stay in the sun.
Licence
This device may be reproduced for educational, research and other non-commercial purposes. Commercial use requires written permission from the authors.
•	Hardware: Licensed under the TAPR Noncommercial Hardware License v1.0 (www.tapr.org/NCL)
•	Firmware and HTML page: PolyForm Noncommercial License 1.0.0
•	Photos, videos and data: CC BY-NC-SA 4.0
See LICENSE.md for details.
Authors and contact
Elena Tolstosheeva and Teodora Nenkova, Bulgaria
tolstosheeva.elena@gmail.com
