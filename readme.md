# esp32-oximeter

This is a portable pulse oximeter implemented with MAX30102 + ESP32 + SSD1306, capable of real-time monitoring and displaying heart rate (BPM) and blood oxygen saturation (SpO2), while also supporting real-time display of pulse waveform graphs.

This project is a fork of https://github.com/DKARDU/heartrateNbloodoxygen. While the source project was built on `Arduino Nano`(ATmega328P), this version features a comprehensive code rewrite to achieve full compatibility with ESP32.

For the implementation of SpO₂ and heart rate calculations, this project references the methodology from https://github.com/coniferconifer/ESP32_MAX30102_simple-SpO2_plotter.  

![alt text](md_assets/image.png)

![alt text](md_assets/petal_20251107_132630.gif)

Wire connections:

| ESP32 | SSD1306/MAX30102(Use Same I2C Interface) |
| ----- | ---------------------------------------- |
| 3v    | VCC/VDD                                  |
| GND   | GND                                      |
| SCL   | Pin 22                                   |
| SDA   | Pin 21                                   |


You can find compiled firmwares below.(based on board featheresp32)

# License

This project is licensed under WTFPL.
```
           DO WHAT THE FUCK YOU WANT TO PUBLIC LICENSE
                    Version 2, December 2004

 Copyright (C) 2004 Sam Hocevar <sam@hocevar.net>

 Everyone is permitted to copy and distribute verbatim or modified
 copies of this license document, and changing it is allowed as long
 as the name is changed.

            DO WHAT THE FUCK YOU WANT TO PUBLIC LICENSE
   TERMS AND CONDITIONS FOR COPYING, DISTRIBUTION AND MODIFICATION

  0. You just DO WHAT THE FUCK YOU WANT TO.

THE SOFTWARE IS PROVIDED “AS IS”, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR 
PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE
LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE
OR OTHER DEALINGS IN THE SOFTWARE.
```