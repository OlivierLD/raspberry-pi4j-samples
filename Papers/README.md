## Various Papers, Project Index, main highlights.

- [Pulse Width Modulation for PCA9685](../raspberry-io-pi4j/I2C-SPI/PWM.md)
- [ADC Benchmark](../ADC-benchmark/README.md)
- [Other JVM Languages](../OtherJVMLanguages/README.md)
- [Monitor a Battery](../Monitor-Battery/README.md)
- [Calibrate a LSM303](../I2C-SPI/lsm303.calibration/README.md), with no extra tools
- [NMEA Multiplexer](../NMEA-multiplexer/README.md)
    - Case study: [Comparison with Node-RED](../NMEA-multiplexer/casestudy.md)
- [REST Nav Server](../RESTNavServer/README.md), gathering artifacts from several other projects (Nautical Almanac, Tide Computer, NMEA Multiplexer, ...)
    - Quick summary of the [problems to address](./happy.navserver/HappyNavserver.md) for a happy NavServer. 😊
    - [Boat Data 101](http://raspberrypi.lediouris.net/_Articles/data.logging/datalogging.html). In progress.
    - Sample [Calibration session](http://logisail.lediouris.net/documents/calibration.session.html).
- [SunFlower](../Project-Trunk/SunFlower/README.md)
- [Plant Watering System](../Project-Trunk/PlantWateringSystem/README.md)
- [Small Boards](../Small.Boards/README.md), moved [here](https://github.com/OlivierLD/small-boards).
    - With examples (on Arduino IDE).
- Examples
    - [Weather Station](../Project-Trunk/Weather-Station-Implementation/README.md)
- [Languages Comparison](../Project-Trunk/System-Languages/LanguageComparison.md)
- Processing
    - [ADC and potentiometer](../Processing#to-run-the-sketch)
    - [Pitch and Roll](../Processing#pitchrollpde)
    - [SSD1306](../Processing#ssd1306-oled-display)
    - [MeArm GUI](../Processing#mearm-gui)

### Note about HTML pages hosted on Github
Github is well-equipped to render markdown (md) documents. If you navigate to an HTML page, what you would see is the HTML code, not its rendering.

To render an HTML page hosted on `github` as your browser would, just use a URL like this:
```
https://htmlpreview.github.io/?https://github.com/OlivierLD/OlivierLD.github.io/blob/master/first.test.html
```
Does not work all the times, but at least some times. You may face some CORS Policy issues...

- <https://pages.github.com/> could be a much better option.

---