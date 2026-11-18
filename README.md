# ES-1404 Group 4 Smart Bus Stop Code

## Arduino 
- handles grayscale image capture with ESP32-CAM board
- handles image transfer over serial to matlab
- handles reception of results vector, confirmation, and controlling LEDs

## Matlab 
- handles image reconstruction and temp storage in `/captures` directory 
- point of access for claude skill that analyzes photo, returns LED result vector, sends results back to ESP

For running the `receive_photos()` function, check your serial port (e.g. "/dev/cu.usbserial-110"), and pass that in as an argument. All of the other parameters should have default values i think.
